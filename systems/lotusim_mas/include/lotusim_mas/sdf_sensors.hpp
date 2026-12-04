/*
 * Copyright (c) 2025 Naval Group
 *
 * This program and the accompanying materials are made available under the
 * terms of the Eclipse Public License 2.0 which is available at
 * https://www.eclipse.org/legal/epl-2.0.
 *
 * SPDX-License-Identifier: EPL-2.0
 */
#pragma once

#include <tinyxml2.h>

#include <string>
#include <vector>

/**
 * applies the <sensors> block of a spawn command to a model's SDF
 *
 *   <lotus_param>
 *     <sensors>
 *       <sensor name="imu_sensor"><always_on>false</always_on></sensor>   (override)
 *       <sensor name="radar_sensor" type="custom" gz:type="radar">...</sensor>   (new)
 *     </sensors>
 *   </lotus_param>
 *
 * - A <sensor> whose name already exists in one of the model's links OVERRIDES it.
 * - Any other <sensor> is ADDED to the model's "base_link" (or its first link).
 * - In the text of the sensors, @WORLD@ is replaced by the name of the simulation's
 *   world, @VESSEL@ by the final vessel name and @LINK@ by the name of the link the
 *   sensor lives in (used for the radar's lidar topic). 
 * - Keep these tokens in sync with sensor_parser.hpp.
 */
namespace lotusim::sdf_sensors {

struct Result {
    int added = 0;
    int overridden = 0;
    std::vector<std::string> warnings;
};

namespace detail {

inline void replaceAll(
    std::string& s,
    const std::string& from,
    const std::string& to)
{
    if (from.empty())
        return;
    for (std::size_t pos = 0; (pos = s.find(from, pos)) != std::string::npos;
         pos += to.size())
        s.replace(pos, from.size(), to);
}

inline void replaceTokens(
    tinyxml2::XMLElement* elem,
    const std::string& world,
    const std::string& vessel,
    const std::string& link)
{
    for (tinyxml2::XMLNode* n = elem->FirstChild(); n; n = n->NextSibling()) {
        if (tinyxml2::XMLText* text = n->ToText()) {
            std::string value = text->Value();
            replaceAll(value, "@WORLD@", world);
            replaceAll(value, "@VESSEL@", vessel);
            replaceAll(value, "@LINK@", link);
            text->SetValue(value.c_str());
        } else if (tinyxml2::XMLElement* child = n->ToElement()) {
            replaceTokens(child, world, vessel, link);
        }
    }
}

inline std::string attr(const tinyxml2::XMLElement* e, const char* name)
{
    const char* v = e ? e->Attribute(name) : nullptr;
    return v ? v : "";
}

/// base_link if the model has it, else its first link
inline tinyxml2::XMLElement* targetLink(tinyxml2::XMLElement* model)
{
    tinyxml2::XMLElement* first = nullptr;
    for (auto* l = model->FirstChildElement("link"); l;
         l = l->NextSiblingElement("link")) {
        if (!first)
            first = l;
        if (attr(l, "name") == "base_link")
            return l;
    }
    return first;
}

/// Finds <sensor name="..."> in any link of the model
inline tinyxml2::XMLElement* findSensor(
    tinyxml2::XMLElement* model,
    const std::string& name)
{
    for (auto* l = model->FirstChildElement("link"); l;
         l = l->NextSiblingElement("link"))
        for (auto* s = l->FirstChildElement("sensor"); s;
             s = s->NextSiblingElement("sensor"))
            if (attr(s, "name") == name)
                return s;
    return nullptr;
}

}  // namespace detail

inline Result apply(
    tinyxml2::XMLDocument& doc,
    tinyxml2::XMLElement* model,
    const tinyxml2::XMLElement* sensors,
    const std::string& world,
    const std::string& vessel)
{
    Result result;
    if (world.empty())
        result.warnings.push_back(
            "the world name is unknown: the radar's lidar topic will be wrong");
    tinyxml2::XMLElement* link = detail::targetLink(model);
    const std::string link_name = detail::attr(link, "name");

    for (const tinyxml2::XMLElement* cmd = sensors->FirstChildElement("sensor");
         cmd;
         cmd = cmd->NextSiblingElement("sensor")) {
        const std::string name = detail::attr(cmd, "name");
        if (name.empty()) {
            result.warnings.push_back("a <sensor> without a name was skipped");
            continue;
        }

        if (tinyxml2::XMLElement* existing = detail::findSensor(model, name)) {
            for (const auto* c = cmd->FirstChildElement(); c;
                 c = c->NextSiblingElement())
                while (auto* old = existing->FirstChildElement(c->Name()))
                    existing->DeleteChild(old);
            for (const auto* c = cmd->FirstChildElement(); c;
                 c = c->NextSiblingElement())
                existing->InsertEndChild(c->DeepClone(&doc));

            const auto* parent = existing->Parent()
                                     ? existing->Parent()->ToElement()
                                     : nullptr;
            detail::replaceTokens(
                existing,
                world,
                vessel,
                detail::attr(parent, "name"));
            ++result.overridden;
        } else if (!link) {
            result.warnings.push_back("sensor '" + name + "' skipped: the model has no <link>");
        } else {
            tinyxml2::XMLNode* clone = cmd->DeepClone(&doc);
            link->InsertEndChild(clone);
            detail::replaceTokens(clone->ToElement(), world, vessel, link_name);
            ++result.added;
        }
    }
    return result;
}

}  // namespace lotusim::sdf_sensors