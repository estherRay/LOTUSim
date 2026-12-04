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

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <string>
#include <unordered_set>

/**
 * Turns the `sensors:` list of a vessel into the <sensors> block of the vessel's <lotusim_param>
 *
 * The block is applied to the model's SDF by EntitySpawner:
 *  - an entry without update_rate is an OVERRIDE of a sensor the model already has.
 *  - only the always_on field is written, so the model's other parameters are kept.
 *  - a radar also gets a lidar (named "<radar>_lidar") by default as it depends on it.
 *
 * Invalid entries are skipped with a message on stderr.
 */
namespace lotusim::scenario::sensor_parser {

// Placeholders written in the generated XML and filled in by EntitySpawner when the vessel is spawned.
inline constexpr const char* kTokenWorld = "@WORLD@";
inline constexpr const char* kTokenVessel = "@VESSEL@";
inline constexpr const char* kTokenLink = "@LINK@";

// default lidar settings that are added with every radar
namespace lidar {
inline constexpr int kSamples = 360;
inline constexpr double kMinAngle = -3.14159;
inline constexpr double kMaxAngle = 3.14159;
inline constexpr double kVerticalAngle = 0.2618;
inline constexpr double kRangeResolution = 0.01;
inline constexpr double kNoiseStddev = 0.01;
inline constexpr double kMinUpdateRate = 10.0;
inline constexpr double kDefaultMinRange = 5.0;
inline constexpr double kDefaultMaxRange = 100.0;
inline constexpr bool kVisualize = true;
}  // namespace lidar

// ── helpers ──────────────────────────────────────────────────────────────────

// sensor types handled by lotusim_sensor_plugin.cpp
inline bool isSupportedType(const std::string& type)
{
    static const std::unordered_set<std::string> types = {
        "imu",
        "ais",
        "subsea_pressure",
        "radar",
        "sector_scanner"};
    return types.count(type) > 0;
}

inline bool isValidName(const std::string& s, bool allow_dash)
{
    if (s.empty())
        return false;
    if (!(std::isalpha(static_cast<unsigned char>(s[0])) || s[0] == '_'))
        return false;
    return std::all_of(s.begin(), s.end(), [allow_dash](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) || c == '_' ||
               (allow_dash && c == '-');
    });
}

// 12 digits to keep precision
inline std::string number(double v)
{
    std::ostringstream o;
    o << std::setprecision(12) << v;
    return o.str();
}

template <typename T>
inline T valueOr(const YAML::Node& node, const std::string& key, T default_val)
{
    if (node && node[key]) {
        try {
            return node[key].as<T>();
        } catch (const YAML::Exception& e) {
            fprintf(
                stderr,
                "[ScenarioParser] Bad value for key '%s': %s\n",
                key.c_str(),
                e.what());
        }
    }
    return default_val;
}

inline std::string gaussianNoise(const YAML::Node& n)
{
    return "<noise type=\"gaussian\"><mean>" +
           number(valueOr<double>(n, "mean", 0.0)) + "</mean><stddev>" +
           number(valueOr<double>(n, "stddev", 0.0)) + "</stddev></noise>";
}

inline std::string imuNoise(const YAML::Node& noise)
{
    std::string inner;
    for (const char* group : {"angular_velocity", "linear_acceleration"}) {
        if (!noise[group] || !noise[group].IsMap())
            continue;
        inner += std::string("<") + group + ">";
        for (const char* axis : {"x", "y", "z"})
            inner += std::string("<") + axis + ">" +
                     gaussianNoise(noise[group]) + "</" + axis + ">";
        inner += std::string("</") + group + ">";
    }
    return inner.empty() ? "" : "<imu>" + inner + "</imu>";
}

inline std::string poseText(const YAML::Node& pose)
{
    std::string out;
    for (std::size_t i = 0; i < pose.size(); ++i)
        out += (i ? " " : "") + number(pose[i].as<double>());
    return out;
}

inline std::string lidarSensor(
    const std::string& name,
    const std::string& pose,
    double update_rate,
    double min_range,
    double max_range)
{
    return "<sensor name=\"" + name + "\" type=\"gpu_lidar\"><pose>" + pose +
           "</pose><always_on>true</always_on><update_rate>" +
           number(std::max(lidar::kMinUpdateRate, update_rate)) +
           "</update_rate><visualize>" +
           (lidar::kVisualize ? "true" : "false") +
           "</visualize><ray><scan><horizontal><samples>" +
           std::to_string(lidar::kSamples) +
           "</samples><resolution>1</resolution><min_angle>" +
           number(lidar::kMinAngle) + "</min_angle><max_angle>" +
           number(lidar::kMaxAngle) +
           "</max_angle></horizontal><vertical><samples>1</samples>"
           "<min_angle>" +
           number(lidar::kVerticalAngle) + "</min_angle><max_angle>" +
           number(lidar::kVerticalAngle) +
           "</max_angle></vertical></scan><range><min>" + number(min_range) +
           "</min><max>" + number(max_range) + "</max><resolution>" +
           number(lidar::kRangeResolution) +
           "</resolution></range><noise><type>gaussian</type><mean>0.0</mean>"
           "<stddev>" +
           number(lidar::kNoiseStddev) + "</stddev></noise></ray></sensor>";
}

// topic the radar reads the lidar from. The world, vessel and link are filled in by EntitySpawner
inline std::string lidarTopic(const std::string& lidar_name)
{
    return std::string("world/") + kTokenWorld + "/model/" + kTokenVessel +
           "/link/" + kTokenLink + "/sensor/" + lidar_name + "/scan/points";
}

// Appends `<sensors>...</sensors>` to `xml` (nothing if there are no sensors)
inline void appendSensors(std::string& xml, const YAML::Node& node)
{
    if (!node || !node.IsSequence() || node.size() == 0)
        return;

    std::unordered_set<std::string> names;
    std::string block;

    for (const auto& s : node) {
        const std::string name = valueOr<std::string>(s, "name", "");
        const std::string type = valueOr<std::string>(s, "type", "");

        if (!isValidName(name, true)) {
            fprintf(
                stderr,
                "[ScenarioParser] sensor skipped: invalid name '%s'\n",
                name.c_str());
            continue;
        }
        if (!names.insert(name).second) {
            fprintf(
                stderr,
                "[ScenarioParser] sensor skipped: duplicate name '%s'\n",
                name.c_str());
            continue;
        }

        // Override of a sensor that exists in the model
        if (!s["update_rate"]) {
            block += "<sensor name=\"" + name + "\">";
            if (s["always_on"])
                block += std::string("<always_on>") +
                         (valueOr<bool>(s, "always_on", true) ? "true"
                                                               : "false") +
                         "</always_on>";
            block += "</sensor>";
            continue;
        }

        // New sensor
        if (!isSupportedType(type)) {
            fprintf(
                stderr,
                "[ScenarioParser] sensor '%s' skipped: unsupported type '%s'\n",
                name.c_str(),
                type.c_str());
            continue;
        }
        std::string pose = "0 0 0 0 0 0";
        if (s["pose"]) {
            if (!s["pose"].IsSequence() || s["pose"].size() != 6) {
                fprintf(
                    stderr,
                    "[ScenarioParser] sensor '%s' skipped: pose needs 6 values\n",
                    name.c_str());
                continue;
            }
            pose = poseText(s["pose"]);
        }
        const std::string lidar_name = name + "_lidar";
        if (type == "radar" && !names.insert(lidar_name).second) {
            fprintf(
                stderr,
                "[ScenarioParser] sensor '%s' skipped: '%s' is already used\n",
                name.c_str(),
                lidar_name.c_str());
            continue;
        }

        const double update_rate = valueOr<double>(s, "update_rate", 1.0);

        std::string params;
        if (s["params"] && s["params"].IsMap()) {
            for (const auto& p : s["params"]) {
                const std::string key = p.first.as<std::string>();
                if (!isValidName(key, false)) {
                    fprintf(
                        stderr,
                        "[ScenarioParser] sensor '%s': parameter '%s' ignored\n",
                        name.c_str(),
                        key.c_str());
                    continue;
                }
                params += "<" + key + ">" + number(p.second.as<double>()) +
                          "</" + key + ">";
            }
        }

        std::string noise;
        if (s["noise"] && s["noise"].IsMap()) {
            if (type == "imu")
                noise = imuNoise(s["noise"]);
            else if (type == "subsea_pressure" && s["noise"]["measurement"])
                noise = "<pressure>" + gaussianNoise(s["noise"]["measurement"]) +
                        "</pressure>";
            // ais, radar and sector_scanner do not read any noise
        }

        block += "<sensor name=\"" + name + "\" type=\"custom\" gz:type=\"" +
                 type + "\"><always_on>true</always_on><update_rate>" +
                 number(update_rate) + "</update_rate><pose>" + pose +
                 "</pose>" + params + noise;
        if (type == "radar")
            block += "<lidar_gz_topic>" + lidarTopic(lidar_name) +
                     "</lidar_gz_topic>";
        block += "</sensor>";

        if (type == "radar") {
            const YAML::Node radar_params = s["params"];
            block += lidarSensor(
                lidar_name,
                pose,
                update_rate,
                valueOr<double>(radar_params, "min_range", lidar::kDefaultMinRange),
                valueOr<double>(radar_params, "max_range", lidar::kDefaultMaxRange)
            );
        }
    }

    if (!block.empty())
        xml += "    <sensors>" + block + "</sensors>\n";
}
}  // namespace lotusim::scenario::sensor_parser