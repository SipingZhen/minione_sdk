#include "minione_sdk/robot.hpp"

#include "convert.h"
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <set>
#include <stdexcept>
#include <utility>

namespace minione
{
namespace
{
void apply_ports(Config& config, const YAML::Node& ports)
{
    if (!ports.IsMap())
    {
        throw std::invalid_argument("can_ports must map CAN numbers to auto or absolute device paths");
    }
    std::set<int> seen;
    for (const auto& entry : ports)
    {
        const int id = entry.first.as<int>();
        const auto device = entry.second.as<std::string>();
        if (id < 1 || id > 255 || !config.can_ports.count(id) || !seen.insert(id).second)
        {
            throw std::invalid_argument("unknown or duplicate CAN port " + std::to_string(id));
        }
        if (device != "auto" && !std::filesystem::path(device).is_absolute())
        {
            throw std::invalid_argument("CAN " + std::to_string(id) + " requires auto or an absolute device path");
        }
        config.can_ports.at(id) = device;
    }
}

template<class T>
T value_or(const YAML::Node& node, const char* key, T fallback)
{
    const auto field = node[key];
    return field ? field.as<T>() : fallback;
}

ParallelAnkleConfig parse_ankle(const YAML::Node& node)
{
    const auto slot = node["upper_slot"].as<std::string>();
    if (slot != "pitch" && slot != "roll")
        throw std::invalid_argument("upper_slot must be pitch or roll");
    return {node["crank_mm"].as<double>(), node["half_width_mm"].as<double>(),
            node["upper_height_mm"].as<double>(), node["lower_height_mm"].as<double>(),
            slot == "pitch", node["max_actuator_effort_nm"].as<std::array<double, 2>>()};
}

std::chrono::milliseconds interval(const YAML::Node& node, const char* key, int default_ms)
{
    const int value = value_or(node, key, default_ms);
    if (value <= 0)
    {
        throw std::runtime_error(std::string(key) + " must be positive");
    }
    return std::chrono::milliseconds(value);
}
}

int Config::getJointsIndex(std::string_view name) const
{
    const auto it = std::find_if(joints.begin(), joints.end(),
                                 [name](const JointConfig& joint) { return joint.name == name; });
    return it == joints.end() ? -1 : static_cast<int>(it - joints.begin());
}

Config load_config(const std::string& path)
{
    const auto root = YAML::LoadFile(path);
    Config config{{}, interval(root, "period_ms", 20),
                  interval(root, "feedback_timeout_ms", 150),
                  interval(root, "command_timeout_ms", 200)};
    // Keep the hardware cadence of existing, individually calibrated profiles.
    config.pd_period = interval(root, "pd_period_ms", static_cast<int>(config.period.count()));
    const auto ankle_mode = value_or(root, "ankle_mode", std::string("unconfigured"));
    if (ankle_mode == "direct")
    {
        config.ankle_mode = AnkleMode::Direct;
    }
    else if (ankle_mode == "parallel")
    {
        config.ankle_mode = AnkleMode::Parallel;
        // Profiles with externally injected transmissions may omit built-in geometry.
        if (const auto ankles = root["parallel_ankle"])
        {
            config.left_ankle = parse_ankle(ankles["left"]);
            config.right_ankle = parse_ankle(ankles["right"]);
        }
    }
    else if (ankle_mode != "unconfigured")
    {
        throw std::invalid_argument("ankle_mode must be unconfigured, direct or parallel");
    }
    const auto joints = root["joints"];
    if (!joints.IsMap() || joints.size() != kNumJoints)
    {
        throw std::runtime_error("joints must contain 21 named Minione joints");
    }

    std::set<std::string> names;
    std::set<std::pair<int, int>> addresses;
    for (const auto& entry : joints)
    {
        const auto name = entry.first.as<std::string>();
        const auto node = entry.second;
        const int can = node["can"].as<int>();
        const int id = node["id"].as<int>();
        const int direction = value_or(node, "direction", 1);
        const double zero = value_or(node, "zero_rad", 0.0);
        const double ratio = value_or(node, "ratio", 1.0);
        const double limit = value_or(node, "max_effort_nm", 0.0);
        if (name.empty() || !names.insert(name).second ||
            can < 1 || can > 255 || id < 1 || id > 30 || !addresses.emplace(can, id).second)
        {
            throw std::runtime_error(name + ": invalid or duplicate joint address");
        }
        if ((direction != 1 && direction != -1) || !std::isfinite(zero) ||
            !std::isfinite(ratio) || ratio <= 0 || !std::isfinite(limit) || limit < 0 ||
            limit / ratio > 32765.0 / TQE_SCALE)
        {
            throw std::runtime_error(name + ": invalid direction, zero, ratio or effort limit");
        }
        config.joints.push_back({name, static_cast<uint8_t>(can), static_cast<uint8_t>(id),
                                 direction, zero, ratio, limit});
        config.can_ports.emplace(can, "auto");
    }
    if (root["can_ports"])
    {
        apply_ports(config, root["can_ports"]);
    }
    if (const auto overrides = std::getenv("MINIONE_CAN_PORTS"))
    {
        apply_ports(config, YAML::Load(overrides));
    }
    std::set<std::filesystem::path> devices;
    if (const auto imu = std::getenv("MINIONE_ACTIVE_IMU_PORT"); imu && *imu)
    {
        devices.insert(std::filesystem::weakly_canonical(imu));
    }
    for (const auto& [id, device] : config.can_ports)
    {
        if (device != "auto" && !devices.insert(std::filesystem::weakly_canonical(device)).second)
        {
            throw std::invalid_argument("CAN " + std::to_string(id) + " shares a serial device: " + device);
        }
    }
    return config;
}
} // namespace minione
