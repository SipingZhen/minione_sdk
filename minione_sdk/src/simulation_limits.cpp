#include "minione_sdk/simulation_limits.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

namespace minione
{
SimulationJointLimits load_simulation_limits(const Config& config, const std::string& path)
{
    const auto limits = YAML::LoadFile(path.empty() ? MINIONE_SIMULATION_LIMITS : path)["joints"];
    if (!limits.IsMap() || limits.size() != kNumJoints || config.joints.size() != kNumJoints)
    {
        throw std::runtime_error("simulation limits require the 21 active Minione joints");
    }

    SimulationJointLimits out{};
    for (std::size_t i = 0; i < out.size(); ++i)
    {
        const auto& name = config.joints[i].name;
        const auto entry = limits[name];
        if (!entry.IsMap())
        {
            throw std::runtime_error("missing simulation limits for " + name);
        }
        const SimulationJointLimit joint{
            entry["lower_rad"].as<double>(), entry["upper_rad"].as<double>(),
            entry["velocity_rad_s"].as<double>(), entry["effort_nm"].as<double>(),
        };
        if (!std::isfinite(joint.lower_rad) || !std::isfinite(joint.upper_rad) || joint.lower_rad >= joint.upper_rad ||
            !std::isfinite(joint.velocity_rad_s) || joint.velocity_rad_s <= 0 ||
            !std::isfinite(joint.effort_nm) || joint.effort_nm <= 0)
        {
            throw std::runtime_error("invalid simulation limits for " + name);
        }
        out[i] = joint;
    }
    return out;
}
} // namespace minione
