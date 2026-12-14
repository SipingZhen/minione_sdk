#pragma once

#include "minione_sdk/robot.hpp"

namespace minione
{
struct SimulationJointLimit
{
    double lower_rad;
    double upper_rad;
    double velocity_rad_s;
    double effort_nm;
};

using SimulationJointLimits = std::array<SimulationJointLimit, kNumJoints>;

// Training-side limits in SDK joint order. Hardware calibration is independent.
SimulationJointLimits load_simulation_limits(const Config& config, const std::string& path = {});
} // namespace minione
