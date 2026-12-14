#pragma once

#include "minione_sdk/robot.hpp"

namespace minione
{
// Linkage coordinates are already calibrated. A supplied parallel ankle
// transmission overrides the two ankle slots in both directions.
struct MinioneTransmission
{
    static JointStates to_joints(const JointStates& actuators) { return actuators; }
    static JointValues to_actuator_efforts(const JointStates&, const JointValues& joints) { return joints; }
};
} // namespace minione
