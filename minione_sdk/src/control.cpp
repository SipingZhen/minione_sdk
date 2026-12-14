#include "minione_sdk/robot.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace minione
{
JointStates RobotHardwareStatus::joint_states() const
{
    JointStates result;
    for (std::size_t i = 0; i < result.size(); ++i)
    {
        const auto& q = motor_data[i];
        result[i] = {q.pos, q.vel, q.acc, q.tau, q.error, q.valid, q.acceleration_valid};
    }
    return result;
}

RobotHardwareStatus RobotHardwareStatus::from_joints(const JointStates& joints)
{
    RobotHardwareStatus result;
    for (std::size_t i = 0; i < joints.size(); ++i)
    {
        const auto& q = joints[i];
        result.motor_data[i] = {q.position_rad, q.velocity_rad_s, q.effort_nm, i, q.fault,
                                q.acceleration_rad_s2, q.valid, q.acceleration_valid};
    }
    return result;
}

double compute_joint_torque(const MotorCmd& command, const JointState& state, double max_effort_nm)
{
    if (!std::isfinite(command.pos) || !std::isfinite(command.vel) || !std::isfinite(command.tau) ||
        !std::isfinite(command.kp) || command.kp < 0 || !std::isfinite(command.kd) || command.kd < 0 ||
        !std::isfinite(max_effort_nm) || max_effort_nm < 0)
    {
        throw std::invalid_argument("invalid joint command, gain or torque limit");
    }
    if (!state.valid || state.fault != 0 ||
        !std::isfinite(state.position_rad) || !std::isfinite(state.velocity_rad_s))
    {
        throw std::runtime_error("valid, fault-free joint feedback is required");
    }

    double torque = command.tau;
    if (command.kp != 0)
    {
        torque += command.kp * (command.pos - state.position_rad);
    }
    if (command.kd != 0)
    {
        torque += command.kd * (command.vel - state.velocity_rad_s);
    }
    if (!std::isfinite(torque))
    {
        throw std::invalid_argument("calculated joint torque is not finite");
    }
    return std::clamp(torque, -max_effort_nm, max_effort_nm);
}

JointValues compute_joint_torques(const Config& config, const MotorCommands& command, const JointStates& states)
{
    if (config.joints.size() != kNumJoints)
    {
        throw std::invalid_argument("joint torque calculation requires all 21 SDK joints");
    }
    JointValues torques{};
    for (std::size_t i = 0; i < torques.size(); ++i)
    {
        torques[i] = compute_joint_torque(command[i], states[i], config.joints[i].max_effort_nm);
    }
    return torques;
}
} // namespace minione
