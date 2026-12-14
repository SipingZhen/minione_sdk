#pragma once

#include "minione_sdk/robot.hpp"

namespace minione
{
struct PolicyJoint
{
    std::string name;
    double default_joint_pos = 0; // rad
    double action_scale = 0;      // rad per unit action
    double kp = 0;
    double kd = 0;
};

using PolicyConfig = std::array<PolicyJoint, kNumJoints>;

PolicyConfig load_policy_config(const std::string& path);

struct PolicyObservation
{
    JointValues joint_pos_offset{};
    JointValues joint_vel{};
};

class Policy
{
public:
    // List joints in the order expected by the model.
    Policy(const Config& robot_config, const PolicyConfig& policy_config);

    PolicyObservation compute_observation(const RobotHardwareStatus& status) const;
    // Actions are in model order. The returned commands are in SDK order.
    MotorCommands compute_command(const JointValues& actions) const;

private:
    PolicyConfig config_;
    std::array<std::size_t, kNumJoints> indices_;
};

inline constexpr std::size_t kLocomotionFrameSize = 8 + 3 * kNumJoints;
inline constexpr std::size_t kLocomotionHistorySize = 5;
using LocomotionObservation = std::array<float, kLocomotionFrameSize * kLocomotionHistorySize>;
using LocomotionInference = std::function<JointValues(const LocomotionObservation&)>;

struct LocomotionInput
{
    std::array<double, 3> command{}; // forward, lateral, yaw
    std::array<double, 3> base_angular_velocity{}; // body frame, rad/s
    std::array<double, 2> base_roll_pitch{}; // rad
};

struct LocomotionConfig
{
    std::array<double, 3> command_scale{0.5, 0.5, 1.0};
    double max_forward_speed = 1.5;
    double clip_observations = 18.0;
    double clip_actions = 18.0;
};

// Orientation rotates the IMU/base frame into the world frame.
struct BaseImu
{
    std::array<double, 4> orientation_xyzw{0, 0, 0, 1};
    std::array<double, 3> angular_velocity{};
};

// URDF waist_yaw_joint rotates about +Z. Gyro is expressed in the source body frame.
BaseImu transform_imu(const BaseImu& imu, const JointState& waist, std::string_view source,
                      std::string_view destination);

LocomotionInput make_locomotion_input(const std::array<double, 3>& command, const BaseImu& imu);

struct InferenceTrace
{
    uint64_t id = 0;
    LocomotionObservation observation{};
    JointValues raw{};
    JointValues action{};
};

class LocomotionPolicy
{
public:
    LocomotionPolicy(const Config& robot_config, const PolicyConfig& policy_config,
                     const LocomotionConfig& control_config = {});

    // Call at the model inference rate with fresh joint and IMU data.
    MotorCommands step(const RobotHardwareStatus& status, const LocomotionInput& input,
                       const LocomotionInference& infer);
    void reset();
    const InferenceTrace& trace() const { return trace_; }

private:
    InferenceTrace trace_{};
    Policy policy_;
    LocomotionConfig config_;
    LocomotionObservation history_{};
    JointValues last_actions_{};
    bool initialized_ = false;
};

class LocomotionRunner
{
public:
    LocomotionRunner(const Config& robot_config, const PolicyConfig& policy_config, LocomotionInference infer,
                     std::chrono::nanoseconds period = std::chrono::milliseconds(20),
                     const LocomotionConfig& control_config = {});

    // Use step() when an external timer already schedules inference.
    const MotorCommands& step(const RobotHardwareStatus& status, const std::array<double, 3>& command,
                             const BaseImu& imu);
    // Both simulation time and a steady-clock duration can drive this scheduler.
    // Between inference ticks it returns the last target for the faster PD loop.
    const MotorCommands& update(std::chrono::nanoseconds time, const RobotHardwareStatus& status,
                                const std::array<double, 3>& command, const BaseImu& imu);
    void reset();
    const InferenceTrace& trace() const { return policy_.trace(); }

private:
    LocomotionPolicy policy_;
    LocomotionInference infer_;
    std::chrono::nanoseconds period_;
    std::chrono::nanoseconds last_step_{};
    std::chrono::nanoseconds last_tick_{};
    MotorCommands target_{};
    bool initialized_ = false;
};
} // namespace minione
