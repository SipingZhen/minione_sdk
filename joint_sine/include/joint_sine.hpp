#pragma once

#include "minione_sdk/robot.hpp"

#include <array>
#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace minione_sine
{

enum class ControlMode
{
    Position,
    Torque,
};

enum class OtherJointsMode
{
    Hold,
    ZeroTorque,
};

struct UrdfJointLimit
{
    double lower_rad = 0.0;
    double upper_rad = 0.0;
    double effort_nm = 0.0;
    double velocity_rad_s = 0.0;
};

struct SineTargetConfig
{
    std::string joint_name;
    int joint_index = -1;
    double frequency_hz = 0.0;
    double amplitude = 0.0;              // rad in Position mode, N*m in Torque mode
    std::optional<double> center_rad;    // std::nullopt means "auto" (startup measured position)
    double phase_rad = 0.0;
    double kp = 20.0;
    double kd = 1.5;
    ControlMode control_mode = ControlMode::Position;
};

struct SineConfig
{
    std::string config_path;
    std::string robot_config_path;
    std::string urdf_path;
    std::vector<SineTargetConfig> targets;

    ControlMode default_control_mode = ControlMode::Position;
    double default_kp = 20.0;
    double default_kd = 1.5;

    OtherJointsMode other_joints_mode = OtherJointsMode::Hold;
    double hold_kp = 15.0;
    double hold_kd = 1.0;

    double control_hz = 500.0;
    double ramp_duration_s = 2.0;
    double fade_in_s = 1.0;
    double duration_s = 0.0;             // 0 means run until interrupted
    double startup_timeout_s = 5.0;

    bool hot_reload = false;
    bool enforce_urdf_limits = true;

    double print_hz = 5.0;
    std::string log_csv;
};

struct SineOverrides
{
    std::optional<std::string> robot_config_path;
    std::optional<std::string> joint_name;
    std::optional<double> frequency_hz;
    std::optional<double> amplitude;
    std::optional<double> center_rad;
    bool center_auto = false;
    std::optional<double> duration_s;
    std::optional<std::string> log_csv;
    std::optional<bool> hot_reload;
};

struct SampleResult
{
    minione::MotorCommands commands{};
    bool ramping = false;
    bool finished = false;
};

// Parse revolute joint limits from a URDF file without external XML dependencies.
std::map<std::string, UrdfJointLimit> load_urdf_joint_limits(const std::string& urdf_path);

// Load and validate sine_config.yaml together with robot_config and optional URDF limits.
SineConfig load_sine_config(const std::string& sine_config_path,
                            const minione::Config& robot_config,
                            const SineOverrides& overrides = {});

// Resolve robot_config path from sine_config.yaml (applying CLI override if provided).
std::string resolve_robot_config_path(const std::string& sine_config_path,
                                      const SineOverrides& overrides = {});

// Validate static bounds (and optionally runtime startup centers) against URDF limits.
// Returns warning messages (non-empty when enforce_urdf_limits=false and a limit is exceeded).
// Throws std::invalid_argument when enforce_urdf_limits=true and a limit is violated.
std::vector<std::string> validate_limits(
    const SineConfig& config,
    const std::map<std::string, UrdfJointLimit>& limits,
    const minione::JointValues* startup_positions = nullptr);

// C1-continuous sine wave command generator with smooth center ramp and amplitude fade-in.
class SineGenerator
{
public:
    SineGenerator(const SineConfig& config, const minione::JointValues& start_positions);

    SampleResult evaluate(double elapsed_s) const;

    const std::array<double, minione::kNumJoints>& centers() const { return centers_; }
    double ramp_duration_s() const { return ramp_duration_s_; }

private:
    SineConfig config_;
    minione::JointValues start_positions_{};
    minione::JointValues centers_{};
    std::array<int, minione::kNumJoints> target_slot_{};
    double ramp_duration_s_ = 0.0;
};

// Lightweight 21-DOF damped rigid-joint plant for offline --sim testing.
class SimPlant
{
public:
    SimPlant(const minione::Config& robot_config,
             const std::map<std::string, UrdfJointLimit>& limits,
             double inertia = 0.04,
             double damping = 0.18);

    void step(const minione::MotorCommands& commands, double dt, int substeps = 4);
    const minione::JointStates& states() const { return states_; }
    const minione::Config& effective_config() const { return effective_config_; }
    bool used_urdf_effort_fallback() const { return used_urdf_effort_fallback_; }

private:
    minione::Config effective_config_;
    std::array<double, minione::kNumJoints> lower_{};
    std::array<double, minione::kNumJoints> upper_{};
    minione::JointStates states_{};
    double inertia_ = 0.04;
    double damping_ = 0.18;
    bool used_urdf_effort_fallback_ = false;
};

const char* to_string(ControlMode mode);
const char* to_string(OtherJointsMode mode);

} // namespace minione_sine
