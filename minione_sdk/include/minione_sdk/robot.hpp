#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace minione
{
inline constexpr std::size_t kNumJoints = 21;
using JointValues = std::array<double, kNumJoints>;

struct JointConfig
{
    std::string name;
    uint8_t can_port;
    uint8_t motor_id;
    int direction;
    double zero_rad;
    double ratio;
    double max_effort_nm;
};

enum class AnkleMode { Unconfigured, Direct, Parallel };

struct ParallelAnkleConfig
{
    double crank_mm;
    double half_width_mm;
    double upper_height_mm;
    double lower_height_mm;
    bool upper_in_pitch_slot;
    std::array<double, 2> max_actuator_effort_nm; // calibrated pitch, roll slots
};

struct Config
{
    std::vector<JointConfig> joints;
    std::chrono::milliseconds period;
    std::chrono::milliseconds feedback_timeout;
    std::chrono::milliseconds command_timeout;
    AnkleMode ankle_mode = AnkleMode::Unconfigured;
    std::chrono::milliseconds pd_period = period;
    std::map<uint8_t, std::string> can_ports;

    std::optional<ParallelAnkleConfig> left_ankle, right_ankle;

    // Zero-based SDK index, or -1 if the name is unknown.
    int getJointsIndex(std::string_view name) const;
};

Config load_config(const std::string& path);
// Resolve the selected logical buses without opening any device.
std::map<uint8_t, std::string> resolve_can_ports(const Config& config, uint8_t selected = 0);

struct JointState
{
    double position_rad = 0;
    double velocity_rad_s = 0;
    double acceleration_rad_s2 = 0;
    double effort_nm = 0;
    uint8_t fault = 0;
    bool valid = false;
    bool acceleration_valid = false;
};

using JointStates = std::array<JointState, kNumJoints>;

// Physical CAN feedback before direction, zero, ratio and linkage corrections.
struct MotorFeedback
{
    uint8_t can_port = 0;
    uint8_t motor_id = 0;
    JointState state{};
    std::chrono::steady_clock::time_point stamp{};
};

struct FeedbackSnapshot
{
    std::array<MotorFeedback, kNumJoints> motors{};
    JointStates joints{};
};

struct MotorCmd
{
    double pos = 0; // rad
    double vel = 0; // rad/s
    double tau = 0; // feedforward torque in N·m
    double kp = 0;  // N·m/rad
    double kd = 0;  // N·m·s/rad
    int motor_id = -1; // optional zero-based SDK index
};

using MotorCommands = std::array<MotorCmd, kNumJoints>;

// Calculate and limit a single joint-side torque without hardware access.
double compute_joint_torque(const MotorCmd& command, const JointState& state, double max_effort_nm);
JointValues compute_joint_torques(const Config& config, const MotorCommands& command, const JointStates& states);

struct BusState
{
    uint8_t can_port;
    int fault;
    uint8_t rx_errors;
    uint8_t tx_errors;
};

struct MotorState
{
    double pos = 0;
    double vel = 0;
    double tau = 0;
    std::size_t motor_id = 0;
    uint8_t error = 0;
    double acc = 0;
    bool valid = false;
    bool acceleration_valid = false;
};

struct RobotHardwareStatus
{
    // Bumi-compatible legacy name. Entries are calibrated joint coordinates.
    std::array<MotorState, kNumJoints> motor_data{};
    std::vector<BusState> can_data;
    std::array<std::chrono::steady_clock::time_point, kNumJoints> joint_stamps{};
    JointStates joint_states() const;
    static RobotHardwareStatus from_joints(const JointStates& joints);
};

using RobotHardwareStatusCallback = std::function<void(const RobotHardwareStatus&)>;

struct AnkleTransmissions;
struct CommandTag;
class RunRecorder;

class Robot
{
public:
    explicit Robot(const std::string& config_path);
    Robot(const std::string& config_path, AnkleTransmissions ankles);
    ~Robot();

    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;

    const Config& config() const;
    int getJointsIndex(std::string_view name) const;
    // Feedback and both command APIs use the order in Config::joints.
    std::vector<JointState> read() const;
    FeedbackSnapshot read_feedback() const;
    std::vector<BusState> read_buses() const;
    RobotHardwareStatus read_hardware_status() const;
    // Replace the subscriber. An empty callback unsubscribes.
    void subscribe_robot_hardware_status(RobotHardwareStatusCallback callback);
    void set_joint(const MotorCommands& motorcmd);
    void set_joint(const MotorCommands& command, const CommandTag& tag);
    void set_recorder(std::shared_ptr<RunRecorder> recorder);
    bool output_interrupted() const;
    void command_efforts(const std::vector<double>& effort_nm);
    void stop();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace minione
