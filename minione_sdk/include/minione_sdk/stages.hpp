#pragma once

#include "minione_sdk/simulation_limits.hpp"
#include <optional>

namespace minione
{
enum class Stage { Init, Stand, Policy };
enum class Request { None, Toggle, Switch, Stand, Policy, Back, Stop };
using ControlTime = std::chrono::nanoseconds;

class Stages
{
public:
    Stages(const MotorCommands& stand, const SimulationJointLimits& limits,
           std::chrono::milliseconds duration = std::chrono::milliseconds(2000));
    void stop();
    bool request(Request event, ControlTime now, const JointStates& joints,
                 std::optional<ControlTime> feedback_time = std::nullopt);
    MotorCommands interpolate(ControlTime now, const JointStates& joints,
                              std::optional<ControlTime> feedback_time = std::nullopt);
    std::optional<std::size_t> outside_target(const MotorCommands& targets) const;
    Stage stage() const { return stage_; }
    bool active() const { return active_; }
    bool posture_control() const { return active_ && stage_ != Stage::Policy; }
    bool settled() const { return settled_; }
    const char* description() const;

private:
    MotorCommands stand_;
    SimulationJointLimits limits_;
    JointValues start_{};
    double minimum_seconds_;
    double seconds_ = 0;
    ControlTime begin_{};
    Stage stage_ = Stage::Init;
    bool active_ = false;
    bool settled_ = false;
    bool reached_ = false;
    std::optional<ControlTime> stable_since_, previous_sample_, deviation_since_;
};
} // namespace minione
