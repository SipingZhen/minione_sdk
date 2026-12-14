#include "minione_sdk/policy.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace minione
{
PolicyConfig load_policy_config(const std::string& path)
{
    const auto document = YAML::LoadFile(path);
    const auto root = document["run"] ? document["run"] : document;
    const auto joints = root["joint_names"];
    const auto positions = root["default_joint_pos"];
    const auto scales = root["action_scale"];
    const auto stiffness = root["joint_stiffness"];
    const auto damping = root["joint_damping"];
    for (const auto& values : {joints, positions, scales, stiffness, damping})
    {
        if (!values.IsSequence() || values.size() != kNumJoints)
        {
            throw std::invalid_argument("policy requires 21 entries each in joint_names, default_joint_pos, "
                                        "action_scale, joint_stiffness and joint_damping");
        }
    }

    PolicyConfig policy{};
    for (std::size_t i = 0; i < policy.size(); ++i)
    {
        policy[i] = {joints[i].as<std::string>(), positions[i].as<double>(), scales[i].as<double>(),
                     stiffness[i].as<double>(), damping[i].as<double>()};
    }
    return policy;
}

Policy::Policy(const Config& robot_config, const PolicyConfig& policy_config) : config_(policy_config)
{
    if (robot_config.joints.size() != kNumJoints)
    {
        throw std::invalid_argument("policy requires all 21 SDK joints");
    }

    std::array<bool, kNumJoints> seen{};
    for (std::size_t i = 0; i < config_.size(); ++i)
    {
        const auto& joint = config_[i];
        const int index = robot_config.getJointsIndex(joint.name);
        if (joint.name.empty() || index < 0 || seen[index])
        {
            throw std::invalid_argument("unknown or duplicate policy joint: " + joint.name);
        }
        if (!std::isfinite(joint.default_joint_pos) || !std::isfinite(joint.action_scale) ||
            !std::isfinite(joint.kp) || joint.kp < 0 || !std::isfinite(joint.kd) || joint.kd < 0)
        {
            throw std::invalid_argument("invalid policy parameters: " + joint.name);
        }
        seen[index] = true;
        indices_[i] = static_cast<std::size_t>(index);
    }
}

PolicyObservation Policy::compute_observation(const RobotHardwareStatus& status) const
{
    const auto joints = status.joint_states();
    PolicyObservation observation{};
    for (std::size_t i = 0; i < config_.size(); ++i)
    {
        const auto& state = joints[indices_[i]];
        const double offset = state.position_rad - config_[i].default_joint_pos;
        if (!state.valid || state.fault != 0 || !std::isfinite(offset) || !std::isfinite(state.velocity_rad_s))
        {
            throw std::runtime_error("invalid feedback for policy joint: " + config_[i].name);
        }
        observation.joint_pos_offset[i] = offset;
        observation.joint_vel[i] = state.velocity_rad_s;
    }
    return observation;
}

MotorCommands Policy::compute_command(const JointValues& actions) const
{
    MotorCommands motorcmd{};
    for (std::size_t i = 0; i < actions.size(); ++i)
    {
        const auto& joint = config_[i];
        const double target = joint.default_joint_pos + joint.action_scale * actions[i];
        if (!std::isfinite(target))
        {
            throw std::invalid_argument("invalid policy action for joint: " + joint.name);
        }
        auto& command = motorcmd[indices_[i]];
        command.pos = target;
        command.kp = joint.kp;
        command.kd = joint.kd;
        command.motor_id = static_cast<int>(indices_[i]);
    }
    return motorcmd;
}

LocomotionPolicy::LocomotionPolicy(const Config& robot_config, const PolicyConfig& policy_config,
                                   const LocomotionConfig& control_config)
    : policy_(robot_config, policy_config), config_(control_config)
{
    if (!std::isfinite(config_.max_forward_speed) || config_.max_forward_speed < 0 ||
        !std::isfinite(config_.clip_observations) || config_.clip_observations <= 0 ||
        config_.clip_observations > std::numeric_limits<float>::max() ||
        !std::isfinite(config_.clip_actions) || config_.clip_actions <= 0 ||
        !std::all_of(config_.command_scale.begin(), config_.command_scale.end(),
                     [](double scale) { return std::isfinite(scale); }))
    {
        throw std::invalid_argument("invalid locomotion policy settings");
    }
}

MotorCommands LocomotionPolicy::step(const RobotHardwareStatus& status, const LocomotionInput& input,
                                     const LocomotionInference& infer)
{
    try
    {
        const auto joints = policy_.compute_observation(status);
        auto command = input.command;
        for (std::size_t i = 0; i < command.size(); ++i)
        {
            command[i] *= config_.command_scale[i];
            if (!std::isfinite(command[i]))
            {
                throw std::invalid_argument("non-finite locomotion velocity command");
            }
        }
        auto& forward = command[0];
        auto& yaw = command[2];
        if (forward >= 0 && forward < 0.3)
        {
            forward = 0;
        }
        forward = std::clamp(forward, -0.5, config_.max_forward_speed);
        if (std::abs(yaw) < 0.3)
        {
            yaw = 0;
        }
        if (forward > 0.6)
        {
            yaw = std::clamp(yaw, -1.0, 1.0);
        }

        std::array<float, kLocomotionFrameSize> frame{};
        auto output = frame.begin();
        const auto append = [&](const auto& values) {
            for (double value : values)
            {
                if (!std::isfinite(value))
                {
                    throw std::invalid_argument("non-finite locomotion observation");
                }
                *output++ = static_cast<float>(std::clamp(value, -config_.clip_observations,
                                                          config_.clip_observations));
            }
        };
        append(command);
        append(input.base_angular_velocity);
        append(input.base_roll_pitch);
        append(joints.joint_pos_offset);
        append(joints.joint_vel);
        append(last_actions_);

        if (initialized_)
        {
            std::move(history_.begin() + frame.size(), history_.end(), history_.begin());
            std::copy(frame.begin(), frame.end(), history_.end() - frame.size());
        }
        else
        {
            for (std::size_t offset = 0; offset < history_.size(); offset += frame.size())
            {
                std::copy(frame.begin(), frame.end(), history_.begin() + offset);
            }
        }

        const auto raw = infer(history_);
        auto actions = raw;
        for (auto& value : actions)
        {
            if (!std::isfinite(value))
            {
                throw std::invalid_argument("non-finite locomotion action");
            }
            value = std::clamp(value, -config_.clip_actions, config_.clip_actions);
        }
        auto motorcmd = policy_.compute_command(actions);
        trace_ = {trace_.id + 1, history_, raw, actions};
        last_actions_ = actions;
        initialized_ = true;
        return motorcmd;
    }
    catch (...)
    {
        reset();
        throw;
    }
}

void LocomotionPolicy::reset()
{
    history_.fill(0);
    last_actions_.fill(0);
    initialized_ = false;
}

BaseImu transform_imu(const BaseImu& imu, const JointState& waist, std::string_view source,
                      std::string_view destination)
{
    const auto valid = [](std::string_view f) { return f == "base_link" || f == "waist_yaw_link"; };
    if (!valid(source) || !valid(destination)) throw std::invalid_argument("unknown IMU frame");
    if (source == destination) return imu;
    if (!waist.valid || waist.fault || !std::isfinite(waist.position_rad) || !std::isfinite(waist.velocity_rad_s))
        throw std::invalid_argument("invalid waist_yaw_joint for IMU conversion");

    const double sign = source == "base_link" ? 1.0 : -1.0;
    const double a = sign * waist.position_rad;
    const auto [x, y, z, w] = imu.orientation_xyzw;
    const auto [gx, gy, gz] = imu.angular_velocity;
    const double s = std::sin(a / 2), c = std::cos(a / 2);
    // q_world_dest = q_world_source * Rz(a), gyro_dest = Rz(-a) gyro_source + da/dt.
    return {{x*c + y*s, y*c - x*s, z*c + w*s, w*c - z*s},
            {gx*std::cos(a) + gy*std::sin(a), gy*std::cos(a) - gx*std::sin(a),
             gz + sign * waist.velocity_rad_s}};
}

LocomotionInput make_locomotion_input(const std::array<double, 3>& command, const BaseImu& imu)
{
    auto [x, y, z, w] = imu.orientation_xyzw;
    const double norm = std::hypot(std::hypot(x, y), std::hypot(z, w));
    if (!std::isfinite(norm) || norm < 0.5 ||
        !std::all_of(imu.angular_velocity.begin(), imu.angular_velocity.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::all_of(command.begin(), command.end(), [](double value) { return std::isfinite(value); }))
    {
        throw std::invalid_argument("invalid base IMU or velocity command");
    }
    x /= norm;
    y /= norm;
    z /= norm;
    w /= norm;
    const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    const double pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
    return {command, imu.angular_velocity, {roll, pitch}};
}

LocomotionRunner::LocomotionRunner(const Config& robot_config, const PolicyConfig& policy_config,
                                   LocomotionInference infer, std::chrono::nanoseconds period,
                                   const LocomotionConfig& control_config)
    : policy_(robot_config, policy_config, control_config), infer_(std::move(infer)), period_(period)
{
    if (!infer_ || period_ <= std::chrono::nanoseconds::zero())
    {
        throw std::invalid_argument("locomotion runner requires inference and a positive period");
    }
}

namespace
{
LocomotionInput checked_input(const std::array<double, 3>& command, const BaseImu& imu)
{
    const auto input = make_locomotion_input(command, imu);
    const auto& angles = input.base_roll_pitch;
    if (std::cos(angles[0]) * std::cos(angles[1]) <= 0.3)
    {
        throw std::runtime_error("base tilt exceeds locomotion threshold");
    }
    return input;
}
}

const MotorCommands& LocomotionRunner::step(const RobotHardwareStatus& status,
                                           const std::array<double, 3>& command, const BaseImu& imu)
{
    try
    {
        target_ = policy_.step(status, checked_input(command, imu), infer_);
        initialized_ = false;
        return target_;
    }
    catch (...)
    {
        reset();
        throw;
    }
}

const MotorCommands& LocomotionRunner::update(std::chrono::nanoseconds time, const RobotHardwareStatus& status,
                                             const std::array<double, 3>& command, const BaseImu& imu)
{
    try
    {
        const auto input = checked_input(command, imu);
        if (initialized_ && time < last_tick_)
        {
            reset();
        }
        if (!initialized_ || time - last_step_ >= period_)
        {
            target_ = policy_.step(status, input, infer_);
            last_step_ = time;
            initialized_ = true;
        }
        last_tick_ = time;
        return target_;
    }
    catch (...)
    {
        reset();
        throw;
    }
}

void LocomotionRunner::reset()
{
    policy_.reset();
    target_ = {};
    initialized_ = false;
}
} // namespace minione
