#include "minione_sdk/stages.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace minione
{
Stages::Stages(const MotorCommands& stand, const SimulationJointLimits& limits,
               std::chrono::milliseconds duration)
    : stand_(stand), limits_(limits), minimum_seconds_(std::chrono::duration<double>(duration).count())
{
    for (std::size_t i = 0; i < stand.size(); ++i)
    {
        const auto& limit = limits[i];
        if (minimum_seconds_ <= 0 || !(limit.velocity_rad_s > 0) ||
            !(limit.lower_rad <= 0 && limit.upper_rad >= 0 &&
              limit.lower_rad <= stand[i].pos && stand[i].pos <= limit.upper_rad))
        {
            throw std::invalid_argument("invalid INIT/STAND target or limit at SDK index " + std::to_string(i));
        }
    }
}

void Stages::stop()
{
    active_ = settled_ = false;
    stage_ = Stage::Init;
}

bool Stages::request(Request event, ControlTime now, const JointStates& joints,
                     std::optional<ControlTime> feedback_time)
{
    if (event == Request::Stop || (event == Request::Toggle && active_))
    {
        stop();
        return true;
    }
    // Recheck readiness with the same snapshot used to capture the new trajectory.
    if (posture_control())
        interpolate(now, joints, feedback_time);
    using namespace std::chrono_literals;
    if (event == Request::Policy)
    {
        if (!active_ || stage_ != Stage::Stand || !settled_)
            return false;
        begin_ = now;
        stage_ = Stage::Policy;
        return true;
    }

    // Boxing switch_mode toggles the two interpolated postures. A directed
    // stand service call must never toggle back to INIT on a retry.
    const bool switch_pose = event == Request::Switch && posture_control() && now - begin_ >= 800ms;
    const bool zero = event == Request::Toggle || (switch_pose && stage_ == Stage::Stand);
    const bool standing = active_ &&
        ((stage_ == Stage::Init && (switch_pose || (event == Request::Stand && settled_))) ||
         (stage_ == Stage::Policy && now - begin_ >= 200ms &&
          (event == Request::Switch || event == Request::Stand || event == Request::Back)));
    if (!zero && !standing)
        return false;

    // Like Bumi, capture all measured angles once. Commit only after all 21 axes pass.
    JointValues start{};
    double duration = minimum_seconds_;
    for (std::size_t i = 0; i < joints.size(); ++i)
    {
        const auto& joint = joints[i];
        const double q = joint.position_rad;
        if (!joint.valid || joint.fault || !std::isfinite(q) ||
            q < limits_[i].lower_rad - 0.01 || q > limits_[i].upper_rad + 0.01)
        {
            throw std::runtime_error("invalid starting feedback at SDK index " + std::to_string(i));
        }
        start[i] = q;
        const double distance = std::abs((zero ? 0.0 : stand_[i].pos) - q);
        duration = std::max(duration, distance / limits_[i].velocity_rad_s);
    }
    start_ = start;
    seconds_ = duration;
    begin_ = now;
    active_ = true;
    settled_ = reached_ = false;
    stable_since_.reset();
    previous_sample_.reset();
    deviation_since_.reset();
    stage_ = zero ? Stage::Init : Stage::Stand;
    return true;
}

std::optional<std::size_t> Stages::outside_target(const MotorCommands& targets) const
{
    for (std::size_t i = 0; i < targets.size(); ++i)
        if (!(targets[i].pos >= limits_[i].lower_rad && targets[i].pos <= limits_[i].upper_rad))
            return i;
    return std::nullopt;
}

MotorCommands Stages::interpolate(ControlTime now, const JointStates& joints,
                                   std::optional<ControlTime> feedback_time)
{
    if (!active_ || stage_ == Stage::Policy || now < begin_)
        throw std::logic_error("invalid INIT/STAND interpolation");
    const auto elapsed = std::chrono::duration<double>(now - begin_).count();
    const double u = std::min(1.0, elapsed / seconds_);
    MotorCommands result = stand_;
    using namespace std::chrono_literals;
    bool within = u >= 1;
    std::size_t worst = 0;
    double peak = 0;
    for (std::size_t i = 0; i < result.size(); ++i)
    {
        const double goal = stage_ == Stage::Init ? 0 : stand_[i].pos;
        result[i].pos = (1 - u) * start_[i] + u * goal;
        const auto& joint = joints[i];
        if (!joint.valid || joint.fault || !std::isfinite(joint.position_rad) ||
            !std::isfinite(joint.velocity_rad_s))
            throw std::runtime_error("invalid transition feedback at SDK index " + std::to_string(i));
        const double error = std::max(std::abs(joint.position_rad - goal) / 0.03,
                                      std::abs(joint.velocity_rad_s) / 0.25);
        if (error > peak) { peak = error; worst = i; }
        within &= error <= 1;
    }
    const auto sample = feedback_time.value_or(now);
    if (!within || sample > now || now - sample > 100ms ||
        (previous_sample_ && (sample < *previous_sample_ || sample - *previous_sample_ > 100ms)))
        stable_since_.reset();
    previous_sample_ = sample;
    if (within && sample <= now && now - sample <= 100ms && !stable_since_)
        stable_since_ = sample;
    settled_ = stable_since_ && sample - *stable_since_ >= 300ms;
    if (settled_)
    {
        reached_ = true;
        deviation_since_.reset();
    }
    else if (!reached_ && elapsed > seconds_ + 3)
        throw std::runtime_error("INIT/STAND failed to settle at SDK index " + std::to_string(worst));
    else if (reached_)
    {
        if (!deviation_since_) deviation_since_ = now;
        if (now - *deviation_since_ >= 3s)
            throw std::runtime_error("INIT/STAND lost stability at SDK index " + std::to_string(worst));
    }
    return result;
}

const char* Stages::description() const
{
    if (!active_) return "INIT waiting for 7 (Start)";
    if (stage_ == Stage::Policy) return "POLICY";
    if (!settled_ && (reached_ || stable_since_))
        return stage_ == Stage::Init ? "INIT verifying stability" : "STAND verifying stability";
    if (stage_ == Stage::Init) return settled_ ? "INIT ready for 4+6 (LB+Back)" : "INIT moving to zero";
    return settled_ ? "STAND ready for 4+2 (LB+X) or 4+6 (return to INIT)" : "STAND moving";
}
} // namespace minione
