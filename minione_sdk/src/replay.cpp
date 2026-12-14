// Offline executable. Links only the policy/control libraries, never a CAN driver.
#include "minione_sdk/onnx_policy.hpp"
#include "convert.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>

namespace
{
using namespace minione;
namespace fs = std::filesystem;

void require(bool value, const std::string& message)
{
    if (!value) throw std::runtime_error(message);
}

class Csv
{
public:
    Csv(const fs::path& file, std::size_t width) : stream_(file), name_(file.filename()), width_(width)
    {
        require(next(), "missing header: " + name_);
    }

    bool next()
    {
        if (!std::getline(stream_, line_))
        {
            require(stream_.eof(), "cannot read " + name_);
            return false;
        }
        ++row_;
        values_.clear();
        std::string_view rest(line_);
        while (true)
        {
            const auto pos = rest.find(',');
            values_.push_back(rest.substr(0, pos));
            if (pos == rest.npos) break;
            rest.remove_prefix(pos + 1);
        }
        require(values_.size() == width_, location() + " wrong column count");
        return true;
    }

    std::string_view operator[](std::size_t i) const { return values_.at(i); }
    std::string location() const { return name_ + " line " + std::to_string(row_); }

    template<typename T = double>
    T number(std::size_t i) const
    {
        const auto text = values_.at(i);
        T result{};
        const auto end = text.data() + text.size();
        const auto read = std::from_chars(text.data(), end, result);
        if (read.ec != std::errc{} || read.ptr != end || !std::isfinite(result))
            throw std::runtime_error(location() + " invalid number at column " + std::to_string(i+1));
        return result;
    }

private:
    std::ifstream stream_;
    std::string name_, line_;
    std::size_t width_, row_ = 0;
    std::vector<std::string_view> values_;
};

int replay(const fs::path& dir)
{
    constexpr std::size_t obs_size = LocomotionObservation{}.size();
    std::ifstream metadata(dir / "session.txt");
    std::string key, source, transmission;
    require(bool(metadata >> key >> source >> key >> transmission), "missing session metadata");
    require(source == "real" || source == "mujoco" || source == "gazebo", "unknown recording source");
    std::string version;
    const bool legacy = !(metadata >> key);
    if (!legacy)
        require(key == "parameters" && (metadata >> version) && version == "onnx_v1", "unknown policy format");
    const bool verify_sent = source != "real" || transmission != "parallel";
    Csv joints(dir / "joints.csv", 7);
    Config config{};
    while (joints.next())
    {
        JointConfig joint{};
        joint.name = joints[0];
        joint.max_effort_nm = joints.number(3);
        joint.direction = joints.number<int>(4);
        joint.ratio = joints.number(5);
        require(joint.ratio > 0 && std::abs(joint.direction) == 1, "invalid motor conversion");
        config.joints.push_back(joint);
    }
    require(config.joints.size() == kNumJoints, "expected 21 joints");
    Csv commands(dir / "control.csv", 12 + 13 * kNumJoints);
    Csv inferences(dir / "policy.csv", 2 + obs_size + 2 * kNumJoints);
    require(commands[0] == "time_ns" && inferences[2] == "obs_0", "unsupported CSV layout");
    for (std::size_t i = 0; i < kNumJoints; ++i)
        require(commands[12 + i * 13] == config.joints[i].name + "/valid", "joint order mismatch");

    std::unique_ptr<OnnxLocomotionModel> model;
    std::optional<Policy> policy;
    uint64_t seq = 0, frames = 0, active = 0, failed_writes = 0, policy_frames = 0;
    double action_error = 0, pd_error = 0, target_error = 0, feedback_difference = 0;
    double sent_error = 0;
    MotorCommands targets{};
    auto infer = [&] {
        if (!inferences.next()) return false;
        if (!model)
        {
            const auto params = load_policy_config(dir / "policy.yaml");
            model = std::make_unique<OnnxLocomotionModel>(dir / "policy.onnx", params, legacy);
            policy.emplace(config, model->config());
        }
        inferences.number<uint64_t>(0);
        require(inferences.number<uint64_t>(1) == ++seq, inferences.location() + " missing inference");
        LocomotionObservation observation;
        for (std::size_t i = 0; i < obs_size; ++i) observation[i] = inferences.number<float>(2+i);
        auto action = model->infer(observation);
        for (std::size_t i = 0; i < kNumJoints; ++i)
        {
            const auto raw = inferences.number(2 + obs_size + i);
            const auto clipped = inferences.number(2 + obs_size + kNumJoints + i);
            require(std::isfinite(action[i]), "invalid inference result");
            action_error = std::max(action_error, std::abs(action[i] - raw));
            const double limit = LocomotionConfig{}.clip_actions;
            action[i] = std::clamp(action[i], -limit, limit);
            action_error = std::max(action_error, std::abs(action[i] - clipped));
        }
        targets = policy->compute_command(action);
        return true;
    };
    while (commands.next())
    {
        ++frames;
        commands.number<uint64_t>(0);
        const auto id = commands.number<uint64_t>(2);
        const auto enabled = commands.number<int>(3);
        if (!commands.number<int>(4)) ++failed_writes;
        if (id)
        {
            while (seq < id) require(infer(), "missing policy row for control frame " + std::to_string(frames));
            require(seq == id && enabled && commands[1] == "POLICY", commands.location() + " invalid inference ID");
            ++policy_frames;
        }
        for (std::size_t j = 5; j < 12; ++j) commands.number(j);
        if (enabled) ++active;
        for (std::size_t i = 0; i < kNumJoints; ++i)
        {
            const auto base = 12 + i * 13;
            JointState state{};
            state.valid = commands.number<int>(base) == 1;
            state.fault = commands.number<int>(base+1);
            state.position_rad = commands.number(base+2);
            state.velocity_rad_s = commands.number(base+3);
            state.effort_nm = commands.number(base+4);
            MotorCmd cmd{};
            cmd.pos = commands.number(base+5);
            cmd.vel = commands.number(base+6);
            cmd.kp = commands.number(base+7);
            cmd.kd = commands.number(base+8);
            cmd.tau = commands.number(base+9);
            const auto torque = commands.number(base+10);
            const auto sent = commands.number(base+11);
            const auto feedback = commands.number(base+12);
            if (!enabled) continue;
            if (id)
            {
                const auto& t = targets[i];
                target_error = std::max({target_error, std::abs(t.pos - cmd.pos), std::abs(t.vel - cmd.vel),
                    std::abs(t.kp - cmd.kp), std::abs(t.kd - cmd.kd), std::abs(t.tau - cmd.tau)});
            }
            const auto calculated = compute_joint_torque(cmd, state, config.joints[i].max_effort_nm);
            pd_error = std::max(pd_error, std::abs(calculated - torque));
            if (verify_sent)
            {
                // Compare with wire quantization for direct drives. No board access.
                const auto& joint = config.joints[i];
                const auto raw = static_cast<float>(joint.direction * calculated / joint.ratio);
                double expected = calculated;
                if (source == "real") expected = std::trunc(raw * TQE_SCALE) / TQE_SCALE;
                sent_error = std::max(sent_error, std::abs(expected - sent));
            }
            feedback_difference = std::max(feedback_difference, std::abs(sent - feedback));
        }
    }
    while (infer()) {}
    require(frames != 0, "empty recording");
    std::cout << "source=" << source << " control=" << frames << " active=" << active << " inferences=" << seq
              << " applied_policy_frames=" << policy_frames << " failed_writes=" << failed_writes
              << "\nmax_action_error=" << action_error << " max_target_error=" << target_error
              << " max_pd_error_nm=" << pd_error << "\nmax_sent_error_nm=" << (verify_sent ? std::to_string(sent_error) : "skipped:parallel")
              << " peak_sent_feedback_delta_nm=" << feedback_difference << '\n';
    if (!seq) std::cout << "No policy samples. ONNX replay skipped.\n";
    std::ifstream summary(dir / "finished.txt");
    uint64_t dropped_control, dropped_policy, recorded_frames, recorded_inferences;
    require(bool(summary >> dropped_control >> dropped_policy >> recorded_frames >> recorded_inferences), "incomplete recording: missing finish marker");
    require(!dropped_control && !dropped_policy, "incomplete recording: queue overflow");
    require(frames == recorded_frames && seq == recorded_inferences, "recording row count mismatch");
    require(!failed_writes, "serial writes failed during recording");
    require(action_error <= 1e-4 && target_error <= 1e-5 && pd_error <= 1e-8 && sent_error <= 1e-7, "replay mismatch");
    return 0;
}
}

int main(int argc, char** argv)
{
    try
    {
        require(argc == 2, "usage: minione_replay SESSION_DIRECTORY");
        return replay(argv[1]);
    }
    catch (const std::exception& e)
    {
        std::cerr << "minione_replay: " << e.what() << '\n';
        return 1;
    }
}
