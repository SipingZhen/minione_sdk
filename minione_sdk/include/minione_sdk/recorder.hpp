#pragma once

#include "minione_sdk/policy.hpp"
#include "minione_sdk/stages.hpp"

namespace minione
{
using BasePose = std::array<double, 7>; // x,y,z,qx,qy,qz,qw
struct CommandTag
{
    Stage stage = Stage::Init;
    uint64_t inference_id = 0;
    BasePose base{0, 0, 0, 0, 0, 0, 1};
};

// Single producer per stream. The worker never touches ROS, CAN or the model.
class RunRecorder
{
public:
    static std::shared_ptr<RunRecorder> open(const std::string& source, const Config& config,
                                             const std::string& model, const std::string& policy);
    ~RunRecorder();
    void inference(ControlTime time, const InferenceTrace& trace);
    void control(ControlTime time, const CommandTag& tag, const JointStates& states,
                 const MotorCommands* targets, const JointValues& joint_effort,
                 const JointValues& sent, const JointStates& motors, bool write_ok = true);

private:
    struct Impl;
    explicit RunRecorder(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};
} // namespace minione
