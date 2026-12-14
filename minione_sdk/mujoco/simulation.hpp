#pragma once

#include "minione_sdk/onnx_policy.hpp"
#include "minione_sdk/recorder.hpp"
#include "minione_sdk/simulation_limits.hpp"

#include <mujoco/mujoco.h>

#include <fstream>

namespace minione::mujoco_sim
{
using Velocity = std::array<double, 3>;
enum class Mode { Hold, Policy };

struct SimulationOptions
{
    std::string mjcf;
    std::string robot_config;
    std::string model;
    std::string policy_config;
    std::string log;
    Mode mode = Mode::Hold;
    bool fixed_base = false;
    bool record = true;
};

class Simulation
{
public:
    explicit Simulation(const SimulationOptions& options);

    void reset();
    void set_mode(Mode mode);
    void step(const Velocity& velocity);

    const mjModel* model() const { return model_.get(); }
    mjData* data() { return data_.get(); }
    double time() const { return data_->time; }
    double timestep() const { return model_->opt.timestep; }
    int base_id() const { return base_id_; }
    Mode mode() const { return mode_; }
    std::array<double, 3> base_position() const;

private:
    struct Joint
    {
        int position;
        int velocity;
        int motor;
    };

    BaseImu read_imu() const;
    void log_sample(const Velocity& velocity, const BaseImu& imu, const JointStates& states,
                    const MotorCommands& targets, const JointValues& torques);

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    Config config_;
    const SimulationJointLimits limits_;
    std::array<Joint, kNumJoints> joints_{};
    int base_id_ = -1;
    int root_position_ = -1;
    OnnxLocomotionModel policy_;
    MotorCommands hold_{};
    LocomotionRunner runner_;
    Mode mode_;
    std::chrono::nanoseconds timestep_{};
    std::chrono::nanoseconds tick_{};
    std::chrono::nanoseconds next_log_{};
    std::ofstream log_;
    std::shared_ptr<RunRecorder> recorder_;
};

int run_viewer(Simulation& simulation, double duration);
} // namespace minione::mujoco_sim
