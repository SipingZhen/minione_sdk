#include "simulation.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace minione::mujoco_sim
{
namespace
{
void remove_element(mjSpec* spec, mjtObj type, const std::string& name)
{
    if (auto* element = mjs_findElement(spec, type, name.c_str()))
    {
        if (mjs_delete(spec, element) != 0)
        {
            throw std::runtime_error("could not remove MJCF element " + name);
        }
    }
}

mjModel* compile_model(const SimulationOptions& options, const Config& config, const SimulationJointLimits& limits)
{
    char error[1024]{};
    const std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXML(options.mjcf.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!spec)
    {
        throw std::runtime_error(error);
    }

    // The source asset describes the 25-axis robot. Leave its geometry and inertias intact.
    remove_element(spec.get(), mjOBJ_KEY, "home");
    for (const std::string joint : {"head_yaw_joint", "head_pitch_joint", "l_wrist_roll_joint", "r_wrist_roll_joint"})
    {
        remove_element(spec.get(), mjOBJ_ACTUATOR, joint + "_motor");
        remove_element(spec.get(), mjOBJ_JOINT, joint);
    }
    if (options.fixed_base)
    {
        remove_element(spec.get(), mjOBJ_JOINT, "root");
    }
    for (std::size_t i = 0; i < config.joints.size(); ++i)
    {
        const auto& joint_name = config.joints[i].name;
        const auto name = joint_name + "_motor";
        auto* element = mjs_findElement(spec.get(), mjOBJ_ACTUATOR, name.c_str());
        if (!element)
        {
            throw std::runtime_error("missing MJCF actuator " + name);
        }
        auto* motor = mjs_asActuator(element);
        if (const char* reason = mjs_setToMotor(motor); reason && *reason)
        {
            throw std::runtime_error(name + ": " + reason);
        }
        motor->inheritrange = 0;
        motor->ctrllimited = mjLIMITED_FALSE;
        motor->forcelimited = mjLIMITED_TRUE;
        motor->forcerange[0] = -limits[i].effort_nm;
        motor->forcerange[1] = limits[i].effort_nm;

        auto* joint = mjs_asJoint(mjs_findElement(spec.get(), mjOBJ_JOINT, joint_name.c_str()));
        if (!joint)
        {
            throw std::runtime_error("missing MJCF joint " + joint_name);
        }
        joint->limited = mjLIMITED_TRUE;
        joint->range[0] = limits[i].lower_rad;
        joint->range[1] = limits[i].upper_rad;
    }

    auto* model = mj_compile(spec.get(), nullptr);
    if (!model)
    {
        throw std::runtime_error(mjs_getError(spec.get()));
    }
    return model;
}

int required_id(const mjModel* model, mjtObj type, const std::string& name)
{
    const int id = mj_name2id(model, type, name.c_str());
    if (id < 0)
    {
        throw std::runtime_error("missing compiled model element " + name);
    }
    return id;
}
} // namespace

Simulation::Simulation(const SimulationOptions& options)
    : config_(load_config(options.robot_config)), limits_(load_simulation_limits(config_)),
      policy_(options.model, load_policy_config(options.policy_config)),
      hold_(Policy(config_, policy_.config()).compute_command({})),
      runner_(config_, policy_.config(), [this](const LocomotionObservation& obs) { return policy_.infer(obs); }),
      mode_(options.mode)
{
    model_.reset(compile_model(options, config_, limits_));
    const int dofs = kNumJoints + (options.fixed_base ? 0 : 6);
    if (model_->nu != kNumJoints || model_->nv != dofs || model_->opt.integrator == mjINT_RK4)
    {
        throw std::runtime_error("MuJoCo expects 21 joint motors and a split-step compatible integrator");
    }
    timestep_ = std::chrono::round<std::chrono::nanoseconds>(std::chrono::duration<double>(timestep()));
    if (timestep_ <= std::chrono::nanoseconds::zero())
    {
        throw std::runtime_error("MuJoCo physics timestep must be positive");
    }
    model_->opt.disableflags |= mjDSBL_AUTORESET;
    base_id_ = required_id(model_.get(), mjOBJ_BODY, "base_link");
    if (!options.fixed_base)
    {
        const auto root = required_id(model_.get(), mjOBJ_JOINT, "root");
        if (model_->jnt_type[root] != mjJNT_FREE || model_->jnt_bodyid[root] != base_id_)
        {
            throw std::runtime_error("MJCF root must be the floating base joint");
        }
        root_position_ = model_->jnt_qposadr[root];
    }
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
        auto& config = config_.joints[i];
        const int joint = required_id(model_.get(), mjOBJ_JOINT, config.name);
        const int motor = required_id(model_.get(), mjOBJ_ACTUATOR, config.name + "_motor");
        if (model_->jnt_type[joint] != mjJNT_HINGE || model_->actuator_trntype[motor] != mjTRN_JOINT ||
            model_->actuator_trnid[2 * motor] != joint || model_->actuator_gear[6 * motor] != 1 ||
            !model_->actuator_forcelimited[motor])
        {
            throw std::runtime_error("MJCF needs a unit-gear torque motor with force limits at " + config.name);
        }
        config.max_effort_nm = limits_[i].effort_nm;
        const auto* range = model_->jnt_range + 2 * joint;
        if (model_->jnt_limited[joint] && (hold_[i].pos < range[0] || hold_[i].pos > range[1]))
        {
            throw std::runtime_error("policy default pose is outside MJCF limits at " + config.name);
        }
        joints_[i] = {model_->jnt_qposadr[joint], model_->jnt_dofadr[joint], motor};
    }

    if (options.record) recorder_ = RunRecorder::open("mujoco", config_, options.model, options.policy_config);
    data_.reset(mj_makeData(model_.get()));
    if (!data_)
    {
        throw std::runtime_error("could not allocate MuJoCo state");
    }
    if (!options.log.empty())
    {
        if (std::filesystem::exists(options.log))
        {
            throw std::runtime_error("log already exists: " + options.log);
        }
        log_.exceptions(std::ios::failbit | std::ios::badbit);
        log_.open(options.log);
        log_ << "sim_time_s,mode,vx_cmd,vy_cmd,yaw_cmd,base_x_m,base_y_m,base_z_m,roll_rad,pitch_rad"
                ",gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s";
        for (const auto& joint : config_.joints)
        {
            log_ << ',' << joint.name << "/q_rad," << joint.name << "/dq_rad_s," << joint.name
                 << "/target_rad," << joint.name << "/torque_nm";
        }
        log_ << '\n';
    }
    reset();
}

void Simulation::reset()
{
    mj_resetData(model_.get(), data_.get());
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
        data_->qpos[joints_[i].position] = hold_[i].pos;
    }
    mj_forward(model_.get(), data_.get());
    runner_.reset();
    tick_ = next_log_ = std::chrono::nanoseconds::zero();
}

void Simulation::set_mode(Mode mode)
{
    mode_ = mode;
    runner_.reset();
}

std::array<double, 3> Simulation::base_position() const
{
    const auto* pos = root_position_ >= 0 ? data_->qpos + root_position_ : data_->xpos + 3 * base_id_;
    return {pos[0], pos[1], pos[2]};
}

BaseImu Simulation::read_imu() const
{
    const auto* q = data_->xquat + 4 * base_id_;
    mjtNum twist[6]{};
    mj_objectVelocity(model_.get(), data_.get(), mjOBJ_XBODY, base_id_, twist, 1);
    return {{q[1], q[2], q[3], q[0]}, {twist[0], twist[1], twist[2]}};
}

void Simulation::step(const Velocity& velocity)
{
    mj_step1(model_.get(), data_.get());
    JointStates states{};
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
        const auto& joint = joints_[i];
        auto& state = states[i];
        state.position_rad = data_->qpos[joint.position];
        state.velocity_rad_s = data_->qvel[joint.velocity];
        state.effort_nm = data_->actuator_force[joint.motor];
        state.valid = true;
    }
    const auto imu = read_imu();
    const auto command = mode_ == Mode::Policy ? velocity : Velocity{};
    const auto previous = runner_.trace().id;
    const auto sample = transform_imu(imu, states.at(config_.getJointsIndex("waist_yaw_joint")),
                                      "base_link", policy_.imu_frame());
    const auto& target = mode_ == Mode::Policy ?
        runner_.update(tick_, RobotHardwareStatus::from_joints(states), command, sample) : hold_;
    const auto torques = compute_joint_torques(config_, target, states);
    if (recorder_)
    {
        const auto& trace = runner_.trace();
        if (trace.id != previous) recorder_->inference(tick_, trace);
        const auto p = base_position();
        const auto& q = imu.orientation_xyzw;
        const bool policy = mode_ == Mode::Policy;
        const CommandTag tag{policy ? Stage::Policy : Stage::Stand, policy ? trace.id : 0,
                             {p[0], p[1], p[2], q[0], q[1], q[2], q[3]}};
        recorder_->control(tick_, tag, states, &target, torques, torques, states);
    }
    if (log_.is_open() && tick_ >= next_log_)
    {
        log_sample(command, imu, states, target, torques);
    }
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
        data_->ctrl[joints_[i].motor] = torques[i];
    }
    mj_step2(model_.get(), data_.get());
    for (const auto warning : {mjWARN_BADQPOS, mjWARN_BADQVEL, mjWARN_BADQACC, mjWARN_BADCTRL})
    {
        if (data_->warning[warning].number != 0)
        {
            throw std::runtime_error("MuJoCo reported invalid physics state");
        }
    }
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
        const auto& joint = joints_[i];
        const auto limit = limits_[i].velocity_rad_s;
        auto& velocity = data_->qvel[joint.velocity];
        const double limited = std::clamp(velocity, -limit, limit);
        // MuJoCo integrates hinge position with the resulting velocity in this split step.
        data_->qpos[joint.position] += (limited - velocity) * timestep();
        velocity = limited;
    }
    tick_ += timestep_;
}

void Simulation::log_sample(const Velocity& velocity, const BaseImu& imu, const JointStates& states,
                            const MotorCommands& targets, const JointValues& torques)
{
    next_log_ = tick_ + std::chrono::milliseconds(20);
    const auto input = make_locomotion_input(velocity, imu);
    const auto base = base_position();
    log_ << time() << ',' << (mode_ == Mode::Policy ? "policy" : "hold");
    for (const double value : velocity) log_ << ',' << value;
    for (const double value : base) log_ << ',' << value;
    for (const double value : input.base_roll_pitch) log_ << ',' << value;
    for (const double value : imu.angular_velocity) log_ << ',' << value;
    for (std::size_t i = 0; i < joints_.size(); ++i)
    {
        log_ << ',' << states[i].position_rad << ',' << states[i].velocity_rad_s << ',' << targets[i].pos
             << ',' << torques[i];
    }
    log_ << '\n';
}
} // namespace minione::mujoco_sim
