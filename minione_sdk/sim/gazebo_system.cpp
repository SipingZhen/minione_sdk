#include "joystick.hpp"
#include "minione_sdk/recorder.hpp"
#include <sdf/JointAxis.hh>
#include "minione_sdk/policy.hpp"
#include "minione_sdk/simulation_limits.hpp"
#ifdef MINIONE_GAZEBO_ONNX
#include "minione_sdk/onnx_policy.hpp"
#endif

#include <gz/common/Console.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/convert/Pose.hh>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/transport/Node.hh>

#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

namespace minione
{
namespace
{
using SimTime = std::chrono::nanoseconds;

template<class T>
T read_option(const sdf::Element& sdf, const std::string& name, const T& fallback)
{
    return sdf.Get<T>(name, fallback).first;
}

void stamp(gz::msgs::Header* header, SimTime time)
{
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time);
    header->mutable_stamp()->set_sec(seconds.count());
    header->mutable_stamp()->set_nsec((time - seconds).count());
}

void fill_vector(gz::msgs::Vector3d* msg, const gz::math::Vector3d& vector)
{
    msg->set_x(vector.X());
    msg->set_y(vector.Y());
    msg->set_z(vector.Z());
}
} // namespace

class GazeboSystem : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate,
                     public gz::sim::ISystemReset
{
public:
    void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                   gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
    {
        const auto path = read_option(*sdf, "startup_status", std::string{});
        try
        {
            configure(gz::sim::Model(entity), *sdf, ecm);
            if (!path.empty())
            {
                std::ofstream(path) << "ready\n";
            }
        }
        catch (const std::exception& error)
        {
            gzerr << "Minione configuration failed: " << error.what() << '\n';
            if (!path.empty())
            {
                std::ofstream(path) << "error: " << error.what() << '\n';
            }
        }
    }

    void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
    {
        if (!configured_)
        {
            return;
        }

        const auto now = std::chrono::duration_cast<SimTime>(info.simTime);
        if (last_sample_ && now < *last_sample_)
        {
            reset_control();
        }
        // Suspension is independent of the controller. Release only removes the
        // base constraint, preserving joint targets and the ONNX history.
        if (const auto lift = take_lift_request(); lift && *lift != lifted_ && !fixed_base_)
        {
            if (*lift)
            {
                if (mode_ == "disabled" || faulted_)
                {
                    reset_control();
                    waiting_lift_ = false;
                    mode_ = "disabled";
                    set_initial_pose(ecm);
                }
                lifted_ = true;
                gzmsg << "Minione lift held. Release to drop. " << mode_ << std::endl;
            }
            else
            {
                lifted_ = false;
                if (mode_ == "disabled") waiting_lift_ = start_grounded_;
                gzmsg << "Minione lift released, mode=" << mode_ << std::endl;
            }
        }
        if (!lifted_ && support_velocity_)
        {
            ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(base_.Entity());
            ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(base_.Entity());
            support_velocity_ = false;
        }
        if (lifted_)
        {
            support_pose(ecm, lift_pose_);
        }
        if (info.paused)
        {
            // A viewer may join before the first physics step or during a pause.
            // Replay the pose without advancing the controller or logging samples.
            const auto wall = std::chrono::steady_clock::now();
            if (wall >= next_paused_publish_)
            {
                publish_joint_state(now);
                next_paused_publish_ = wall + std::chrono::milliseconds(250);
            }
            return;
        }
        // Take this step's feedback before evaluating any transition, just like the ROS node.
        const bool sampled = read_feedback(now, ecm);
        if (!sampled) last_sample_.reset();
        const auto remote_mode = poll_joystick(now);
        update_mode(remote_mode, now);
        const bool new_command = !next_control_ || now >= *next_control_;
        if (sampled)
        {
            update_targets(now, new_command);
            if (recorder_)
            {
                const auto& pos = pose_.Pos();
                const auto& rot = pose_.Rot();
                const Stage stage = mode_ == "policy" ? Stage::Policy :
                    mode_ == "transition" ? stages_->stage() : lifted_ || mode_ == "disabled" ? Stage::Init : Stage::Stand;
                const CommandTag tag{stage, active_id_, {pos.X(), pos.Y(), pos.Z(), rot.X(), rot.Y(), rot.Z(), rot.W()}};
                recorder_->control(now, tag, states_, active_ ? &*active_ : nullptr, torques_, torques_, states_);
            }
            if (!next_publish_ || now >= *next_publish_)
            {
                publish_feedback(now);
                next_publish_ = now + config_.period;
            }
        }
        else
        {
            clear_targets();
            next_control_.reset();
            last_sample_.reset();
        }

        for (std::size_t i = 0; i < joints_.size(); ++i)
        {
            joints_[i].SetForce(ecm, {torques_[i]});
        }
    }

    void Reset(const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) override
    {
        reset_control();
        if (configured_)
        {
            apply_joint_limits(ecm);
            set_initial_pose(ecm);
        }
    }

private:
    struct DelayedCommand
    {
        SimTime delivery_time;
        MotorCommands target;
        uint64_t inference_id;
    };

    void configure(const gz::sim::Model& model, const sdf::Element& sdf,
                   gz::sim::EntityComponentManager& ecm)
    {
        config_ = load_config(sdf.Get<std::string>("robot_config"));
        limits_ = load_simulation_limits(config_);
        initial_mode_ = read_option(sdf, "mode", std::string("hold"));
        mode_ = initial_mode_;
        if (mode_ != "hold" && mode_ != "sine" && mode_ != "policy")
        {
            throw std::runtime_error("mode must be hold, sine or policy");
        }
        model_ = model;
        fixed_base_ = model.JointByName(ecm, "sim_base_fixture") != gz::sim::kNullEntity;
        start_grounded_ = !fixed_base_ && read_option(sdf, "start_grounded", false);
        waiting_lift_ = start_grounded_;
        initial_pose_ = gz::sim::worldPose(model.Entity(), ecm);
        lift_pose_ = initial_pose_;
        if (start_grounded_)
        {
            initial_mode_ = mode_ = "disabled";
            lift_pose_ = gz::math::Pose3d(0, 0, sdf.Get<double>("spawn_height"), 0, 0, 0);
        }
        lift_pose_.Pos().Z() += 0.15;
        const auto joystick_device = read_option(sdf, "joystick_device", std::string{});
        if (!joystick_device.empty())
        {
            joystick_.emplace(joystick_device);
            gzmsg << "Minione joystick: " << joystick_device << " (Start 7, LB+Back 4+6, LB+X 4+2, stop 8)\n";
        }
        const double delay_ms = read_option(sdf, "delay_ms", 9.0);
        const double policy_period_ms = read_option(sdf, "policy_period_ms", 20.0);
        if (!std::isfinite(delay_ms) || delay_ms < 0 || delay_ms > 1000 ||
            !std::isfinite(policy_period_ms) || policy_period_ms < 1 || policy_period_ms > 1000)
        {
            throw std::runtime_error("invalid simulation delay or policy period");
        }
        delay_ = std::chrono::duration_cast<SimTime>(std::chrono::duration<double, std::milli>(delay_ms));
        policy_period_ =
            std::chrono::duration_cast<SimTime>(std::chrono::duration<double, std::milli>(policy_period_ms));
        const bool match_effort = read_option(sdf, "match_effort_limits", false);

        imu_link_ = read_option(sdf, "imu_link", std::string("base_link"));
        if (imu_link_ != "base_link")
            throw std::invalid_argument("Gazebo base pose requires base_link. Select policy frame in ONNX.");
        base_ = gz::sim::Link(model.LinkByName(ecm, imu_link_));
        if (!base_.Valid(ecm))
        {
            throw std::runtime_error("IMU link not found: " + imu_link_);
        }
        const auto world = gz::sim::World(gz::sim::worldEntity(model.Entity(), ecm));
        gravity_ = world.Gravity(ecm).value_or(gz::math::Vector3d{0, 0, -9.81});
        base_.EnableVelocityChecks(ecm);
        base_.EnableAccelerationChecks(ecm);

        const auto policy_path = read_option(sdf, "policy_config", std::string{});
        const auto stance_path = sdf.Get<std::string>("stance_config");
        auto policy_config = load_policy_config(policy_path.empty() ? stance_path : policy_path);
        const auto model_path = read_option(sdf, "model_path", std::string{});
        if (mode_ == "policy" || !model_path.empty())
        {
#ifdef MINIONE_GAZEBO_ONNX
            if (policy_path.empty() || model_path.empty())
            {
                throw std::runtime_error("policy mode requires Minione policy YAML and ONNX files");
            }
            inference_ = std::make_unique<OnnxLocomotionModel>(model_path, policy_config);
            policy_config = inference_->config();
            policy_frame_ = inference_->imu_frame();
            runner_.emplace(config_, policy_config, [this](const LocomotionObservation& observation) {
                return inference_->infer(observation);
            }, policy_period_);
#else
            throw std::runtime_error("policy mode requires MINIONE_BUILD_ONNX=ON");
#endif
        }

        // Zero action gives the nominal pose in the model's own coordinate convention.
        hold_ = Policy(config_, policy_config).compute_command({});
        const auto custom = read_option(sdf, "stand_config", std::string{});
        stages_.emplace(custom.empty() ? hold_ : Policy(config_, load_policy_config(custom)).compute_command({}),
                        limits_);
        // Standalone hold and sine tests use dedicated Gazebo gains.
        const auto stand = Policy(config_, load_policy_config(stance_path)).compute_command({});
        for (std::size_t i = 0; i < hold_.size(); ++i)
        {
            hold_[i].kp = stand[i].kp;
            hold_[i].kd = stand[i].kd;
        }
        for (std::size_t i = 0; i < joints_.size(); ++i)
        {
            auto& joint_config = config_.joints[i];
            joints_[i] = gz::sim::Joint(model.JointByName(ecm, joint_config.name));
            if (!joints_[i].Valid(ecm))
            {
                throw std::runtime_error("Gazebo joint not found: " + joint_config.name);
            }
            joints_[i].EnablePositionCheck(ecm);
            joints_[i].EnableVelocityCheck(ecm);
            joints_[i].EnableTransmittedWrenchCheck(ecm);
            const auto axis = joints_[i].Axis(ecm);
            if (!axis || axis->empty()) throw std::runtime_error("missing joint axis: " + joint_config.name);
            axes_[i] = axis->front().Xyz();
            const auto& limits = limits_[i];
            joint_config.max_effort_nm = match_effort ? std::min(joint_config.max_effort_nm, limits.effort_nm)
                                                      : limits.effort_nm;
            if (hold_[i].pos < limits.lower_rad || hold_[i].pos > limits.upper_rad)
            {
                throw std::runtime_error("default pose outside URDF limits: " + joint_config.name);
            }
        }

        if (mode_ == "sine")
        {
            sine_joint_ = config_.getJointsIndex(read_option(sdf, "sine_joint", std::string("waist_yaw_joint")));
            if (sine_joint_ < 0)
            {
                throw std::runtime_error("unknown sine test joint");
            }
            const auto& limits = limits_[sine_joint_];
            if (hold_[sine_joint_].pos - 0.12 < limits.lower_rad || hold_[sine_joint_].pos + 0.12 > limits.upper_rad)
            {
                throw std::runtime_error("sine target outside the selected joint range");
            }
        }
        recorder_ = RunRecorder::open("gazebo", config_, model_path, policy_path);
        const auto log = read_option(sdf, "log_path", std::string{});
        if (!log.empty())
        {
            log_.open(log);
            if (!log_)
            {
                throw std::runtime_error("cannot open simulation log: " + log);
            }
            log_ << "sim_time_s,base_height_m,roll_rad,pitch_rad,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z";
            for (const auto& joint : config_.joints)
            {
                log_ << ',' << joint.name << "/q_rad," << joint.name << "/dq_rad_s," << joint.name << "/ddq_rad_s2,"
                     << joint.name << "/target_rad," << joint.name << "/torque_nm";
            }
            log_ << '\n';
        }

        const auto prefix = read_option(sdf, "topic_prefix", std::string("/minione"));
        joint_pub_ = transport_.Advertise<gz::msgs::Model>(prefix + "/joint_states");
        imu_pub_ = transport_.Advertise<gz::msgs::IMU>(prefix + "/imu");
        target_pub_ = transport_.Advertise<gz::msgs::Model>(prefix + "/joint_targets");
        if (!joint_pub_ || !imu_pub_ || !target_pub_ ||
            !transport_.Subscribe(prefix + "/cmd_vel", &GazeboSystem::receive_velocity, this) ||
            !transport_.Subscribe(prefix + "/control_mode", &GazeboSystem::receive_mode, this) ||
            !transport_.Subscribe(prefix + "/lift", &GazeboSystem::receive_lift, this))
        {
            throw std::runtime_error("could not create the simulation transport topics");
        }
        model_name_ = model.Name(ecm);
        apply_joint_limits(ecm);
        set_initial_pose(ecm);
        if (waiting_lift_)
            gzmsg << "Minione lying on ground, output disabled. Hold Ctrl+Shift+R to lift." << std::endl;
        configured_ = true;
        gzmsg << "Minione Gazebo: 21 joints ready, mode=" << mode_ << ", delay=" << delay_ms << " ms\n";
    }

    void apply_joint_limits(gz::sim::EntityComponentManager& ecm)
    {
        for (std::size_t i = 0; i < joints_.size(); ++i)
        {
            const auto& limit = limits_[i];
            const auto effort = config_.joints[i].max_effort_nm;
            joints_[i].SetPositionLimits(ecm, {{limit.lower_rad, limit.upper_rad}});
            joints_[i].SetVelocityLimits(ecm, {{-limit.velocity_rad_s, limit.velocity_rad_s}});
            joints_[i].SetEffortLimits(ecm, {{-effort, effort}});
        }
    }

    void set_initial_pose(gz::sim::EntityComponentManager& ecm)
    {
        for (std::size_t i = 0; i < joints_.size(); ++i)
        {
            joints_[i].ResetPosition(ecm, {waiting_lift_ ? 0.0 : hold_[i].pos});
            joints_[i].ResetVelocity(ecm, {0.0});
        }
    }

    void support_pose(gz::sim::EntityComponentManager& ecm, const gz::math::Pose3d& pose)
    {
        model_.SetWorldPoseCmd(ecm, pose);
        base_.SetLinearVelocity(ecm, gz::math::Vector3d::Zero);
        base_.SetAngularVelocity(ecm, gz::math::Vector3d::Zero);
        support_velocity_ = true;
    }

    void receive_lift(const gz::msgs::Boolean& msg)
    {
        const std::lock_guard<std::mutex> guard(command_mutex_);
        lift_requested_ = msg.data();
    }

    std::optional<bool> take_lift_request()
    {
        const std::lock_guard<std::mutex> guard(command_mutex_);
        return std::exchange(lift_requested_, std::nullopt);
    }

    void receive_mode(const gz::msgs::StringMsg& msg)
    {
        const std::lock_guard<std::mutex> guard(command_mutex_);
        requested_mode_ = msg.data();
    }

    const char* poll_joystick(SimTime now)
    {
        if (!joystick_ || (next_joystick_poll_ && now < *next_joystick_poll_))
        {
            return nullptr;
        }
        next_joystick_poll_ = now + std::chrono::milliseconds(10);
        const bool was_connected = remote_.connected;
        remote_ = joystick_->poll();
        if (remote_.connected != was_connected)
        {
            gzmsg << "Minione joystick " << (remote_.connected ? "connected" : "disconnected") << std::endl;
        }
        if (was_connected && !remote_.connected) return "disabled";
        switch (remote_.request(stages_->active() || mode_ == "policy"))
        {
            case Request::Toggle: return "init";
            case Request::Switch: return "switch";
            case Request::Stand: return "stand";
            case Request::Policy: return "walk";
            case Request::Back: return "back";
            case Request::Stop: return "disabled";
            default: return nullptr;
        }
    }

    void update_mode(const char* remote_mode, SimTime now)
    {
        std::optional<std::string> request;
        {
            const std::lock_guard<std::mutex> guard(command_mutex_);
            request.swap(requested_mode_);
        }
        if (remote_mode) request = remote_mode;
        if (!request) return;
        if (waiting_lift_)
        {
            gzwarn << "Minione ignored " << *request << ". Hold Ctrl+Shift+R in Gazebo to lift first." << std::endl;
            return;
        }
        if (*request == "init" || *request == "switch" || *request == "stand" ||
            *request == "walk" || *request == "back")
        {
            if (!last_sample_ || faulted_ || (*request == "init" && stages_->active()))
            {
                gzwarn << "Minione ignored " << *request << ": "
                       << (faulted_ ? "reset required" : !last_sample_ ? "missing feedback" :
                           stages_->description()) << std::endl;
                return;
            }
            const auto event = *request == "init" ? Request::Toggle : *request == "stand" ? Request::Stand :
                               *request == "switch" ? Request::Switch :
                               *request == "back" ? Request::Back : Request::Policy;
            try
            {
                if ((event == Request::Policy && !runner_) || !stages_->request(event, now, states_))
                {
                    gzwarn << "Minione ignored " << *request << ", " << stages_->description()
                           << (event == Request::Switch ? ". Switch interval: 0.8 s between postures, 0.2 s from POLICY."
                                                        : ". Wait for ready, then press the combination again.")
                           << std::endl;
                    return;
                }
            }
            catch (const std::exception& e)
            {
                gzwarn << "Minione transition rejected: " << e.what() << '\n';
                return;
            }
            if (joystick_) joystick_->require_center();
            remote_.velocity = {};
            mode_ = stages_->stage() == Stage::Policy ? "policy" : "transition";
            gzmsg << "Minione " << stages_->description() << std::endl;
        }
        else
        {
            // Preserve the existing Gazebo-only transport and batch test modes.
            if (*request != "disabled" && *request != "hold" && (*request != "policy" || !runner_))
            {
                gzwarn << "Minione ignored unsupported simulation mode: " << *request << '\n';
                return;
            }
            if (*request == mode_) return;
            stages_->stop();
            mode_ = *request;
            if (mode_ == "disabled")
            {
                if (start_grounded_ && !lifted_) waiting_lift_ = true;
                gzmsg << "Minione all 21 joint commands off. "
                      << (waiting_lift_ ? "Hold Ctrl+Shift+R to lift again." : "Press 7 for INIT.")
                      << std::endl;
            }
        }
        // Keep the last delivered PD target during the 9 ms transport delay on a
        // commanded transition. Stops and resets must still clear it immediately.
        const bool handover = stages_->active() && active_ && !faulted_;
        clear_targets(handover);
        next_control_.reset();
        gzmsg << "Minione simulation mode: " << mode_ << std::endl;
    }

    void receive_velocity(const gz::msgs::Twist& msg)
    {
        const std::lock_guard<std::mutex> guard(command_mutex_);
        velocity_command_ = {msg.linear().x(), msg.linear().y(), msg.angular().z()};
        ++command_revision_;
    }

    std::array<double, 3> velocity_command(SimTime now)
    {
        if (joystick_ && joystick_->owns_velocity())
        {
            return remote_.velocity;
        }
        const std::lock_guard<std::mutex> guard(command_mutex_);
        if (command_revision_ != used_revision_)
        {
            used_revision_ = command_revision_;
            last_command_ = now;
        }
        return last_command_ && now - *last_command_ <= config_.command_timeout
            ? velocity_command_ : std::array<double, 3>{};
    }

    bool read_feedback(SimTime now, gz::sim::EntityComponentManager& ecm)
    {
        const auto pose = base_.WorldPose(ecm);
        const auto gyro = base_.WorldAngularVelocity(ecm);
        if (!pose || !gyro)
        {
            return false;
        }

        JointStates latest{};
        const double dt = last_sample_ ? std::chrono::duration<double>(now - *last_sample_).count() : 0.0;
        for (std::size_t i = 0; i < joints_.size(); ++i)
        {
            const auto position = joints_[i].Position(ecm);
            const auto velocity = joints_[i].Velocity(ecm);
            if (!position || position->size() != 1 || !velocity || velocity->size() != 1 ||
                !std::isfinite(position->front()) || !std::isfinite(velocity->front()))
            {
                return false;
            }
            auto& state = latest[i];
            state.position_rad = position->front();
            // DART solves velocity limits together with contacts. Overwriting a single
            // joint velocity here breaks the coupled motion during an unpowered fall.
            state.velocity_rad_s = velocity->front();
            // Project the joint-frame reaction onto the hinge axis.
            const auto wrench = joints_[i].TransmittedWrench(ecm);
            if (wrench && !wrench->empty())
            {
                const auto& t = wrench->front().torque();
                state.effort_nm = axes_[i].Dot(gz::math::Vector3d(t.x(), t.y(), t.z()));
            }
            state.valid = true;
            if (dt > 0)
            {
                state.acceleration_rad_s2 = (state.velocity_rad_s - states_[i].velocity_rad_s) / dt;
                state.acceleration_valid = std::isfinite(state.acceleration_rad_s2);
            }
        }

        states_ = latest;
        last_sample_ = now;
        const auto& rotation = pose->Rot();
        pose_ = *pose;
        gyro_ = rotation.RotateVectorReverse(*gyro);
        const auto acceleration = base_.WorldLinearAcceleration(ecm).value_or(gz::math::Vector3d::Zero);
        accelerometer_ = rotation.RotateVectorReverse(acceleration - gravity_);
        return true;
    }

    bool command_due(SimTime now) const
    {
        return !delayed_.empty() && delayed_.front().delivery_time <= now;
    }

    void update_targets(SimTime now, bool new_command)
    {
        if (new_command)
        {
            next_control_ = now + (mode_ == "policy" ? policy_period_ :
                                   stages_->posture_control() ? config_.pd_period : config_.period);
        }
        if (faulted_ || mode_ == "disabled")
        {
            return;
        }
        try
        {
            if (new_command)
            {
                MotorCommands target = hold_;
                uint64_t id = 0;
                if (mode_ == "transition")
                {
                    const std::string before = stages_->description();
                    target = stages_->interpolate(now, states_);
                    if (before != stages_->description()) gzmsg << stages_->description() << std::endl;
                }
                if (mode_ == "policy")
                {
                    const auto status = RobotHardwareStatus::from_joints(states_);
                    const auto& rot = pose_.Rot();
                    const BaseImu imu{{rot.X(), rot.Y(), rot.Z(), rot.W()}, {gyro_.X(), gyro_.Y(), gyro_.Z()}};
                    const auto sample = transform_imu(imu, states_.at(config_.getJointsIndex("waist_yaw_joint")),
                                                      "base_link", policy_frame_);
                    target = runner_->step(status, velocity_command(now), sample);
                    if (!policy_started_)
                    {
                        gzmsg << "Minione POLICY running. ONNX inference started." << std::endl;
                        policy_started_ = true;
                    }
                    id = runner_->trace().id;
                    const auto outside = stages_->outside_target(target);
                    if (outside && (!last_warning_ || now < *last_warning_ ||
                                    now - *last_warning_ >= std::chrono::seconds(1)))
                    {
                        last_warning_ = now;
                        gzwarn << "Policy target outside joint range " << config_.joints[*outside].name
                               << " q=" << target[*outside].pos << " inference=" << id << std::endl;
                    }
                    if (recorder_) recorder_->inference(now, runner_->trace());
                }
                if (mode_ == "sine")
                {
                    const double phase = std::chrono::duration<double>(now).count() * 1.2566370614359172;
                    target[sine_joint_].pos += 0.12 * std::sin(phase);
                    target[sine_joint_].vel += 0.12 * 1.2566370614359172 * std::cos(phase);
                }
                delayed_.push_back({now + delay_, target, id});
            }

            while (command_due(now))
            {
                active_ = delayed_.front().target;
                active_id_ = delayed_.front().inference_id;
                delayed_.pop_front();
            }
            if (active_)
            {
                torques_ = compute_joint_torques(config_, *active_, states_);
            }
        }
        catch (const std::exception& error)
        {
            clear_targets();
            faulted_ = true;
            gzwarn << "Minione control disabled until world reset: " << error.what() << '\n';
        }
    }

    void publish_joint_state(SimTime now)
    {
        gz::msgs::Model state;
        state.set_name(model_name_);
        stamp(state.mutable_header(), now);
        const auto& initial_pose = lifted_ ? lift_pose_ : initial_pose_;
        gz::msgs::Set(state.mutable_pose(), last_sample_ ? pose_ : initial_pose);
        for (std::size_t i = 0; i < joints_.size(); ++i)
        {
            auto* joint = state.add_joint();
            joint->set_name(config_.joints[i].name);
            auto* axis = joint->mutable_axis1();
            axis->set_position(last_sample_ ? states_[i].position_rad : waiting_lift_ ? 0.0 : hold_[i].pos);
            if (last_sample_)
            {
                axis->set_velocity(states_[i].velocity_rad_s);
                axis->set_force(states_[i].effort_nm);
            }
        }
        joint_pub_.Publish(state);
    }

    void publish_feedback(SimTime now)
    {
        publish_joint_state(now);
        gz::msgs::Model target;
        target.set_name(model_name_);
        stamp(target.mutable_header(), now);
        for (std::size_t i = 0; i < joints_.size(); ++i)
        {
            auto* goal = target.add_joint();
            goal->set_name(config_.joints[i].name);
            if (active_)
            {
                goal->mutable_axis1()->set_position((*active_)[i].pos);
                goal->mutable_axis1()->set_velocity((*active_)[i].vel);
            }
            goal->mutable_axis1()->set_force(torques_[i]);
        }
        target_pub_.Publish(target);

        gz::msgs::IMU imu;
        stamp(imu.mutable_header(), now);
        imu.set_entity_name(imu_link_);
        const auto& rot = pose_.Rot();
        gz::msgs::Set(imu.mutable_orientation(), rot);
        fill_vector(imu.mutable_angular_velocity(), gyro_);
        fill_vector(imu.mutable_linear_acceleration(), accelerometer_);
        imu_pub_.Publish(imu);

        if (log_.is_open())
        {
            log_ << std::chrono::duration<double>(now).count() << ',' << pose_.Pos().Z() << ','
                 << rot.Roll() << ',' << rot.Pitch() << ',' << gyro_.X() << ',' << gyro_.Y() << ',' << gyro_.Z()
                 << ',' << accelerometer_.X() << ',' << accelerometer_.Y() << ',' << accelerometer_.Z();
            for (std::size_t i = 0; i < joints_.size(); ++i)
            {
                const double target_pos = active_ ? (*active_)[i].pos : 0.0;
                log_ << ',' << states_[i].position_rad << ',' << states_[i].velocity_rad_s << ',';
                if (states_[i].acceleration_valid)
                {
                    log_ << states_[i].acceleration_rad_s2;
                }
                log_ << ',' << target_pos << ',' << torques_[i];
            }
            log_ << '\n';
        }
    }

    void clear_targets(bool keep_delivered = false)
    {
        delayed_.clear();
        policy_started_ = false;
        if (!keep_delivered)
        {
            active_.reset();
            torques_.fill(0.0);
        }
        active_id_ = 0;
        if (runner_)
        {
            runner_->reset();
        }
    }

    void reset_control()
    {
        clear_targets();
        next_control_.reset();
        next_publish_.reset();
        last_sample_.reset();
        faulted_ = false;
        lifted_ = false;
        waiting_lift_ = start_grounded_;
        mode_ = initial_mode_;
        if (stages_) stages_->stop();
        next_joystick_poll_.reset();
        if (joystick_)
        {
            joystick_->require_center();
        }
        const std::lock_guard<std::mutex> guard(command_mutex_);
        used_revision_ = command_revision_;
        requested_mode_.reset();
        last_command_.reset();
    }

    Config config_;
    gz::sim::Model model_;
    std::array<gz::sim::Joint, kNumJoints> joints_;
    SimulationJointLimits limits_{};
    gz::sim::Link base_;
    JointStates states_{};
    JointValues torques_{};
    MotorCommands hold_{};
    std::deque<DelayedCommand> delayed_;
    std::optional<MotorCommands> active_;
    std::optional<SimTime> last_sample_, last_warning_;
    std::optional<SimTime> next_control_;
    std::optional<SimTime> next_publish_;
    std::chrono::steady_clock::time_point next_paused_publish_{};
    std::optional<Joystick> joystick_;
    std::optional<SimTime> next_joystick_poll_;
    JoystickSample remote_;
    std::optional<Stages> stages_;
    std::shared_ptr<RunRecorder> recorder_;
    uint64_t active_id_ = 0;
    std::array<gz::math::Vector3d, kNumJoints> axes_{};
    SimTime delay_{};
    SimTime policy_period_{};
    std::string initial_mode_;
    std::string mode_;
    std::string model_name_;
    std::string imu_link_;
    std::string policy_frame_ = "base_link";
    int sine_joint_ = -1;
    bool fixed_base_ = false;
    bool start_grounded_ = false;
    bool waiting_lift_ = false;
    bool lifted_ = false;
    bool support_velocity_ = false;
    bool configured_ = false;
    bool faulted_ = false;
    bool policy_started_ = false;

#ifdef MINIONE_GAZEBO_ONNX
    std::unique_ptr<OnnxLocomotionModel> inference_;
#endif
    std::optional<LocomotionRunner> runner_;
    gz::math::Pose3d pose_;
    gz::math::Pose3d initial_pose_;
    gz::math::Pose3d lift_pose_;
    gz::math::Vector3d gyro_;
    gz::math::Vector3d accelerometer_;
    gz::math::Vector3d gravity_;
    std::ofstream log_;

    std::mutex command_mutex_;
    std::array<double, 3> velocity_command_{};
    std::optional<std::string> requested_mode_;
    std::optional<bool> lift_requested_;
    std::size_t command_revision_ = 0;
    std::size_t used_revision_ = 0;
    std::optional<SimTime> last_command_;

    gz::transport::Node transport_;
    gz::transport::Node::Publisher joint_pub_;
    gz::transport::Node::Publisher imu_pub_;
    gz::transport::Node::Publisher target_pub_;
};
} // namespace minione

GZ_ADD_PLUGIN(minione::GazeboSystem, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(minione::GazeboSystem, "minione::GazeboSystem")
