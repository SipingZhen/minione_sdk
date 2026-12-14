#include "ros_policy.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace minione
{
namespace
{
std::chrono::milliseconds positive_ms(rclcpp::Node& node, const char* name, int fallback)
{
    const auto value = node.declare_parameter<int>(name, fallback);
    if (value <= 0)
    {
        throw std::invalid_argument(std::string(name) + " must be positive");
    }
    return std::chrono::milliseconds(value);
}

MotorCommands stand_targets(const Config& config, const PolicyConfig& policy)
{
    const char* file = std::getenv("MINIONE_STAND_CONFIG");
    return Policy(config, file && *file ? load_policy_config(file) : policy).compute_command({});
}

ControlTime oldest_sample(const RobotHardwareStatus& status, std::chrono::steady_clock::time_point imu)
{
    return std::min(imu, *std::min_element(status.joint_stamps.begin(), status.joint_stamps.end())).time_since_epoch();
}

bool ready(const RobotHardwareStatus& status)
{
    const auto joints = status.joint_states();
    return std::all_of(joints.begin(), joints.end(),
                       [](const JointState& joint) { return joint.valid && joint.fault == 0; }) &&
           !status.can_data.empty() &&
           std::all_of(status.can_data.begin(), status.can_data.end(),
                       [](const BusState& bus) { return bus.fault == 0; });
}
} // namespace

RosPolicy::RosPolicy(rclcpp::Node& node, const Config& config, const std::string& model_path,
                     const std::string& policy_path)
    : node_(node), model_(model_path, load_policy_config(policy_path)),
      stages_(stand_targets(config, model_.config()),
              load_simulation_limits(config, ament_index_cpp::get_package_share_directory("minione_sdk") +
                                             "/config/simulation_limits.json"),
              positive_ms(node, "stand_duration_ms", 2000)),
      policy_period_(positive_ms(node_, "policy_period_ms", 20)),
      runner_(config, model_.config(), [this](const LocomotionObservation& obs) { return model_.infer(obs); },
              policy_period_)
{
    imu_frame_ = node_.declare_parameter<std::string>("imu_frame", "waist_yaw_link");
    imu_timeout_ = positive_ms(node_, "imu_timeout_ms", 150);
    imu_skew_ = positive_ms(node_, "imu_joint_skew_ms", 30);
    if (imu_frame_ != "base_link" && imu_frame_ != "waist_yaw_link")
        throw std::invalid_argument("imu_frame must be base_link or waist_yaw_link");
    waist_index_ = config.getJointsIndex("waist_yaw_joint");
    if (waist_index_ >= kNumJoints) throw std::invalid_argument("missing waist_yaw_joint");
    RCLCPP_INFO(node_.get_logger(), "IMU sensor=%s policy=%s, STAND/POLICY waist skew limit=%ld ms",
                imu_frame_.c_str(), model_.imu_frame().c_str(), static_cast<long>(imu_skew_.count()));
}

void RosPolicy::attach(Robot& robot, std::shared_ptr<RunRecorder> recorder)
{
    recorder_ = std::move(recorder);
    state_pub_ = node_.create_publisher<std_msgs::msg::String>("~/control_state", rclcpp::QoS(1).transient_local());
    fault_pub_ = node_.create_publisher<std_msgs::msg::String>("~/last_fault", rclcpp::QoS(1).transient_local());
    const auto qos = rclcpp::QoS(1).best_effort();
    observation_pub_ = node_.create_publisher<Array>("~/rl_observation", qos);
    raw_pub_ = node_.create_publisher<Array>("~/rl_action_raw", qos);
    action_pub_ = node_.create_publisher<Array>("~/rl_action", qos);
    robot_ = &robot;
    const auto imu_topic = node_.declare_parameter<std::string>("imu_topic", "/imu/data");
    const auto cmd_topic = node_.declare_parameter<std::string>("cmd_topic", "/cmd_vel");
    const auto joystick_device = node_.declare_parameter<std::string>("joystick_device", "");
    if (!joystick_device.empty())
    {
        joystick_.emplace(joystick_device);
        RCLCPP_INFO(node_.get_logger(), "Waiting for Bumi joystick on %s", joystick_device.c_str());
    }
    imu_sub_ = node_.create_subscription<Imu>(imu_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](const Imu& msg) { receive_imu(msg); });
    command_sub_ = node_.create_subscription<Twist>(cmd_topic, rclcpp::QoS(1).best_effort(),
        [this](const Twist& msg) {
            command_ = {msg.linear.x, msg.linear.y, msg.angular.z};
            last_command_ = Clock::now();
        });
    init_service_ = node_.create_service<Trigger>("~/confirm_zero",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
            if (stages_.active()) reply->message = "already active";
            else reply->success = request(Request::Toggle, reply->message);
        });
    stand_service_ = node_.create_service<Trigger>("~/stand",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
            reply->success = request(Request::Stand, reply->message);
        });
    enable_service_ = node_.create_service<Enable>("~/set_policy_enabled",
        [this](const Enable::Request::SharedPtr request, const Enable::Response::SharedPtr response) {
            response->success = this->request(request->data ? Request::Policy : Request::Stop, response->message);
        });
    // Both timers are in the default mutually exclusive callback group. Only one
    // drives the current stage. Never run ONNX at the faster posture rate.
    timer_ = node_.create_wall_timer(policy_period_, [this] {
        if (!stages_.posture_control()) update();
    });
    posture_timer_ = node_.create_wall_timer(robot.config().pd_period, [this] {
        if (stages_.posture_control()) update();
    });
    RCLCPP_INFO(node_.get_logger(), "Policy loaded and disabled. IMU: %s (%s), velocity: %s",
                imu_topic.c_str(), imu_frame_.c_str(), cmd_topic.c_str());
}

void RosPolicy::receive_imu(const Imu& msg)
{
    if (msg.header.frame_id != imu_frame_ || msg.orientation_covariance[0] < 0 ||
        msg.angular_velocity_covariance[0] < 0 || msg.header.stamp.sec < 0 ||
        msg.header.stamp.nanosec >= 1000000000U)
    {
        last_imu_.reset();
        return;
    }
    const rclcpp::Time stamp(msg.header.stamp, node_.get_clock()->get_clock_type());
    const auto age = node_.now() - stamp;
    // A serial batch can carry several samples with the same timestamp.
    // Duplicates never extend the lifetime of the last accepted measurement.
    if (stamp.nanoseconds() <= imu_stamp_ || age.nanoseconds() < 0 ||
        age.seconds() > std::chrono::duration<double>(imu_timeout_).count())
        return;
    BaseImu imu{{msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w},
                {msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z}};
    try
    {
        make_locomotion_input({}, imu);
        imu_ = imu;
        imu_stamp_ = stamp.nanoseconds();
        last_imu_ = Clock::now() - std::chrono::nanoseconds(age.nanoseconds());
    }
    catch (const std::invalid_argument&)
    {
        last_imu_.reset();
    }
}

bool RosPolicy::imu_fresh(Clock::time_point time) const
{
    return last_imu_ && time - *last_imu_ <= imu_timeout_;
}

std::string RosPolicy::check(const RobotHardwareStatus& status, Clock::time_point now) const
{
    std::string failures;
    const auto& config = robot_->config();
    if (config.ankle_mode == AnkleMode::Unconfigured) failures += " ankle_mode unconfigured.";
    if (std::any_of(config.joints.begin(), config.joints.end(),
                    [](const JointConfig& j) { return !(j.max_effort_nm > 0); }))
        failures += " Missing positive effort limits.";
    if (!ready(status)) failures += " CAN/joint feedback missing or faulty.";
    if (robot_->output_interrupted()) failures += " PD output interrupted.";
    // While idle a poll is issued after reading the preceding reply. Allow two idle periods
    // plus one scheduling margin until INIT reaches STAND. Never extend the IMU timeout.
    const auto skew_limit = stages_.stage() == Stage::Init ?
        std::max(imu_skew_, config.period * 2 + std::chrono::milliseconds(10)) : imu_skew_;
    if (!imu_fresh(now)) failures += " Missing fresh stamped IMU.";
    else if ((imu_frame_ == "waist_yaw_link" || model_.imu_frame() == "waist_yaw_link") &&
             std::chrono::abs(status.joint_stamps[waist_index_] - *last_imu_) > skew_limit)
        failures += " IMU/waist timestamp skew.";
    else
    {
        const auto input = make_locomotion_input({}, imu_);
        if (std::cos(input.base_roll_pitch[0]) * std::cos(input.base_roll_pitch[1]) <= 0.3)
            failures += " Excessive tilt.";
    }
    if (joystick_ && !joystick_connected_) failures += " Joystick disconnected.";
    return failures;
}

void RosPolicy::report(const std::string& message)
{
    if (message == message_) return;
    message_ = message;
    std_msgs::msg::String state;
    state.data = message;
    state_pub_->publish(state);
    RCLCPP_INFO(node_.get_logger(), "%s", message.c_str());
}

bool RosPolicy::request(Request event, std::string& reason)
{
    if (event == Request::Stop || (event == Request::Toggle && stages_.active()))
    {
        disable();
        const bool sent = !robot_->output_interrupted();
        reason = sent ? "Output disabled, STOP requested for all 21 joints" :
                        "STOP write failed, output locked. Check hardware immediately.";
        report(reason);
        return sent;
    }
    try
    {
        const auto status = robot_->read_hardware_status();
        const auto now = Clock::now();
        const auto failures = check(status, now);
        if (!failures.empty()) throw std::runtime_error(failures);
        const auto joints = status.joint_states();
        if (!stages_.request(event, now.time_since_epoch(), joints, oldest_sample(status, *last_imu_)))
        {
            reason = std::string("transition rejected, ") + stages_.description();
            return false;
        }
        runner_.reset();
        last_command_.reset();
        if (joystick_) joystick_->require_center();
        reason = stages_.description();
        report(reason);
        return true;
    }
    catch (const std::exception& e)
    {
        reason = std::string("INIT blocked. ") + e.what();
        fault(reason);
        return false;
    }
}

void RosPolicy::update()
{
    auto remote = joystick_ ? joystick_->poll() : JoystickSample{};
    const bool disconnected = joystick_connected_ && !remote.connected;
    joystick_connected_ = remote.connected;
    if (disconnected)
    {
        fault("Joystick disconnected");
        return;
    }
    const auto event = remote.request(stages_.active());
    if (event != Request::None)
    {
        std::string reason;
        if (!request(event, reason))
            RCLCPP_WARN(node_.get_logger(), "%s", reason.c_str());
        else
        {
            // A successful handover is serviced by the new stage's timer. Do not
            // reuse the triggering joystick sample or run inference on the PD timer.
            return;
        }
    }
    try
    {
        const auto status = robot_->read_hardware_status();
        const auto time = Clock::now();
        const auto failures = check(status, time);
        if (!stages_.active())
        {
            report(failures.empty() ? stages_.description() : "INIT blocked." + failures);
            return;
        }
        if (!failures.empty()) throw std::runtime_error(failures);
        CommandTag tag{stages_.stage()};
        const auto joints = status.joint_states();
        const auto& waist = joints[waist_index_];
        const auto base = transform_imu(imu_, waist, imu_frame_, "base_link");
        std::copy(base.orientation_xyzw.begin(), base.orientation_xyzw.end(), tag.base.begin() + 3);
        if (stages_.stage() != Stage::Policy)
        {
            const auto target = stages_.interpolate(time.time_since_epoch(), joints, oldest_sample(status, *last_imu_));
            robot_->set_joint(target, tag);
            report(stages_.description());
            return;
        }

        const bool fresh = last_command_ && time - *last_command_ <= robot_->config().command_timeout;
        const auto velocity = joystick_ ? remote.velocity : (fresh ? command_ : std::array<double, 3>{});
        const auto sample = transform_imu(imu_, waist, imu_frame_, model_.imu_frame());
        const auto& targets = runner_.step(status, velocity, sample);
        const auto& trace = runner_.trace();
        tag.inference_id = trace.id;
        if (recorder_) recorder_->inference(time.time_since_epoch(), trace);
        const auto now = Clock::now();
        if (now - time >= robot_->config().command_timeout || !imu_fresh(now) ||
            now.time_since_epoch() - oldest_sample(status, *last_imu_) > robot_->config().feedback_timeout)
            throw std::runtime_error("inference deadline or stale input snapshot");
        robot_->set_joint(targets, tag);
        diagnostics(trace, targets);
    }
    catch (const std::exception& error)
    {
        fault(std::string("INIT stopped. ") + error.what());
    }
}

void RosPolicy::diagnostics(const InferenceTrace& trace, const MotorCommands& targets)
{
    if (const auto i = stages_.outside_target(targets))
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
            "Policy target outside joint range %s q=%.4f rad inference=%lu",
            robot_->config().joints[*i].name.c_str(), targets[*i].pos, static_cast<unsigned long>(trace.id));
    auto publish = [&](const auto& publisher, const auto& values) {
        if (!publisher->get_subscription_count()) return;
        Array msg;
        auto& dim = msg.layout.dim.emplace_back();
        dim.label = "inference_id=" + std::to_string(trace.id);
        dim.size = dim.stride = values.size();
        msg.data.assign(values.begin(), values.end());
        publisher->publish(msg);
    };
    publish(observation_pub_, trace.observation);
    publish(raw_pub_, trace.raw);
    publish(action_pub_, trace.action);
}

void RosPolicy::fault(const std::string& reason)
{
    disable();
    std_msgs::msg::String msg;
    msg.data = reason;
    fault_pub_->publish(msg);
    report(reason);
}

void RosPolicy::disable()
{
    robot_->stop(); // Drop the PD command and issue STOP on all buses before any other work.
    stages_.stop();
    runner_.reset();
    last_command_.reset();
    if (joystick_) joystick_->require_center();
}
} // namespace minione
