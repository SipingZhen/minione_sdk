#pragma once

#include "joystick.hpp"
#include "minione_sdk/recorder.hpp"
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include "minione_sdk/onnx_policy.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <optional>

namespace minione
{
class RosPolicy
{
public:
    RosPolicy(rclcpp::Node& node, const Config& config, const std::string& model_path,
              const std::string& policy_path);
    void attach(Robot& robot, std::shared_ptr<RunRecorder> recorder);

private:
    using Clock = std::chrono::steady_clock;
    using Imu = sensor_msgs::msg::Imu;
    using Twist = geometry_msgs::msg::Twist;
    using Trigger = std_srvs::srv::Trigger;
    using Enable = std_srvs::srv::SetBool;

    void receive_imu(const Imu& msg);
    std::string check(const RobotHardwareStatus& status, Clock::time_point now) const;
    bool request(Request event, std::string& reason);
    void report(const std::string& message);
    void update();
    void disable();
    void fault(const std::string& reason);
    void diagnostics(const InferenceTrace& trace, const MotorCommands& targets);
    using Array = std_msgs::msg::Float64MultiArray;
    rclcpp::Publisher<Array>::SharedPtr observation_pub_, action_pub_, raw_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_pub_;
    std::size_t waist_index_;
    std::chrono::milliseconds imu_skew_{};
    int64_t imu_stamp_ = 0;
    bool imu_fresh(Clock::time_point time) const;

    rclcpp::Node& node_;
    Robot* robot_ = nullptr;
    OnnxLocomotionModel model_;
    Stages stages_;
    std::shared_ptr<RunRecorder> recorder_;
    const std::chrono::milliseconds policy_period_;
    LocomotionRunner runner_;

    rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<Twist>::SharedPtr command_sub_;
    rclcpp::Service<Enable>::SharedPtr enable_service_;
    rclcpp::TimerBase::SharedPtr timer_, posture_timer_;
    std::string imu_frame_;
    std::chrono::milliseconds imu_timeout_{};
    rclcpp::Service<Trigger>::SharedPtr init_service_, stand_service_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    std::string message_;

    BaseImu imu_{};
    std::optional<Clock::time_point> last_imu_;
    std::array<double, 3> command_{};
    std::optional<Clock::time_point> last_command_;
    std::optional<Joystick> joystick_;
    bool joystick_connected_ = false;
};
} // namespace minione
