#include "minione_sdk/recorder.hpp"
#include "minione_sdk/transmission.hpp"
#include "minione_sdk/robot.hpp"
#include "minione_sdk/ankle_transmission.hpp"
#ifdef MINIONE_ROS_POLICY
#include "ros_policy.hpp"
#endif

#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <control_msgs/msg/interface_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <algorithm>
#include <map>
#include <stdexcept>
#include <utility>

namespace
{
using JointMessage = sensor_msgs::msg::JointState;
using DynamicMessage = control_msgs::msg::DynamicJointState;
using SetBool = std_srvs::srv::SetBool;

class MinioneNode : public rclcpp::Node
{
public:
    MinioneNode() : Node("minione")
    {
        const auto config_path = declare_parameter<std::string>("config", "");
        const bool allow_effort = declare_parameter<bool>("allow_effort", false);
        const auto policy_model = declare_parameter<std::string>("policy_model", "");
        const auto policy_config = declare_parameter<std::string>("policy_config", "");
        check_only_ = declare_parameter<bool>("check_only", false);
        if (config_path.empty())
        {
            throw std::runtime_error("set the config parameter to the Minione joint YAML path");
        }
        if (policy_model.empty() != policy_config.empty())
        {
            throw std::invalid_argument("policy_model and policy_config must be provided together");
        }
        if (!policy_model.empty())
        {
            if (allow_effort)
            {
                throw std::invalid_argument("select either the walking policy or the external effort interface");
            }
#ifdef MINIONE_ROS_POLICY
            const auto config = minione::load_config(config_path);
            policy_ = std::make_unique<minione::RosPolicy>(*this, config, policy_model, policy_config);
#else
            throw std::logic_error("policy deployment requires MINIONE_BUILD_ONNX=ON");
#endif
        }
        if (check_only_)
        {
            const auto config = minione::load_config(config_path);
            minione::make_ankle_transmissions(config);
            for (const auto& [id, device] : config.can_ports)
            {
                RCLCPP_INFO(get_logger(), "CAN %u -> %s", static_cast<unsigned>(id), device.c_str());
            }
            RCLCPP_INFO(get_logger(), "Validated %zu joints and any supplied policy files without opening CAN",
                        config.joints.size());
            return;
        }
        robot_ = std::make_unique<minione::Robot>(config_path);
        const auto recorder = minione::RunRecorder::open("real", robot_->config(), policy_model, policy_config);
        robot_->set_recorder(recorder);
#ifdef MINIONE_ROS_POLICY
        if (policy_)
        {
            policy_->attach(*robot_, recorder);
        }
#endif
        motor_pub_ = create_publisher<JointMessage>("~/motor_states", 10);
        joint_pub_ = create_publisher<JointMessage>("joint_states", 10);
        dynamic_pub_ = create_publisher<DynamicMessage>("dynamic_joint_states", 10);
        timer_ = create_wall_timer(robot_->config().period, [this] { publish(); });

        if (allow_effort)
        {
            const auto& joints = robot_->config().joints;
            for (std::size_t i = 0; i < joints.size(); ++i)
            {
                indices_.emplace(joints[i].name, i);
            }
            effort_sub_ = create_subscription<JointMessage>("~/effort_command", rclcpp::QoS(1),
                [this](JointMessage::ConstSharedPtr message) { command(*message); });
            enable_service_ = create_service<SetBool>("~/set_effort_enabled",
                [this](const SetBool::Request::SharedPtr request, SetBool::Response::SharedPtr response) {
                    enable_effort(request->data, *response);
                });
        }
    }

    bool check_only() const { return check_only_; }

private:
    void publish()
    {
        if (effort_enabled_ && robot_->output_interrupted())
        {
            effort_enabled_ = false;
            RCLCPP_ERROR(get_logger(), "Effort interrupted. Disable and explicitly enable again.");
        }
        const auto snapshot = robot_->read_feedback();
        const auto& states = snapshot.joints;
        const auto& joints = robot_->config().joints;
        JointMessage positions;
        DynamicMessage dynamics;
        positions.header.stamp = now();
        dynamics.header = positions.header;
        JointMessage motors;
        motors.header = positions.header;
        for (const auto& motor : snapshot.motors)
        {
            if (!motor.state.valid) continue;
            motors.name.push_back("can_" + std::to_string(motor.can_port) + "_id_" + std::to_string(motor.motor_id));
            motors.position.push_back(motor.state.position_rad);
            motors.velocity.push_back(motor.state.velocity_rad_s);
            motors.effort.push_back(motor.state.effort_nm);
        }
        motor_pub_->publish(motors);
        for (std::size_t i = 0; i < states.size(); ++i)
        {
            const auto& state = states[i];
            if (!state.valid)
            {
                continue;
            }
            positions.name.push_back(joints[i].name);
            positions.position.push_back(state.position_rad);
            positions.velocity.push_back(state.velocity_rad_s);
            positions.effort.push_back(state.effort_nm);

            control_msgs::msg::InterfaceValue entry;
            entry.interface_names = {"position", "velocity", "effort", "fault"};
            entry.values = {state.position_rad, state.velocity_rad_s, state.effort_nm,
                            static_cast<double>(state.fault)};
            if (state.acceleration_valid)
            {
                entry.interface_names.push_back("acceleration");
                entry.values.push_back(state.acceleration_rad_s2);
            }
            dynamics.joint_names.push_back(joints[i].name);
            dynamics.interface_values.push_back(std::move(entry));
        }
        if (positions.name.size() != joints.size())
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Fresh feedback from %zu/%zu joints",
                                 positions.name.size(), joints.size());
        }
        if (!positions.name.empty())
        {
            joint_pub_->publish(positions);
            dynamic_pub_->publish(dynamics);
        }
    }

    void enable_effort(bool enable, SetBool::Response& response)
    {
        if (!enable)
        {
            effort_enabled_ = false;
            robot_->stop();
            response.success = !robot_->output_interrupted();
            response.message = response.success ? "effort disabled" : "stop write failed; output locked";
            return;
        }
        if (robot_->output_interrupted())
        {
            effort_enabled_ = false;
            response.success = false;
            response.message = "output interrupted, disable before re-enabling";
            return;
        }
        const auto& joints = robot_->config().joints;
        const auto snapshot = robot_->read_feedback();
        const auto& states = snapshot.joints;
        const auto buses = robot_->read_buses();
        effort_enabled_ = std::any_of(joints.begin(), joints.end(),
            [](const minione::JointConfig& joint) { return joint.max_effort_nm > 0; }) &&
            std::all_of(states.begin(), states.end(),
            [](const minione::JointState& state) { return state.valid && state.fault == 0; }) &&
            std::all_of(buses.begin(), buses.end(), [](const minione::BusState& bus) { return bus.fault == 0; });
        if (!effort_enabled_)
        {
            robot_->stop();
        }
        if (effort_enabled_) last_effort_stamp_ = now().nanoseconds();
        response.success = effort_enabled_;
        response.message = effort_enabled_ ? "ready for effort commands" : "check effort limits and feedback";
    }

    void command(const JointMessage& message)
    {
        if (!effort_enabled_)
        {
            return;
        }
        try
        {
            if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U)
                throw std::invalid_argument("invalid effort timestamp");
            const auto stamp = rclcpp::Time(message.header.stamp, get_clock()->get_clock_type());
            const auto age = now() - stamp;
            if (stamp.nanoseconds() <= last_effort_stamp_ || age.nanoseconds() < 0 ||
                age.seconds() > std::chrono::duration<double>(robot_->config().command_timeout).count())
                throw std::invalid_argument("effort requires a fresh increasing stamp after enable");
            last_effort_stamp_ = stamp.nanoseconds();
            if (message.name.size() != indices_.size() || message.effort.size() != indices_.size() ||
                !message.velocity.empty() || !message.position.empty())
            {
                throw std::invalid_argument("provide every joint name and its effort only");
            }
            std::vector<double> efforts(indices_.size());
            std::vector<bool> seen(indices_.size());
            for (std::size_t i = 0; i < message.name.size(); ++i)
            {
                const auto slot = indices_.at(message.name[i]);
                if (seen[slot])
                {
                    throw std::invalid_argument("duplicate joint name");
                }
                seen[slot] = true;
                efforts[slot] = message.effort[i];
            }
            robot_->command_efforts(efforts);
        }
        catch (const std::exception& error)
        {
            if (!robot_->output_interrupted()) robot_->stop();
            effort_enabled_ = false;
            RCLCPP_ERROR(get_logger(), "Effort disabled: %s", error.what());
        }
    }

    std::unique_ptr<minione::Robot> robot_;
#ifdef MINIONE_ROS_POLICY
    std::unique_ptr<minione::RosPolicy> policy_;
#endif
    rclcpp::Publisher<JointMessage>::SharedPtr motor_pub_, joint_pub_;
    rclcpp::Publisher<DynamicMessage>::SharedPtr dynamic_pub_;
    rclcpp::Subscription<JointMessage>::SharedPtr effort_sub_;
    rclcpp::Service<SetBool>::SharedPtr enable_service_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::map<std::string, std::size_t> indices_;
    int64_t last_effort_stamp_ = 0;
    bool effort_enabled_ = false;
    bool check_only_ = false;
};
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try
    {
        const auto node = std::make_shared<MinioneNode>();
        if (!node->check_only())
        {
            rclcpp::spin(node);
        }
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("minione"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
