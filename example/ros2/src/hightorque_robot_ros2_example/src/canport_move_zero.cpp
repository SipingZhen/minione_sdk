#include <rclcpp/rclcpp.hpp>
#include <cstdio>
#include <hightorque_robot_ros2_example/msg/motor_state.hpp>

#include "canport.h"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("canport_move_zero");
    auto publisher = node->create_publisher<hightorque_robot_ros2_example::msg::MotorState>(
        "motor_states", 10);
    // 通道编号为 1，第二个参数列出本节点要访问的电机 ID。
    CanPort can_port(1, {1});
    // 启动时重新标定零位，后续循环只查询状态。
    can_port.motor_zero_pos_reset();
    rclcpp::WallRate rate(100.0);

    while (rclcpp::ok())
    {
        can_port.request_motor_state();
        for (const auto& item : can_port.map_motors_state)
        {
            // 从 SDK 缓存读取反馈，每台电机各发布一条 motor_states 消息。
            const motor_state_t& state = item.second;
            hightorque_robot_ros2_example::msg::MotorState motor;
            motor.can_port_id = 1;
            motor.id = item.first;
            motor.mode = state.mode;
            motor.fault = state.fault;
            motor.position = state.position;
            motor.velocity = state.velocity;
            motor.torque = state.torque;
            publisher->publish(motor);
            std::printf("ID: %2d, mode: %2d, fault: %2d, pos: %2.3f, vel: %2.3f, tor: %2.3f\n",
                        static_cast<int>(item.first), state.mode, state.fault,
                        state.position, state.velocity, state.torque);
        }
        rclcpp::spin_some(node);
        rate.sleep();
    }

    // ROS 循环结束后，准备并发送停机命令。
    can_port.stop();
    can_port.send();
    rclcpp::shutdown();
    return 0;
}
