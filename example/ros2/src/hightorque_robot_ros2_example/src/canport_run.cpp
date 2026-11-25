#include <rclcpp/rclcpp.hpp>
#include <cstdio>
#include <hightorque_robot_ros2_example/msg/motor_state.hpp>

#include <chrono>

#include "canport.h"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("canport_run");
    auto publisher = node->create_publisher<hightorque_robot_ros2_example::msg::MotorState>(
        "motor_states", 10);
    // 通道编号为 1，第二个参数列出本节点要访问的电机 ID。
    CanPort can_port(1, {1, 2, 3});
    float position = 0.314f;
    auto tick = std::chrono::steady_clock::now();
    rclcpp::WallRate rate(100.0);

    while (rclcpp::ok())
    {
        // 每秒翻转一次位置目标，在 ±0.314 rad 之间切换。
        if (std::chrono::steady_clock::now() - tick >= std::chrono::seconds(1))
        {
            tick = std::chrono::steady_clock::now();
            position *= -1.0f;
        }
        for (const auto& item : can_port.map_motors_state)
        {
            can_port.pos_vel_acc(static_cast<uint8_t>(item.first), position, 0.314f, 3.14f);
        }
        // 填好本轮各电机的命令后，再统一发送。
        can_port.send();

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
