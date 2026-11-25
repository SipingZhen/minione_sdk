#include "robot.h"

#include <chrono>
#include <cstdio>
#include <thread>

int main()
{
    constexpr auto kControlPeriod = std::chrono::microseconds(1000);
    // 入口 YAML 决定要创建的 CAN 通道和电机列表，路径相对于当前工作目录。
    Robot robot("../robot_param/robot_config.yaml");

    // 启动时重新标定零位，后续循环只查询状态。
    robot.motor_zero_pos_reset();

    auto next_tick = std::chrono::steady_clock::now();
    while (1)
    {
        robot.request_motor_state();

        for (Motor& motor : robot.motors)
        {
            const motor_state_t* state = motor.get_motor_state();
            std::printf("ID: %2d, mode: %2d, fault: %2d, pos: %2.3f, vel: %2.3f, tor: %2.3f\n",
                        motor.get_id(), state->mode, state->fault,
                        state->position, state->velocity, state->torque);
        }

        // 在上一周期的计划时刻上累加 1 ms，避免把处理时间叠加到周期里。
        next_tick += kControlPeriod;
        std::this_thread::sleep_until(next_tick);
    }

    robot.stop();
    robot.send();
    return 0;
}
