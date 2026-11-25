#include "canport.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <thread>


static std::atomic<bool> exit_flag(false);

int main()
{
    constexpr auto kControlPeriod = std::chrono::microseconds(1000);
    std::signal(SIGINT, [](int) { exit_flag.store(true); });

    // 通道编号为 1，第二个参数列出本例要访问的电机 ID。
    CanPort can_port(1, {1, 2, 3});

    float pos = 0.314f;
    std::chrono::steady_clock::time_point tick = std::chrono::steady_clock::now();
    auto next_tick = std::chrono::steady_clock::now();
    while (!exit_flag.load())
    {
        // 每秒翻转一次位置目标，在 ±0.314 rad 之间切换。
        if (std::chrono::steady_clock::now() - tick >= std::chrono::milliseconds(1000))
        {
            tick = std::chrono::steady_clock::now();
            pos *= -1;
        }

        for (const auto& item : can_port.map_motors_state)
        {
            const float id = item.first;
            can_port.pos_vel_acc(id, pos, 0.314f, 3.14f);
        }
        // 填好本轮各电机的命令后，再统一发送。
        can_port.send();
        
        for (const auto& item : can_port.map_motors_state)
        {
            const float id = item.first;
            const motor_state_t& motor = item.second;
            std::printf("ID: %2d, mode: %2d, fault: %2d, pos: %2.3f, vel: %2.3f, tor: %2.3f\n",
                        static_cast<int>(id), motor.mode, motor.fault,
                        motor.position, motor.velocity, motor.torque);
        }

        // 在上一周期的计划时刻上累加 1 ms，避免把处理时间叠加到周期里。
        next_tick += kControlPeriod;
        std::this_thread::sleep_until(next_tick);
    }

    // Ctrl+C 结束循环后，准备并发送停机命令。
    can_port.stop();
    can_port.send();
    return 0;
}
