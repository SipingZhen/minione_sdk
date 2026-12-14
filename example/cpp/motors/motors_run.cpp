#include "convert.h"
#include "robot.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <thread>


static std::atomic<bool> exit_flag(false);

static bool parse_number(const char* text, float& value)
{
    char* end = nullptr;
    value = std::strtof(text, &end);
    return end != text && *end == '\0' && std::isfinite(value);
}

int main(int argc, char** argv)
{
    if (argc > 4)
    {
        std::fprintf(stderr, "Usage: %s [target_position_rad [speed_rad_per_sec [acceleration_rad_per_sec2]]]\n",
                     argv[0]);
        return 2;
    }

    float pos = 0.314f;
    float speed = 0.314f;
    float acceleration = 3.14f;
    const bool alternate_position = argc == 1;
    if (!alternate_position)
    {
        constexpr float max_position = 32765.0f * MY_2PI / POS_SCALE;
        if (!parse_number(argv[1], pos) || std::abs(pos) > max_position)
        {
            std::fprintf(stderr, "Invalid target position in radians: %s\n", argv[1]);
            return 2;
        }
    }
    constexpr float max_speed = 32765.0f * MY_2PI / VEL_SCALE;
    if (argc >= 3 &&
        (!parse_number(argv[2], speed) || speed < MY_2PI / VEL_SCALE || speed > max_speed))
    {
        std::fprintf(stderr, "Invalid speed in radians per second: %s\n", argv[2]);
        return 2;
    }
    constexpr float max_acceleration = 32765.0f * MY_2PI / ACC_SCALE;
    if (argc == 4 &&
        (!parse_number(argv[3], acceleration) ||
         acceleration < MY_2PI / ACC_SCALE || acceleration > max_acceleration))
    {
        std::fprintf(stderr, "Invalid acceleration in radians per second squared: %s\n", argv[3]);
        return 2;
    }

    constexpr auto kControlPeriod = std::chrono::microseconds(1000);
    std::signal(SIGINT, [](int) { exit_flag.store(true); });

    // 入口 YAML 决定要创建的 CAN 通道和电机列表，路径相对于当前工作目录。
    Robot robot("../robot_param/robot_config.yaml");

    std::chrono::steady_clock::time_point tick = std::chrono::steady_clock::now();
    auto next_tick = std::chrono::steady_clock::now();
    while (!exit_flag.load())
    {
        // 未指定目标时，每秒在 ±0.314 rad 之间切换。
        if (alternate_position && std::chrono::steady_clock::now() - tick >= std::chrono::seconds(1))
        {
            tick = std::chrono::steady_clock::now();
            pos *= -1;
        }

        for (Motor& motor : robot.motors)
        {
            motor.pos_vel_acc(pos, speed, acceleration);
        }
        // 填好本轮各电机的命令后，再统一发送。
        robot.send();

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

    // Ctrl+C 结束循环后，准备并发送停机命令。
    robot.stop();
    robot.send();
    return 0;
}
