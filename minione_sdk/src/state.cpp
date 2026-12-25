#include "minione_sdk/robot.hpp"
#include "minione_sdk/ankle_transmission.hpp"
#include "minione_sdk/hardware_lock.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <thread>

int main(int argc, char** argv)
{
    using namespace std::chrono_literals;
    const bool check_only = argc == 3 && std::string(argv[1]) == "--check-config";
    if (argc != 2 && !check_only)
    {
        std::fprintf(stderr, "Usage: %s [--check-config] <config.yaml>\n", argv[0]);
        return 2;
    }

    try
    {
        if (check_only)
        {
            const auto config = minione::load_config(argv[2]);
            minione::make_ankle_transmissions(config);
            for (const auto& joint : config.joints)
            {
                std::printf("CAN %d ID %d %s\n", joint.can_port, joint.motor_id, joint.name.c_str());
            }
            return 0;
        }

        minione::HardwareLock hw_lock;
        minione::Robot robot(argv[1]);
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        std::vector<minione::JointState> states;
        do
        {
            std::this_thread::sleep_for(20ms);
            states = robot.read();
        } while (std::chrono::steady_clock::now() < deadline &&
                 !std::all_of(states.begin(), states.end(), [](const minione::JointState& state) {
                     return state.valid && state.acceleration_valid;
                 }));

        bool healthy = true;
        for (const auto& bus : robot.read_buses())
        {
            std::printf("CAN %d state=%d tx=%d rx=%d\n", bus.can_port, bus.fault, bus.tx_errors, bus.rx_errors);
            healthy &= bus.fault == 0;
        }
        for (std::size_t i = 0; i < states.size(); ++i)
        {
            const auto& joint = robot.config().joints[i];
            const auto& state = states[i];
            std::printf("%s: ", joint.name.c_str());
            if (state.valid)
            {
                std::printf("q=%+.5f rad, dq=%+.5f rad/s, effort=%+.3f N.m, fault=%d",
                            state.position_rad, state.velocity_rad_s, state.effort_nm, state.fault);
                if (state.acceleration_valid)
                {
                    std::printf(", ddq=%+.5f rad/s^2", state.acceleration_rad_s2);
                }
                else
                {
                    std::printf(", ddq=unavailable");
                }
                std::puts("");
                healthy &= state.fault == 0;
            }
            else
            {
                std::puts("feedback unavailable");
                healthy = false;
            }
        }
        return healthy ? 0 : 1;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "minione_state: %s\n", error.what());
        return 1;
    }
}
