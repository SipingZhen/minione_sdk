#include "minione_sdk/robot.hpp"

#include "canport.h"
#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <map>
#include <stdexcept>
#include <thread>

namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Ids = std::map<uint8_t, std::string>;

volatile std::sig_atomic_t interrupted = 0;

std::vector<float> read_positions(CanPort& port, const Ids& ids)
{
    const auto started = Clock::now();
    while (!interrupted && Clock::now() - started < 2s)
    {
        port.request_motor_state();
        std::this_thread::sleep_for(40ms);
        const auto oldest = std::max(started, Clock::now() - 150ms);
        std::vector<float> readings;
        for (const auto& item : ids)
        {
            motor_state_t state{};
            if (!port.get_motor_state(item.first, state) || state.time < oldest || state.num == 0 ||
                state.position == 999.0f || !std::isfinite(state.position))
            {
                break;
            }
            if (state.fault != 0 || std::abs(state.velocity) > 0.03f)
            {
                throw std::runtime_error(item.second + ": motor fault or moving axis");
            }
            readings.push_back(state.position);
        }
        if (readings.size() == ids.size() && port.copy_can_port_state().fault == FDCAN_STATUS_OK)
        {
            return readings;
        }
    }
    throw std::runtime_error("fresh stationary feedback unavailable");
}
}

int main(int argc, char** argv)
{
    if (argc < 3 || argc > 4)
    {
        std::fprintf(stderr, "Usage: %s <config.yaml> <all|CAN number> [--apply]\n", argv[0]);
        return 2;
    }
    const bool apply = argc == 4 && std::string(argv[3]) == "--apply";
    if (argc == 4 && !apply)
    {
        return 2;
    }
    std::signal(SIGINT, [](int) { interrupted = 1; });
    std::signal(SIGTERM, [](int) { interrupted = 1; });
    try
    {
        const auto config = minione::load_config(argv[1]);
        const std::string selection = argv[2];
        std::map<uint8_t, Ids> groups;
        for (const auto& joint : config.joints)
        {
            if (selection == "all" || selection == std::to_string(joint.can_port))
            {
                groups[joint.can_port].emplace(joint.motor_id, joint.name);
            }
        }
        if (groups.empty())
        {
            throw std::runtime_error("selected CAN port is not in the config");
        }

        const auto devices = minione::resolve_can_ports(config, selection == "all" ? 0 : groups.begin()->first);
        std::map<uint8_t, std::unique_ptr<CanPort>> ports;
        for (const auto& group : groups)
        {
            if (interrupted)
            {
                return 1;
            }
            ports.emplace(group.first, std::make_unique<CanPort>(group.first, group.second, devices.at(group.first)));
        }

        for (const auto& group : groups)
        {
            const auto positions = read_positions(*ports.at(group.first), group.second);
            std::size_t i = 0;
            for (const auto& axis : group.second)
            {
                std::printf("Before calibration: CAN %d ID %d %s %+.6f rad\n",
                            group.first, axis.first, axis.second.c_str(), positions[i++]);
            }
        }
        std::fflush(stdout);
        if (!apply)
        {
            return 0;
        }

        for (const auto& group : groups)
        {
            auto& port = *ports.at(group.first);
            read_positions(port, group.second);
            if (interrupted || port.motor_zero_pos_reset() != 0)
            {
                throw std::runtime_error("zero calibration interrupted or acknowledgement missing on CAN " +
                                         std::to_string(group.first));
            }
            for (const float position : read_positions(port, group.second))
            {
                if (std::abs(position) > 0.02f)
                {
                    throw std::runtime_error("fresh position outside zero tolerance on CAN " +
                                             std::to_string(group.first));
                }
            }
            std::printf("CAN %d: calibrated and verified\n", group.first);
            std::fflush(stdout);
        }
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "minione_zero: %s\n", error.what());
        return 1;
    }
    return 0;
}
