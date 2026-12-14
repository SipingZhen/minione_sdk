#include "canport.h"
#include "convert.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
using Clock = std::chrono::steady_clock;
using Seconds = std::chrono::duration<double>;

constexpr std::array<std::size_t, 5> kMotorCounts{{1, 6, 6, 4, 4}};
constexpr auto kControlPeriod = std::chrono::milliseconds(10);
constexpr auto kFeedbackTimeout = std::chrono::milliseconds(100);
constexpr auto kCenterDeadline = std::chrono::seconds(1);
constexpr auto kCenterMoveTime = std::chrono::milliseconds(900);
constexpr double kSinePeriod = 5.0;
constexpr double kOmega = 6.283185307179586 / kSinePeriod;
constexpr double kPositionStep = MY_2PI / POS_SCALE;
constexpr double kMaxPosition = 32765.0 * kPositionStep;
static_assert(ANGLE_UNIT == RADIAN_2PI, "motors_sine_5can requires radians");

volatile std::sig_atomic_t exit_requested = 0;

struct Axis
{
    uint8_t id;
    std::string address;
    double lower;
    double upper;
    double center;
    double amplitude;
    double start;
};

using Axes = std::array<std::vector<Axis>, kMotorCounts.size()>;
using Ports = std::array<std::unique_ptr<CanPort>, kMotorCounts.size()>;
using PortIds = std::array<uint8_t, kMotorCounts.size()>;

PortIds load_port_ids(const YAML::Node& config)
{
    const auto mapping = config["canport_ids"];
    if (!mapping)
    {
        return {{1, 2, 3, 4, 5}};
    }
    if (!mapping.IsSequence() || mapping.size() != kMotorCounts.size())
    {
        throw std::runtime_error("canport_ids must list five SDK CAN port numbers");
    }

    PortIds port_ids{};
    for (std::size_t group = 0; group < port_ids.size(); ++group)
    {
        const int port_id = mapping[group].as<int>();
        if (port_id < 1 || port_id > std::numeric_limits<uint8_t>::max())
        {
            throw std::runtime_error("canport_ids entries must be in [1, 255]");
        }
        if (std::find(port_ids.begin(), port_ids.end(), port_id) != port_ids.end())
        {
            throw std::runtime_error("canport_ids contains duplicate port " + std::to_string(port_id));
        }
        port_ids[group] = static_cast<uint8_t>(port_id);
    }
    return port_ids;
}

Axes load_axes(const YAML::Node& config, const PortIds& port_ids, bool require_limits)
{
    const int first_id = config["can1_motor_id"].as<int>();
    if (first_id < 1 || first_id > 30)
    {
        throw std::runtime_error("can1_motor_id must be in [1, 30]");
    }

    const auto limits = config["limits_rad"];
    if (require_limits && (!limits.IsSequence() || limits.size() != kMotorCounts.size()))
    {
        throw std::runtime_error("limits_rad must list five motor groups in canport_ids order");
    }

    Axes axes;
    for (std::size_t bus = 0; bus < axes.size(); ++bus)
    {
        const auto bus_name = "CAN " + std::to_string(port_ids[bus]);
        const auto bus_limits = require_limits ? limits[bus] : YAML::Node();
        if (require_limits && (!bus_limits.IsSequence() || bus_limits.size() != kMotorCounts[bus]))
        {
            throw std::runtime_error(bus_name + " requires " +
                                     std::to_string(kMotorCounts[bus]) + " limit pairs");
        }
        for (std::size_t slot = 0; slot < kMotorCounts[bus]; ++slot)
        {
            const auto id = static_cast<uint8_t>(bus == 0 ? first_id : slot + 1);
            const auto address = bus_name + " ID " + std::to_string(id);
            if (!require_limits)
            {
                axes[bus].push_back({id, address, 0.0, 0.0, 0.0, 0.0, 0.0});
                continue;
            }
            const auto pair = bus_limits[slot];
            if (!pair.IsSequence() || pair.size() != 2 || pair[0].IsNull() || pair[1].IsNull())
            {
                throw std::runtime_error(address + " requires [min_rad, max_rad]");
            }
            const double lower = pair[0].as<double>();
            const double upper = pair[1].as<double>();
            if (!std::isfinite(lower) || !std::isfinite(upper) || lower >= upper ||
                lower < -kMaxPosition || upper > kMaxPosition)
            {
                throw std::runtime_error(address + " has invalid position limits");
            }
            const double center = (lower + upper) / 2.0;
            const double amplitude = 0.45 * (upper - lower);
            if (pos_float2int(center - amplitude) == pos_float2int(center + amplitude))
            {
                throw std::runtime_error(address + " range is below the position resolution");
            }
            axes[bus].push_back({id, address, lower, upper, center, amplitude, 0.0});
        }
    }
    return axes;
}

double target_position(const Axis& axis, double elapsed)
{
    const double center_deadline = Seconds(kCenterDeadline).count();
    if (elapsed < center_deadline)
    {
        const double u = std::min(1.0, elapsed / Seconds(kCenterMoveTime).count());
        const double progress = u * u * (3.0 - 2.0 * u);
        return axis.start + (axis.center - axis.start) * progress;
    }
    const double phase = kOmega * std::fmod(elapsed - center_deadline, kSinePeriod);
    return axis.center + axis.amplitude * std::sin(phase);
}

bool fresh_feedback(CanPort& port, uint8_t id, Clock::time_point oldest, motor_state_t& state)
{
    return port.get_motor_state(id, state) && state.time >= oldest && state.position != 999.0f;
}

bool read_motion_feedback(CanPort& port, const Axis& axis, Clock::time_point oldest,
                          motor_state_t& state)
{
    if (!fresh_feedback(port, axis.id, oldest, state))
    {
        return false;
    }
    if (state.fault != 0)
    {
        throw std::runtime_error(axis.address + " reported fault " + std::to_string(state.fault));
    }
    if (!std::isfinite(state.position) || state.position < axis.lower || state.position > axis.upper)
    {
        throw std::runtime_error(axis.address + " feedback outside configured limits (" +
                                 std::to_string(state.position) + " rad)");
    }
    return true;
}

void show_feedback(const Ports& ports, const Axes& axes, const PortIds& port_ids)
{
    std::puts("Reading motor positions in rad. Press Ctrl+C to exit.");
    while (!exit_requested)
    {
        const auto requested = Clock::now();
        for (const auto& port : ports)
        {
            port->request_motor_state();
        }
        std::this_thread::sleep_until(requested + std::chrono::milliseconds(50));

        const auto oldest = std::max(requested, Clock::now() - kFeedbackTimeout);
        for (std::size_t bus = 0; bus < ports.size(); ++bus)
        {
            std::printf("CAN %d", port_ids[bus]);
            for (const auto& axis : axes[bus])
            {
                motor_state_t state;
                if (fresh_feedback(*ports[bus], axis.id, oldest, state))
                {
                    std::printf("  ID %d=%+.4f", axis.id, state.position);
                    if (state.fault != 0)
                    {
                        std::printf(" (fault %d)", state.fault);
                    }
                }
                else
                {
                    std::printf("  ID %d=--", axis.id);
                }
            }
            std::puts("");
        }
        std::puts("");
        std::fflush(stdout);
        std::this_thread::sleep_until(requested + std::chrono::milliseconds(500));
    }
}

void capture_start_positions(const Ports& ports, Axes& axes)
{
    const auto requested = Clock::now();
    const auto deadline = requested + std::chrono::seconds(1);
    while (!exit_requested)
    {
        for (const auto& port : ports)
        {
            port->request_motor_state();
        }
        std::this_thread::sleep_for(kControlPeriod);

        const auto now = Clock::now();
        const auto oldest = std::max(requested, now - kFeedbackTimeout);
        const Axis* missing = nullptr;
        for (std::size_t bus = 0; bus < ports.size(); ++bus)
        {
            for (auto& axis : axes[bus])
            {
                motor_state_t state;
                if (read_motion_feedback(*ports[bus], axis, oldest, state))
                {
                    axis.start = state.position;
                }
                else if (missing == nullptr)
                {
                    missing = &axis;
                }
            }
        }
        if (missing == nullptr)
        {
            return;
        }
        if (now >= deadline)
        {
            throw std::runtime_error(missing->address + " has no fresh startup feedback");
        }
    }
}

void run_motion(const Ports& ports, const Axes& axes)
{
    std::puts("Moving all motors to their centers. Press Ctrl+C to stop.");
    const auto start = Clock::now();
    auto next_tick = start;
    bool centering = true;
    while (!exit_requested)
    {
        const auto now = Clock::now();
        const double elapsed = Seconds(now - start).count();
        const bool check_center = centering && now - start >= kCenterDeadline;
        for (std::size_t bus = 0; bus < ports.size(); ++bus)
        {
            for (const auto& axis : axes[bus])
            {
                motor_state_t state;
                if (!read_motion_feedback(*ports[bus], axis, now - kFeedbackTimeout, state))
                {
                    throw std::runtime_error(axis.address + " feedback timed out");
                }
                const double tolerance = std::max(2.0 * kPositionStep,
                                                  std::min(0.02, 0.05 * axis.amplitude));
                if (check_center && std::abs(state.position - axis.center) > tolerance)
                {
                    throw std::runtime_error(axis.address + " missed its center at 1 s (" +
                                             std::to_string(state.position) + " rad, target " +
                                             std::to_string(axis.center) + " rad)");
                }
                ports[bus]->position(axis.id, target_position(axis, elapsed));
            }
        }
        if (exit_requested)
        {
            break;
        }
        for (const auto& port : ports)
        {
            port->send();
        }
        if (check_center)
        {
            centering = false;
            std::puts("All motors reached center. Running 5 s sine motion.");
        }

        next_tick += kControlPeriod;
        const auto after_send = Clock::now();
        if (next_tick <= after_send)
        {
            next_tick += ((after_send - next_tick) / kControlPeriod + 1) * kControlPeriod;
        }
        std::this_thread::sleep_until(next_tick);
    }
}

void stop_motion(const Ports& ports, const Axes& axes)
{
    for (std::size_t bus = 0; bus < ports.size(); ++bus)
    {
        for (const auto& axis : axes[bus])
        {
            ports[bus]->stop(axis.id);
        }
        ports[bus]->send();
    }
}
} // namespace

int main(int argc, char** argv)
{
    const bool help = argc == 2 && std::string(argv[1]) == "--help";
    const bool dry_run = argc == 3 && std::string(argv[1]) == "--dry-run";
    const bool feedback = argc == 3 && std::string(argv[1]) == "--feedback";
    if (help || (argc != 2 && !dry_run && !feedback))
    {
        std::printf("Usage: %s [--dry-run | --feedback] <limits.yaml>\n", argv[0]);
        return help ? 0 : 2;
    }

    try
    {
        const auto config = YAML::LoadFile(argv[argc - 1]);
        const auto port_ids = load_port_ids(config);
        auto axes = load_axes(config, port_ids, !feedback);
        if (dry_run)
        {
            for (const auto& bus_axes : axes)
            {
                for (const auto& axis : bus_axes)
                {
                    std::printf("%s  center %.6f rad  sine range [%.6f, %.6f] rad\n",
                                axis.address.c_str(), axis.center, axis.center - axis.amplitude,
                                axis.center + axis.amplitude);
                }
            }
            return 0;
        }

        std::signal(SIGINT, [](int) { exit_requested = 1; });
        std::signal(SIGTERM, [](int) { exit_requested = 1; });
        Ports ports;
        for (std::size_t bus = 0; bus < ports.size(); ++bus)
        {
            if (exit_requested)
            {
                return 0;
            }
            std::map<uint8_t, std::string> ids;
            for (const auto& axis : axes[bus])
            {
                ids.emplace(axis.id, axis.address);
            }
            ports[bus].reset(new CanPort(port_ids[bus], ids));
        }

        if (feedback)
        {
            show_feedback(ports, axes, port_ids);
            return 0;
        }

        capture_start_positions(ports, axes);
        if (exit_requested)
        {
            return 0;
        }
        try
        {
            run_motion(ports, axes);
        }
        catch (...)
        {
            stop_motion(ports, axes);
            throw;
        }
        stop_motion(ports, axes);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "motors_sine_5can: %s\n", e.what());
        return 1;
    }
}
