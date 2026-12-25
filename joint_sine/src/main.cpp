#include "joint_sine.hpp"

#include "minione_sdk/ankle_transmission.hpp"
#include "minione_sdk/hardware_lock.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
using Clock = std::chrono::steady_clock;
using Seconds = std::chrono::duration<double>;
constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

volatile std::sig_atomic_t g_exit_requested = 0;

void handle_signal(int)
{
    g_exit_requested = 1;
}

struct CliOptions
{
    std::string config_path;
    minione_sine::SineOverrides overrides;
    bool dry_run = false;
    bool sim = false;
    bool sim_fast = false;
    bool help = false;
};

void print_usage(const char* prog)
{
    std::printf(
        "Usage: %s [options]\n"
        "Options:\n"
        "  --config <YAML>        Sine config YAML (required unless passed via run.sh)\n"
        "  --robot-config <YAML>  Override robot_config path from sine config\n"
        "  --joint <name>         Override target joint_name\n"
        "  --freq <Hz>            Override frequency_hz\n"
        "  --amp <value>          Override amplitude (rad in position mode, N*m in torque mode)\n"
        "  --center <rad|auto>    Override center_rad\n"
        "  --duration <sec>       Override duration_s (0 = run until Ctrl+C)\n"
        "  --log-csv <path>       Write target/feedback CSV log\n"
        "  --hot-reload           Enable live reload when sine config file changes\n"
        "  --dry-run, --check     Validate config and print trajectory summary without hardware\n"
        "  --sim                  Run built-in 21-DOF PD simulation instead of real hardware\n"
        "  --sim-fast             With --sim and --duration > 0, step without wall-clock sleep\n"
        "  -h, --help             Show this help message\n",
        prog);
}

CliOptions parse_cli(int argc, char** argv)
{
    CliOptions opts;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        auto need_value = [&](const std::string& flag) -> std::string {
            if (i + 1 >= argc)
            {
                throw std::invalid_argument(flag + " requires a value");
            }
            return argv[++i];
        };
        if (arg == "-h" || arg == "--help")
        {
            opts.help = true;
            return opts;
        }
        else if (arg == "--config")
        {
            opts.config_path = need_value(arg);
        }
        else if (arg == "--robot-config")
        {
            opts.overrides.robot_config_path = need_value(arg);
        }
        else if (arg == "--joint")
        {
            opts.overrides.joint_name = need_value(arg);
        }
        else if (arg == "--freq")
        {
            opts.overrides.frequency_hz = std::stod(need_value(arg));
        }
        else if (arg == "--amp")
        {
            opts.overrides.amplitude = std::stod(need_value(arg));
        }
        else if (arg == "--center")
        {
            const auto val = need_value(arg);
            if (val == "auto" || val == "current")
            {
                opts.overrides.center_auto = true;
                opts.overrides.center_rad.reset();
            }
            else
            {
                opts.overrides.center_auto = false;
                opts.overrides.center_rad = std::stod(val);
            }
        }
        else if (arg == "--duration")
        {
            opts.overrides.duration_s = std::stod(need_value(arg));
        }
        else if (arg == "--log-csv")
        {
            opts.overrides.log_csv = need_value(arg);
        }
        else if (arg == "--hot-reload")
        {
            opts.overrides.hot_reload = true;
        }
        else if (arg == "--dry-run" || arg == "--check")
        {
            opts.dry_run = true;
        }
        else if (arg == "--sim")
        {
            opts.sim = true;
        }
        else if (arg == "--sim-fast")
        {
            opts.sim = true;
            opts.sim_fast = true;
        }
        else if (arg.rfind("--", 0) != 0 && opts.config_path.empty())
        {
            opts.config_path = arg;
        }
        else
        {
            throw std::invalid_argument("unknown argument: " + arg);
        }
    }
    if (opts.config_path.empty())
    {
        throw std::invalid_argument("missing --config <sine_config.yaml>");
    }
    return opts;
}

void print_summary(const minione_sine::SineConfig& cfg,
                   const minione::Config& robot_cfg,
                   const std::map<std::string, minione_sine::UrdfJointLimit>& limits,
                   const char* mode_label)
{
    std::printf("=== Minione Joint Sine (%s) ===\n", mode_label);
    std::printf("  sine_config  : %s\n", cfg.config_path.c_str());
    std::printf("  robot_config : %s\n", cfg.robot_config_path.c_str());
    std::printf("  control_hz   : %.1f Hz | ramp=%.2f s | fade_in=%.2f s | duration=%s | other_joints=%s | hot_reload=%s\n",
                cfg.control_hz,
                cfg.ramp_duration_s,
                cfg.fade_in_s,
                cfg.duration_s > 0.0 ? (std::to_string(cfg.duration_s) + " s").c_str() : "continuous",
                minione_sine::to_string(cfg.other_joints_mode),
                cfg.hot_reload ? "on" : "off");
    for (const auto& t : cfg.targets)
    {
        const auto& jc = robot_cfg.joints[static_cast<std::size_t>(t.joint_index)];
        const double omega = kTwoPi * t.frequency_hz;
        const double peak_vel = omega * t.amplitude;
        const double peak_acc = omega * omega * t.amplitude;
        std::string center_str = t.center_rad ? ([&] {
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%+.4f rad", *t.center_rad);
            return std::string(buf);
        })()
                                              : "auto (startup q)";
        std::string lim_str = "n/a";
        if (const auto it = limits.find(t.joint_name); it != limits.end())
        {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "[%+.3f, %+.3f] rad", it->second.lower_rad, it->second.upper_rad);
            lim_str = buf;
        }
        if (t.control_mode == minione_sine::ControlMode::Position)
        {
            std::printf(
                "  target[%2d] %-20s (CAN %u ID %u) | mode=position | f=%.4f Hz | A=%.4f rad (%.2f deg) | "
                "center=%s | phase=%+.3f rad | peak_dq=%.3f rad/s | peak_ddq=%.3f rad/s^2 | "
                "kp=%.2f kd=%.2f | max_effort=%.2f N*m | urdf=%s\n",
                t.joint_index, t.joint_name.c_str(),
                static_cast<unsigned>(jc.can_port), static_cast<unsigned>(jc.motor_id),
                t.frequency_hz, t.amplitude, t.amplitude * kRadToDeg,
                center_str.c_str(), t.phase_rad, peak_vel, peak_acc,
                t.kp, t.kd, jc.max_effort_nm, lim_str.c_str());
        }
        else
        {
            std::printf(
                "  target[%2d] %-20s (CAN %u ID %u) | mode=torque   | f=%.4f Hz | A=%.4f N*m | "
                "phase=%+.3f rad | max_effort=%.2f N*m\n",
                t.joint_index, t.joint_name.c_str(),
                static_cast<unsigned>(jc.can_port), static_cast<unsigned>(jc.motor_id),
                t.frequency_hz, t.amplitude, t.phase_rad, jc.max_effort_nm);
        }
    }
    std::fflush(stdout);
}

void verify_real_effort_limits(const minione_sine::SineConfig& cfg, const minione::Config& robot_cfg)
{
    for (const auto& t : cfg.targets)
    {
        const auto& jc = robot_cfg.joints[static_cast<std::size_t>(t.joint_index)];
        if (jc.max_effort_nm <= 0.0)
        {
            throw std::runtime_error(
                "joint '" + jc.name + "' has max_effort_nm=0 in " + cfg.robot_config_path +
                ". Configure positive effort limits (e.g., joint_studio/minione_third_effort.yaml) before real-robot motion.");
        }
        if (t.control_mode == minione_sine::ControlMode::Torque && t.amplitude > jc.max_effort_nm)
        {
            throw std::invalid_argument(
                "joint '" + jc.name + "': torque amplitude (" + std::to_string(t.amplitude) +
                " N*m) exceeds max_effort_nm (" + std::to_string(jc.max_effort_nm) + " N*m)");
        }
    }
}

minione::JointValues extract_positions(const minione::JointStates& states)
{
    minione::JointValues pos{};
    for (std::size_t i = 0; i < minione::kNumJoints; ++i)
    {
        pos[i] = states[i].position_rad;
    }
    return pos;
}

class CsvLogger
{
public:
    explicit CsvLogger(const std::string& path)
    {
        if (path.empty())
        {
            return;
        }
        const std::filesystem::path p(path);
        if (p.has_parent_path())
        {
            std::filesystem::create_directories(p.parent_path());
        }
        file_.open(path);
        if (!file_)
        {
            throw std::runtime_error("failed to open CSV log file for writing: " + path);
        }
        file_ << "time_s,joint_name,mode,q_ref_rad,dq_ref_rad_s,tau_ff_nm,q_actual_rad,dq_actual_rad_s,effort_nm\n";
        enabled_ = true;
    }

    void write(double time_s,
               const minione_sine::SineConfig& cfg,
               const minione::MotorCommands& cmds,
               const minione::JointStates& states)
    {
        if (!enabled_)
        {
            return;
        }
        for (const auto& t : cfg.targets)
        {
            const auto idx = static_cast<std::size_t>(t.joint_index);
            const auto& cmd = cmds[idx];
            const auto& st = states[idx];
            file_ << std::fixed << std::setprecision(6)
                  << time_s << ','
                  << t.joint_name << ','
                  << minione_sine::to_string(t.control_mode) << ','
                  << cmd.pos << ','
                  << cmd.vel << ','
                  << cmd.tau << ','
                  << st.position_rad << ','
                  << st.velocity_rad_s << ','
                  << st.effort_nm << '\n';
        }
    }

    bool enabled() const { return enabled_; }

private:
    std::ofstream file_;
    bool enabled_ = false;
};

void print_status_line(double elapsed_s,
                       const minione_sine::SineConfig& cfg,
                       const minione_sine::SampleResult& sample,
                       const minione::JointStates& states)
{
    std::printf("[t=%7.3fs%s]", elapsed_s, sample.ramping ? " RAMP" : " SINE");
    for (const auto& t : cfg.targets)
    {
        const auto idx = static_cast<std::size_t>(t.joint_index);
        const auto& cmd = sample.commands[idx];
        const auto& st = states[idx];
        if (t.control_mode == minione_sine::ControlMode::Position)
        {
            std::printf(" %s: ref=%+.4f act=%+.4f err=%+.4f rad tau=%+.2f N*m |",
                        t.joint_name.c_str(), cmd.pos, st.position_rad, cmd.pos - st.position_rad, st.effort_nm);
        }
        else
        {
            std::printf(" %s: tau_ref=%+.3f act=%+.3f N*m q=%+.4f rad |",
                        t.joint_name.c_str(), cmd.tau, st.effort_nm, st.position_rad);
        }
    }
    std::puts("");
    std::fflush(stdout);
}

minione::JointStates wait_for_real_feedback(minione::Robot& robot, double timeout_s)
{
    const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(Seconds(timeout_s));
    while (!g_exit_requested)
    {
        const auto snapshot = robot.read_feedback();
        const auto buses = robot.read_buses();
        const bool joints_ok = std::all_of(
            snapshot.joints.begin(), snapshot.joints.end(),
            [](const minione::JointState& s) { return s.valid && s.fault == 0; });
        const bool buses_ok = std::all_of(
            buses.begin(), buses.end(),
            [](const minione::BusState& b) { return b.fault == 0; });
        if (joints_ok && buses_ok)
        {
            return snapshot.joints;
        }
        if (Clock::now() >= deadline)
        {
            std::size_t valid_count = 0;
            for (const auto& s : snapshot.joints)
            {
                if (s.valid && s.fault == 0)
                {
                    ++valid_count;
                }
            }
            throw std::runtime_error("timed out waiting for healthy 21-joint & 5-CAN feedback (" +
                                     std::to_string(valid_count) + "/21 joints ready)");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    throw std::runtime_error("interrupted before receiving startup feedback");
}

struct RobotStopGuard
{
    minione::Robot& robot;
    ~RobotStopGuard()
    {
        robot.stop();
    }
};

} // namespace

int main(int argc, char** argv)
{
    try
    {
        const auto opts = parse_cli(argc, argv);
        if (opts.help)
        {
            print_usage(argv[0]);
            return 0;
        }

        const auto robot_config_path = minione_sine::resolve_robot_config_path(opts.config_path, opts.overrides);
        const auto robot_config = minione::load_config(robot_config_path);
        minione::make_ankle_transmissions(robot_config);

        auto sine_config = minione_sine::load_sine_config(opts.config_path, robot_config, opts.overrides);

        auto load_limits_for = [](const minione_sine::SineConfig& cfg) {
            std::map<std::string, minione_sine::UrdfJointLimit> loaded;
            if (!cfg.urdf_path.empty() && std::filesystem::is_regular_file(cfg.urdf_path))
            {
                loaded = minione_sine::load_urdf_joint_limits(cfg.urdf_path);
            }
            else if (cfg.enforce_urdf_limits)
            {
                throw std::runtime_error("URDF file not found for limit enforcement: " + cfg.urdf_path);
            }
            return loaded;
        };

        auto urdf_limits = load_limits_for(sine_config);

        const auto static_warnings = minione_sine::validate_limits(sine_config, urdf_limits, nullptr);
        for (const auto& w : static_warnings)
        {
            std::fprintf(stderr, "[WARNING] %s\n", w.c_str());
        }

        if (opts.dry_run)
        {
            print_summary(sine_config, robot_config, urdf_limits, "DRY-RUN");
            for (const auto& t : sine_config.targets)
            {
                const auto& jc = robot_config.joints[static_cast<std::size_t>(t.joint_index)];
                if (jc.max_effort_nm <= 0.0)
                {
                    std::printf("  [NOTE] %s has max_effort_nm=0 in robot_config (OK for dry-run/sim; set positive limit for real robot)\n",
                                jc.name.c_str());
                }
                else if (t.control_mode == minione_sine::ControlMode::Torque && t.amplitude > jc.max_effort_nm)
                {
                    throw std::invalid_argument(
                        "joint '" + jc.name + "': torque amplitude (" + std::to_string(t.amplitude) +
                        " N*m) exceeds max_effort_nm (" + std::to_string(jc.max_effort_nm) + " N*m)");
                }
            }
            return 0;
        }

        std::signal(SIGINT, handle_signal);
        std::signal(SIGTERM, handle_signal);

        CsvLogger logger(sine_config.log_csv);
        double print_period_s = sine_config.print_hz > 0.0 ? (1.0 / sine_config.print_hz) : 0.0;

        if (opts.sim)
        {
            minione_sine::SimPlant plant(robot_config, urdf_limits);
            const auto start_pos = extract_positions(plant.states());
            const auto runtime_warnings = minione_sine::validate_limits(sine_config, urdf_limits, &start_pos);
            for (const auto& w : runtime_warnings)
            {
                std::fprintf(stderr, "[WARNING] %s\n", w.c_str());
            }

            print_summary(sine_config, plant.effective_config(), urdf_limits, "SIM");
            if (plant.used_urdf_effort_fallback())
            {
                std::puts("  [INFO] robot_config has max_effort_nm=0; simulation using URDF effort limits.");
            }
            if (opts.sim_fast && sine_config.duration_s <= 0.0)
            {
                throw std::invalid_argument("--sim-fast requires duration_s > 0");
            }

            auto generator = std::make_unique<minione_sine::SineGenerator>(sine_config, start_pos);
            double dt = 1.0 / sine_config.control_hz;
            auto step_period = std::chrono::duration_cast<Clock::duration>(Seconds(dt));
            auto next_tick = Clock::now();
            double sim_elapsed = 0.0;
            double total_elapsed = 0.0;
            double next_print = 0.0;
            auto last_mtime = std::filesystem::last_write_time(sine_config.config_path);
            double next_reload_check = 0.5;

            while (!g_exit_requested)
            {
                if (sine_config.hot_reload && total_elapsed >= next_reload_check)
                {
                    next_reload_check = total_elapsed + 0.5;
                    std::error_code ec;
                    const auto mtime = std::filesystem::last_write_time(sine_config.config_path, ec);
                    if (!ec && mtime != last_mtime)
                    {
                        last_mtime = mtime;
                        try
                        {
                            auto reloaded = minione_sine::load_sine_config(opts.config_path, robot_config, opts.overrides);
                            auto reloaded_limits = (reloaded.urdf_path == sine_config.urdf_path && !urdf_limits.empty())
                                                       ? urdf_limits
                                                       : load_limits_for(reloaded);
                            const auto cur_pos = extract_positions(plant.states());
                            const auto rw = minione_sine::validate_limits(reloaded, reloaded_limits, &cur_pos);
                            for (const auto& w : rw)
                            {
                                std::fprintf(stderr, "[WARNING] %s\n", w.c_str());
                            }
                            urdf_limits = std::move(reloaded_limits);
                            sine_config = std::move(reloaded);
                            dt = 1.0 / sine_config.control_hz;
                            step_period = std::chrono::duration_cast<Clock::duration>(Seconds(dt));
                            print_period_s = sine_config.print_hz > 0.0 ? (1.0 / sine_config.print_hz) : 0.0;
                            generator = std::make_unique<minione_sine::SineGenerator>(sine_config, cur_pos);
                            sim_elapsed = 0.0;
                            std::puts("[HOT-RELOAD] Applied updated sine_config smoothly.");
                            print_summary(sine_config, plant.effective_config(), urdf_limits, "SIM");
                        }
                        catch (const std::exception& err)
                        {
                            std::fprintf(stderr, "[HOT-RELOAD] Ignored invalid config: %s\n", err.what());
                        }
                    }
                }

                const auto sample = generator->evaluate(sim_elapsed);
                if (sample.finished)
                {
                    break;
                }
                plant.step(sample.commands, dt);
                logger.write(total_elapsed, sine_config, sample.commands, plant.states());

                if (print_period_s > 0.0 && total_elapsed >= next_print)
                {
                    print_status_line(total_elapsed, sine_config, sample, plant.states());
                    next_print = total_elapsed + print_period_s;
                }

                sim_elapsed += dt;
                total_elapsed += dt;
                if (!opts.sim_fast)
                {
                    next_tick += step_period;
                    const auto now = Clock::now();
                    if (next_tick <= now)
                    {
                        next_tick = now + step_period;
                    }
                    std::this_thread::sleep_until(next_tick);
                }
            }
            std::puts("Simulation finished cleanly.");
            return 0;
        }

        // Real hardware mode
        verify_real_effort_limits(sine_config, robot_config);
        minione::HardwareLock hw_lock;
        print_summary(sine_config, robot_config, urdf_limits, "REAL");
        std::puts("Opening CAN buses and waiting for healthy 21-joint feedback...");
        std::fflush(stdout);

        minione::Robot robot(robot_config_path);
        RobotStopGuard stop_guard{robot};

        const auto initial_states = wait_for_real_feedback(robot, sine_config.startup_timeout_s);
        const auto start_pos = extract_positions(initial_states);
        const auto runtime_warnings = minione_sine::validate_limits(sine_config, urdf_limits, &start_pos);
        for (const auto& w : runtime_warnings)
        {
            std::fprintf(stderr, "[WARNING] %s\n", w.c_str());
        }

        auto generator = std::make_unique<minione_sine::SineGenerator>(sine_config, start_pos);
        std::puts("Feedback online. Starting smooth sine wave output. Press Ctrl+C to stop.");
        std::fflush(stdout);

        auto cycle_start = Clock::now();
        const auto run_start = cycle_start;
        auto step_period = std::chrono::duration_cast<Clock::duration>(Seconds(1.0 / sine_config.control_hz));
        auto next_tick = cycle_start;
        double next_print = 0.0;
        auto last_mtime = std::filesystem::last_write_time(sine_config.config_path);
        auto next_reload_check = cycle_start + std::chrono::milliseconds(500);

        while (!g_exit_requested)
        {
            const auto now = Clock::now();
            if (robot.output_interrupted())
            {
                throw std::runtime_error("robot PD output interrupted (feedback timeout, motor fault, or CAN error)");
            }

            const auto snapshot = robot.read_feedback();
            if (sine_config.hot_reload && now >= next_reload_check)
            {
                next_reload_check = now + std::chrono::milliseconds(500);
                std::error_code ec;
                const auto mtime = std::filesystem::last_write_time(sine_config.config_path, ec);
                if (!ec && mtime != last_mtime)
                {
                    last_mtime = mtime;
                    try
                    {
                        auto reloaded = minione_sine::load_sine_config(opts.config_path, robot_config, opts.overrides);
                        if (reloaded.robot_config_path != robot_config_path)
                        {
                            throw std::invalid_argument("changing robot_config requires restarting the process");
                        }
                        auto reloaded_limits = (reloaded.urdf_path == sine_config.urdf_path && !urdf_limits.empty())
                                                   ? urdf_limits
                                                   : load_limits_for(reloaded);
                        verify_real_effort_limits(reloaded, robot_config);
                        const auto cur_pos = extract_positions(snapshot.joints);
                        const auto rw = minione_sine::validate_limits(reloaded, reloaded_limits, &cur_pos);
                        for (const auto& w : rw)
                        {
                            std::fprintf(stderr, "[WARNING] %s\n", w.c_str());
                        }
                        urdf_limits = std::move(reloaded_limits);
                        sine_config = std::move(reloaded);
                        step_period = std::chrono::duration_cast<Clock::duration>(Seconds(1.0 / sine_config.control_hz));
                        print_period_s = sine_config.print_hz > 0.0 ? (1.0 / sine_config.print_hz) : 0.0;
                        generator = std::make_unique<minione_sine::SineGenerator>(sine_config, cur_pos);
                        cycle_start = now;
                        std::puts("[HOT-RELOAD] Applied updated sine_config smoothly.");
                        print_summary(sine_config, robot_config, urdf_limits, "REAL");
                    }
                    catch (const std::exception& err)
                    {
                        std::fprintf(stderr, "[HOT-RELOAD] Ignored invalid config: %s\n", err.what());
                    }
                }
            }

            const double cycle_elapsed = Seconds(now - cycle_start).count();
            const double total_elapsed = Seconds(now - run_start).count();
            const auto sample = generator->evaluate(cycle_elapsed);
            if (sample.finished)
            {
                break;
            }

            robot.set_joint(sample.commands);
            logger.write(total_elapsed, sine_config, sample.commands, snapshot.joints);

            if (print_period_s > 0.0 && total_elapsed >= next_print)
            {
                print_status_line(total_elapsed, sine_config, sample, snapshot.joints);
                next_print = total_elapsed + print_period_s;
            }

            next_tick += step_period;
            const auto after_cmd = Clock::now();
            if (next_tick <= after_cmd)
            {
                next_tick += step_period * ((after_cmd - next_tick) / step_period + 1);
            }
            std::this_thread::sleep_until(next_tick);
        }

        robot.stop();
        std::puts("Stopped cleanly (STOP frame sent to all CAN buses).");
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "minione_joint_sine: %s\n", error.what());
        return 1;
    }
}
