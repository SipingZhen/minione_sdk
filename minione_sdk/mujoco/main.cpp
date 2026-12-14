#include "simulation.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
using namespace minione::mujoco_sim;

void usage()
{
    std::cout << "Usage: minione_sdk/mujoco/run.sh [--mode hold|policy] [--fixed-base]\n"
                 "       [--headless] [--no-record] [--duration SEC] [--command VX VY YAW] [--log CSV]\n"
                 "       [--mjcf XML] [--robot-config YAML] [--model ONNX --policy-config YAML]\n"
                 "Window: Enter hold/policy, Space pause, R reset, Esc quit.\n"
                 "Velocity: W/S forward, A/D lateral, Q/E yaw. Release keys for zero.\n";
}

double number(const std::string& value)
{
    std::size_t end = 0;
    const double parsed = std::stod(value, &end);
    if (end != value.size() || !std::isfinite(parsed))
    {
        throw std::invalid_argument("expected a finite number: " + value);
    }
    return parsed;
}

struct Options
{
    SimulationOptions simulation;
    Velocity velocity{};
    double duration = 0;
    bool headless = false;
};

Options parse(int argc, char** argv)
{
    Options out;
    auto& sim = out.simulation;
    sim.mjcf = MINIONE_ASSET_ROOT "/assets/robot/Minione/mujoco/Minione.xml";
    sim.robot_config = MINIONE_SDK_ROOT "/config/minione.yaml";
    bool has_command = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string option = argv[i];
        const auto value = [&] {
            if (++i >= argc || std::string_view(argv[i]).substr(0, 2) == "--")
            {
                throw std::invalid_argument("missing value for " + option);
            }
            return std::string(argv[i]);
        };
        if (option == "--headless") out.headless = true;
        else if (option == "--no-record") sim.record = false;
        else if (option == "--fixed-base") sim.fixed_base = true;
        else if (option == "--mjcf") sim.mjcf = value();
        else if (option == "--robot-config") sim.robot_config = value();
        else if (option == "--policy-config") sim.policy_config = value();
        else if (option == "--model") sim.model = value();
        else if (option == "--log") sim.log = value();
        else if (option == "--duration")
        {
            out.duration = number(value());
            if (out.duration <= 0) throw std::invalid_argument("--duration must be positive");
        }
        else if (option == "--mode")
        {
            const auto mode = value();
            if (mode == "policy") sim.mode = Mode::Policy;
            else if (mode != "hold") throw std::invalid_argument("--mode must be hold or policy");
            else sim.mode = Mode::Hold;
        }
        else if (option == "--command")
        {
            has_command = true;
            for (auto& axis : out.velocity) axis = number(value());
        }
        else throw std::invalid_argument("unknown option " + option);
    }
    if (sim.model.empty() != sim.policy_config.empty())
    {
        throw std::invalid_argument("provide --model and --policy-config together");
    }
    if (sim.model.empty())
    {
        sim.model = MINIONE_SDK_ROOT "/policy/policy.onnx";
        sim.policy_config = MINIONE_SDK_ROOT "/policy/locomotion.yaml";
    }
    if (has_command && (!out.headless || sim.mode != Mode::Policy))
    {
        throw std::invalid_argument("--command requires --headless --mode policy");
    }
    if (out.headless && out.duration == 0)
    {
        out.duration = 10;
    }
    return out;
}
} // namespace

int main(int argc, char** argv)
{
    if (argc == 2 && (std::string_view(argv[1]) == "--help" || std::string_view(argv[1]) == "-h"))
    {
        usage();
        return 0;
    }
    try
    {
        const auto options = parse(argc, argv);
        Simulation simulation(options.simulation);
        std::cout << "MuJoCo: " << simulation.model()->nu << " joint motors, "
                  << simulation.timestep() * 1000 << " ms physics step, "
                  << (options.simulation.fixed_base ? "fixed" : "floating") << " base\n";
        if (!options.headless)
        {
            return run_viewer(simulation, options.duration);
        }
        const double steps = std::ceil(options.duration / simulation.timestep());
        if (steps >= static_cast<double>(std::numeric_limits<std::uint64_t>::max()))
        {
            throw std::invalid_argument("--duration exceeds the physics step counter range");
        }
        const auto step_count = static_cast<std::uint64_t>(steps);
        for (std::uint64_t i = 0; i < step_count; ++i)
        {
            simulation.step(options.velocity);
        }
        const auto base = simulation.base_position();
        std::cout << "Simulated " << simulation.time() << " s, base XYZ [m] "
                  << base[0] << ' ' << base[1] << ' ' << base[2] << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << "minione mujoco: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
