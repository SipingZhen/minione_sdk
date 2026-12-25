#include "minione_sdk/robot.hpp"
#include "minione_sdk/hardware_lock.hpp"

#include "canport.h"
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Ids = std::map<uint8_t, std::string>;

volatile std::sig_atomic_t interrupted = 0;

double round6(double value)
{
    const double rounded = std::round(value * 1e6) / 1e6;
    return std::abs(rounded) < 1e-9 ? 0.0 : rounded;
}

std::string format_zero(double value)
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6) << round6(value);
    std::string s = oss.str();
    while (s.size() > 1 && s.back() == '0')
    {
        s.pop_back();
    }
    if (!s.empty() && s.back() == '.')
    {
        s.push_back('0');
    }
    return s;
}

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

std::size_t leading_spaces(const std::string& line)
{
    std::size_t n = 0;
    while (n < line.size() && line[n] == ' ')
    {
        ++n;
    }
    return n;
}

std::string trim_copy(const std::string& s)
{
    const auto start = s.find_first_not_of(" \t\r\n");
    if (start == std::string::npos)
    {
        return {};
    }
    const auto end = s.find_last_not_of(" \t\r\n");
    return s.substr(start, end - start + 1);
}

bool try_update_yaml_text_in_place(const std::string& content,
                                   const std::map<std::string, double>& updates,
                                   std::string& updated_out)
{
    std::vector<std::string> lines;
    std::istringstream iss(content);
    std::string line;
    while (std::getline(iss, line))
    {
        if (!line.empty() && line.back() == '\r')
        {
            line.pop_back();
        }
        lines.push_back(line);
    }

    int joints_line = -1;
    std::size_t joints_indent = 0;
    for (std::size_t i = 0; i < lines.size(); ++i)
    {
        const auto trimmed = trim_copy(lines[i]);
        if (trimmed == "joints:" || trimmed.rfind("joints: #", 0) == 0 || trimmed.rfind("joints:#", 0) == 0)
        {
            joints_line = static_cast<int>(i);
            joints_indent = leading_spaces(lines[i]);
            break;
        }
    }
    if (joints_line < 0)
    {
        return false;
    }

    std::set<std::string> applied;
    std::vector<std::string> out;
    out.reserve(lines.size() + updates.size());
    for (int i = 0; i <= joints_line; ++i)
    {
        out.push_back(lines[static_cast<std::size_t>(i)]);
    }

    const std::regex zero_inline_re(R"((\bzero_rad\s*:\s*)([^,}\s#]+))");
    std::size_t i = static_cast<std::size_t>(joints_line + 1);
    bool in_joints = true;
    while (i < lines.size())
    {
        const std::string& cur = lines[i];
        const std::string trimmed = trim_copy(cur);
        const std::size_t indent = leading_spaces(cur);

        if (in_joints && !trimmed.empty() && trimmed[0] != '#' && indent <= joints_indent)
        {
            in_joints = false;
        }
        if (!in_joints || trimmed.empty() || trimmed[0] == '#')
        {
            out.push_back(cur);
            ++i;
            continue;
        }

        const auto colon = trimmed.find(':');
        if (colon == std::string::npos)
        {
            out.push_back(cur);
            ++i;
            continue;
        }
        const std::string key = trim_copy(trimmed.substr(0, colon));
        const auto it = updates.find(key);
        if (it == updates.end())
        {
            out.push_back(cur);
            ++i;
            continue;
        }

        const std::string value_str = format_zero(it->second);
        const std::size_t open_brace = cur.find('{');
        const std::size_t close_brace = cur.rfind('}');
        if (open_brace != std::string::npos && close_brace != std::string::npos && open_brace < close_brace)
        {
            std::string inner = cur.substr(open_brace + 1, close_brace - open_brace - 1);
            if (std::regex_search(inner, zero_inline_re))
            {
                inner = std::regex_replace(inner, zero_inline_re, "$1" + value_str);
            }
            else
            {
                const std::string inner_trim = trim_copy(inner);
                if (inner_trim.empty())
                {
                    inner = "zero_rad: " + value_str;
                }
                else
                {
                    inner += ", zero_rad: " + value_str;
                }
            }
            out.push_back(cur.substr(0, open_brace + 1) + inner + cur.substr(close_brace));
            applied.insert(key);
            ++i;
            continue;
        }

        // Block-style joint entry: scan child lines with indent > joint indent.
        out.push_back(cur);
        ++i;
        std::size_t child_indent = indent + 2;
        bool replaced_zero = false;
        while (i < lines.size())
        {
            const std::string& sub = lines[i];
            const std::string sub_trim = trim_copy(sub);
            const std::size_t sub_indent = leading_spaces(sub);
            if (!sub_trim.empty() && sub_trim[0] != '#' && sub_indent <= indent)
            {
                break;
            }
            if (!sub_trim.empty() && sub_trim[0] != '#')
            {
                child_indent = sub_indent;
                const auto sub_colon = sub_trim.find(':');
                if (sub_colon != std::string::npos && trim_copy(sub_trim.substr(0, sub_colon)) == "zero_rad")
                {
                    out.push_back(std::string(sub_indent, ' ') + "zero_rad: " + value_str);
                    replaced_zero = true;
                    ++i;
                    continue;
                }
            }
            out.push_back(sub);
            ++i;
        }
        if (!replaced_zero)
        {
            out.push_back(std::string(child_indent, ' ') + "zero_rad: " + value_str);
        }
        applied.insert(key);
    }

    if (applied.size() != updates.size())
    {
        return false;
    }

    std::ostringstream oss;
    for (const auto& l : out)
    {
        oss << l << '\n';
    }
    updated_out = oss.str();
    return true;
}

bool verify_written_config(const std::filesystem::path& path,
                           const std::map<std::string, double>& expected_zeros)
{
    try
    {
        const auto loaded = minione::load_config(path.string());
        for (const auto& [name, expected] : expected_zeros)
        {
            const int idx = loaded.getJointsIndex(name);
            if (idx < 0)
            {
                return false;
            }
            if (std::abs(loaded.joints[static_cast<std::size_t>(idx)].zero_rad - round6(expected)) > 1e-5)
            {
                return false;
            }
        }
        return true;
    }
    catch (...)
    {
        return false;
    }
}

void save_zero_offsets_to_yaml(const std::string& config_path,
                               const std::map<std::string, double>& updates)
{
    const std::filesystem::path target(config_path);
    const std::filesystem::path tmp_path = config_path + ".tmp";

    std::ifstream in(target);
    if (!in)
    {
        throw std::runtime_error("failed to read config YAML: " + config_path);
    }
    std::ostringstream raw_buf;
    raw_buf << in.rdbuf();
    in.close();

    std::string updated_text;
    bool ok = false;
    if (try_update_yaml_text_in_place(raw_buf.str(), updates, updated_text))
    {
        {
            std::ofstream out(tmp_path, std::ios::trunc);
            if (!out)
            {
                throw std::runtime_error("failed to write temporary YAML: " + tmp_path.string());
            }
            out << updated_text;
        }
        ok = verify_written_config(tmp_path, updates);
    }

    if (!ok)
    {
        YAML::Node root = YAML::LoadFile(config_path);
        YAML::Node joints = root["joints"];
        if (!joints || !joints.IsMap())
        {
            throw std::runtime_error("invalid YAML: missing joints map");
        }
        for (const auto& [name, value] : updates)
        {
            joints[name]["zero_rad"] = round6(value);
        }
        {
            std::ofstream out(tmp_path, std::ios::trunc);
            if (!out)
            {
                throw std::runtime_error("failed to write temporary YAML: " + tmp_path.string());
            }
            out << root << '\n';
        }
        if (!verify_written_config(tmp_path, updates))
        {
            std::error_code ec;
            std::filesystem::remove(tmp_path, ec);
            throw std::runtime_error("failed to verify updated zero_rad values in YAML");
        }
    }

    std::filesystem::rename(tmp_path, target);
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 3 || argc > 4)
    {
        std::fprintf(stderr, "Usage: %s <config.yaml> <all|CAN number|joint_name> [--apply]\n", argv[0]);
        return 2;
    }
    const bool apply = argc == 4 && std::string(argv[3]) == "--apply";
    if (argc == 4 && !apply)
    {
        std::fprintf(stderr, "Usage: %s <config.yaml> <all|CAN number|joint_name> [--apply]\n", argv[0]);
        return 2;
    }
    std::signal(SIGINT, [](int) { interrupted = 1; });
    std::signal(SIGTERM, [](int) { interrupted = 1; });
    try
    {
        const std::string config_path = argv[1];
        const auto config = minione::load_config(config_path);
        const std::string selection = argv[2];

        std::map<uint8_t, Ids> all_bus_ids;
        std::map<uint8_t, Ids> groups;
        std::map<std::string, minione::JointConfig> selected_joints;
        for (const auto& joint : config.joints)
        {
            all_bus_ids[joint.can_port].emplace(joint.motor_id, joint.name);
            if (selection == "all" || selection == std::to_string(joint.can_port) || selection == joint.name)
            {
                groups[joint.can_port].emplace(joint.motor_id, joint.name);
                selected_joints.emplace(joint.name, joint);
            }
        }
        if (groups.empty())
        {
            throw std::runtime_error("selection '" + selection + "' does not match 'all', a CAN port, or a joint name");
        }

        minione::HardwareLock hw_lock;
        const uint8_t selected_bus = (groups.size() == 1) ? groups.begin()->first : 0;
        const auto devices = minione::resolve_can_ports(config, selected_bus);
        std::map<uint8_t, std::unique_ptr<CanPort>> ports;
        for (const auto& group : groups)
        {
            if (interrupted)
            {
                return 1;
            }
            // Register every configured motor on the bus so board set_cache_num() matches physical topology.
            ports.emplace(group.first,
                          std::make_unique<CanPort>(group.first, all_bus_ids.at(group.first), devices.at(group.first)));
        }

        for (const auto& group : groups)
        {
            const auto positions = read_positions(*ports.at(group.first), group.second);
            std::size_t i = 0;
            for (const auto& axis : group.second)
            {
                const auto& jc = selected_joints.at(axis.second);
                const double raw = positions[i++];
                const double q_joint = jc.direction * (raw - jc.zero_rad) / jc.ratio;
                std::printf("Before calibration: CAN %d ID %d %-20s motor_raw=%+.6f rad  zero_rad=%+.6f rad  joint_q=%+.6f rad\n",
                            group.first, axis.first, axis.second.c_str(), raw, jc.zero_rad, q_joint);
            }
        }
        std::fflush(stdout);
        if (!apply)
        {
            std::puts("Read-only preview complete (motor hardware zero untouched, YAML untouched). Pass --apply to save zero_rad to YAML.");
            return 0;
        }

        // Software zero-offset calibration ONLY: sample current motor raw positions,
        // verify stationarity on a second read BEFORE modifying disk, then atomically save zero_rad.
        std::map<std::string, double> new_zeros;
        for (const auto& group : groups)
        {
            if (interrupted)
            {
                return 1;
            }
            const auto positions = read_positions(*ports.at(group.first), group.second);
            std::size_t i = 0;
            for (const auto& axis : group.second)
            {
                new_zeros[axis.second] = round6(positions[i++]);
            }
        }

        std::this_thread::sleep_for(40ms);

        // Verify stationary stability on a second independent read BEFORE writing YAML.
        std::map<std::string, double> verified_q;
        for (const auto& group : groups)
        {
            if (interrupted)
            {
                return 1;
            }
            const auto positions = read_positions(*ports.at(group.first), group.second);
            std::size_t i = 0;
            for (const auto& axis : group.second)
            {
                const auto& jc = selected_joints.at(axis.second);
                const double raw = positions[i++];
                const double zero_rad = new_zeros.at(axis.second);
                const double q_joint = jc.direction * (raw - zero_rad) / jc.ratio;
                if (std::abs(q_joint) > 0.02)
                {
                    throw std::runtime_error(axis.second + ": position drifted outside +/-0.02 rad before save (" +
                                             std::to_string(q_joint) + " rad); YAML left unchanged");
                }
                verified_q[axis.second] = q_joint;
            }
        }

        save_zero_offsets_to_yaml(config_path, new_zeros);

        for (const auto& group : groups)
        {
            for (const auto& axis : group.second)
            {
                std::printf("Calibrated (YAML zero_rad): CAN %d ID %d %-20s zero_rad=%+.6f rad  joint_q=%+.6f rad\n",
                            group.first, axis.first, axis.second.c_str(),
                            new_zeros.at(axis.second), verified_q.at(axis.second));
            }
            std::printf("CAN %d: software zero_rad calibrated and verified (motor hardware zero untouched)\n", group.first);
            std::fflush(stdout);
        }
        std::printf("Saved %zu joint zero_rad offset(s) to %s\n", new_zeros.size(), config_path.c_str());
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "minione_zero: %s\n", error.what());
        return 1;
    }
    return 0;
}
