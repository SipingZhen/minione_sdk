#include "joint_sine.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

namespace minione_sine
{
namespace
{
constexpr double kTwoPi = 6.28318530717958647692;

std::string resolve_relative(const std::string& base_file, const std::string& raw_path)
{
    if (raw_path.empty())
    {
        return {};
    }
    const std::filesystem::path p(raw_path);
    if (p.is_absolute())
    {
        return p.lexically_normal().string();
    }
    const auto base_dir = std::filesystem::absolute(std::filesystem::path(base_file)).parent_path();
    return (base_dir / p).lexically_normal().string();
}

ControlMode parse_control_mode(const std::string& value)
{
    if (value == "position")
    {
        return ControlMode::Position;
    }
    if (value == "torque")
    {
        return ControlMode::Torque;
    }
    throw std::invalid_argument("control_mode must be 'position' or 'torque', got: " + value);
}

OtherJointsMode parse_other_joints_mode(const std::string& value)
{
    if (value == "hold")
    {
        return OtherJointsMode::Hold;
    }
    if (value == "zero_torque")
    {
        return OtherJointsMode::ZeroTorque;
    }
    throw std::invalid_argument("other_joints_mode must be 'hold' or 'zero_torque', got: " + value);
}

template <class T>
T value_or(const YAML::Node& node, const char* key, const T& fallback)
{
    const auto field = node[key];
    return (field && !field.IsNull()) ? field.as<T>() : fallback;
}

double require_non_negative(const std::string& label, double value)
{
    if (!std::isfinite(value) || value < 0.0)
    {
        throw std::invalid_argument(label + " must be a finite non-negative number");
    }
    return value;
}

double require_positive(const std::string& label, double value)
{
    if (!std::isfinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(label + " must be a finite positive number");
    }
    return value;
}

double require_finite(const std::string& label, double value)
{
    if (!std::isfinite(value))
    {
        throw std::invalid_argument(label + " must be finite");
    }
    return value;
}

std::optional<double> parse_center_node(const YAML::Node& node, const std::string& label)
{
    if (!node || node.IsNull())
    {
        return std::nullopt;
    }
    if (node.IsScalar())
    {
        const auto text = node.as<std::string>();
        if (text == "auto" || text == "current")
        {
            return std::nullopt;
        }
        return require_finite(label, node.as<double>());
    }
    throw std::invalid_argument(label + " must be 'auto' or a finite number (rad)");
}

std::string read_required_string(const YAML::Node& node, const char* primary, const char* alias,
                                 const std::string& context)
{
    const auto a = node[primary];
    const auto b = alias ? node[alias] : YAML::Node();
    if (a && !a.IsNull() && b && !b.IsNull())
    {
        throw std::invalid_argument(context + ": specify only one of '" + primary + "' or '" + alias + "'");
    }
    if (a && !a.IsNull())
    {
        return a.as<std::string>();
    }
    if (b && !b.IsNull())
    {
        return b.as<std::string>();
    }
    throw std::invalid_argument(context + ": missing required field '" + primary + "'");
}

double read_required_double(const YAML::Node& node,
                            const std::vector<const char*>& keys,
                            const std::string& context)
{
    const char* found_key = nullptr;
    YAML::Node found_node;
    for (const char* key : keys)
    {
        const auto field = node[key];
        if (field && !field.IsNull())
        {
            if (found_key != nullptr)
            {
                throw std::invalid_argument(context + ": conflicting fields '" + found_key + "' and '" + key + "'");
            }
            found_key = key;
            found_node = field;
        }
    }
    if (!found_key)
    {
        throw std::invalid_argument(context + ": missing required field '" + keys.front() + "'");
    }
    return found_node.as<double>();
}

std::string valid_joint_names_list(const minione::Config& robot_config)
{
    std::ostringstream oss;
    for (std::size_t i = 0; i < robot_config.joints.size(); ++i)
    {
        if (i > 0)
        {
            oss << ", ";
        }
        oss << robot_config.joints[i].name;
    }
    return oss.str();
}

// Extract an XML attribute value (e.g. name="waist_yaw_joint") from a tag substring.
std::optional<std::string> xml_attr(const std::string& tag, const std::string& attr_name)
{
    const std::string needle = attr_name + "=";
    std::size_t pos = 0;
    while ((pos = tag.find(needle, pos)) != std::string::npos)
    {
        if (pos > 0)
        {
            const char prev = tag[pos - 1];
            if (prev != ' ' && prev != '\t' && prev != '\n' && prev != '\r')
            {
                pos += needle.size();
                continue;
            }
        }
        const std::size_t quote_pos = pos + needle.size();
        if (quote_pos >= tag.size())
        {
            return std::nullopt;
        }
        const char quote = tag[quote_pos];
        if (quote != '"' && quote != '\'')
        {
            pos = quote_pos;
            continue;
        }
        const std::size_t end_quote = tag.find(quote, quote_pos + 1);
        if (end_quote == std::string::npos)
        {
            return std::nullopt;
        }
        return tag.substr(quote_pos + 1, end_quote - quote_pos - 1);
    }
    return std::nullopt;
}

SineTargetConfig parse_target_node(const YAML::Node& node,
                                   const SineConfig& defaults,
                                   const minione::Config& robot_config,
                                   const std::string& context)
{
    if (!node.IsMap())
    {
        throw std::invalid_argument(context + " must be a YAML mapping");
    }
    SineTargetConfig target;
    target.joint_name = read_required_string(node, "joint_name", "joint", context);
    target.joint_index = robot_config.getJointsIndex(target.joint_name);
    if (target.joint_index < 0)
    {
        throw std::invalid_argument(context + ": unknown joint_name '" + target.joint_name +
                                    "'. Valid joints: " + valid_joint_names_list(robot_config));
    }

    target.control_mode = node["control_mode"]
                              ? parse_control_mode(node["control_mode"].as<std::string>())
                              : defaults.default_control_mode;
    target.frequency_hz = require_non_negative(
        context + ".frequency_hz",
        read_required_double(node, {"frequency_hz", "frequency"}, context));
    target.amplitude = require_non_negative(
        context + ".amplitude_rad",
        read_required_double(node, {"amplitude_rad", "amplitude", "amplitude_nm"}, context));
    target.center_rad = parse_center_node(node["center_rad"], context + ".center_rad");
    target.phase_rad = require_finite(context + ".phase_rad", value_or(node, "phase_rad", 0.0));
    target.kp = require_non_negative(context + ".kp", value_or(node, "kp", defaults.default_kp));
    target.kd = require_non_negative(context + ".kd", value_or(node, "kd", defaults.default_kd));
    return target;
}

double smoothstep(double u)
{
    u = std::clamp(u, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
}

double smoothstep_deriv(double u, double duration)
{
    if (duration <= 0.0 || u <= 0.0 || u >= 1.0)
    {
        return 0.0;
    }
    return 6.0 * u * (1.0 - u) / duration;
}

} // namespace

const char* to_string(ControlMode mode)
{
    return mode == ControlMode::Position ? "position" : "torque";
}

const char* to_string(OtherJointsMode mode)
{
    return mode == OtherJointsMode::Hold ? "hold" : "zero_torque";
}

std::map<std::string, UrdfJointLimit> load_urdf_joint_limits(const std::string& urdf_path)
{
    std::ifstream file(urdf_path);
    if (!file)
    {
        throw std::runtime_error("failed to open URDF file: " + urdf_path);
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    const std::string xml = buffer.str();

    std::map<std::string, UrdfJointLimit> limits;
    std::size_t pos = 0;
    while ((pos = xml.find("<joint", pos)) != std::string::npos)
    {
        const std::size_t open_end = xml.find('>', pos);
        if (open_end == std::string::npos)
        {
            break;
        }
        const std::string open_tag = xml.substr(pos, open_end - pos + 1);
        const std::size_t close_pos = xml.find("</joint>", open_end);
        if (close_pos == std::string::npos)
        {
            break;
        }
        const auto type = xml_attr(open_tag, "type");
        const auto name = xml_attr(open_tag, "name");
        if (type && *type == "revolute" && name && !name->empty())
        {
            const std::string body = xml.substr(open_end + 1, close_pos - open_end - 1);
            const std::size_t lim_pos = body.find("<limit");
            if (lim_pos != std::string::npos)
            {
                const std::size_t lim_end = body.find('>', lim_pos);
                if (lim_end != std::string::npos)
                {
                    const std::string lim_tag = body.substr(lim_pos, lim_end - lim_pos + 1);
                    UrdfJointLimit entry;
                    entry.lower_rad = std::stod(xml_attr(lim_tag, "lower").value_or("-3.14159265"));
                    entry.upper_rad = std::stod(xml_attr(lim_tag, "upper").value_or("3.14159265"));
                    entry.effort_nm = std::stod(xml_attr(lim_tag, "effort").value_or("10.0"));
                    entry.velocity_rad_s = std::stod(xml_attr(lim_tag, "velocity").value_or("6.2831853"));
                    limits[*name] = entry;
                }
            }
        }
        pos = close_pos + 8;
    }
    if (limits.empty())
    {
        throw std::runtime_error("no revolute joint limits found in URDF: " + urdf_path);
    }
    return limits;
}

std::string resolve_robot_config_path(const std::string& sine_config_path,
                                      const SineOverrides& overrides)
{
    if (overrides.robot_config_path && !overrides.robot_config_path->empty())
    {
        return std::filesystem::absolute(*overrides.robot_config_path).lexically_normal().string();
    }
    const auto root = YAML::LoadFile(sine_config_path);
    if (!root || !root.IsMap())
    {
        throw std::invalid_argument("sine config must be a YAML mapping: " + sine_config_path);
    }
    const auto robot_cfg = value_or(root, "robot_config", std::string("../../minione_sdk/config/minione.yaml"));
    return resolve_relative(sine_config_path, robot_cfg);
}

SineConfig load_sine_config(const std::string& sine_config_path,
                            const minione::Config& robot_config,
                            const SineOverrides& overrides)
{
    const auto root = YAML::LoadFile(sine_config_path);
    if (!root || !root.IsMap())
    {
        throw std::invalid_argument("sine config must be a YAML mapping: " + sine_config_path);
    }

    SineConfig cfg;
    cfg.config_path = std::filesystem::absolute(sine_config_path).lexically_normal().string();
    cfg.robot_config_path = resolve_robot_config_path(sine_config_path, overrides);
    cfg.urdf_path = resolve_relative(
        sine_config_path,
        value_or(root, "urdf_path", std::string("../../assets/robot/Minione/urdf/Minione_21dof.urdf")));

    cfg.default_control_mode = parse_control_mode(value_or(root, "control_mode", std::string("position")));
    cfg.default_kp = require_non_negative("kp", value_or(root, "kp", 20.0));
    cfg.default_kd = require_non_negative("kd", value_or(root, "kd", 1.5));

    cfg.other_joints_mode = parse_other_joints_mode(value_or(root, "other_joints_mode", std::string("hold")));
    cfg.hold_kp = require_non_negative("hold_kp", value_or(root, "hold_kp", 15.0));
    cfg.hold_kd = require_non_negative("hold_kd", value_or(root, "hold_kd", 1.0));

    cfg.control_hz = require_positive("control_hz", value_or(root, "control_hz", 500.0));
    if (cfg.control_hz > 10000.0)
    {
        throw std::invalid_argument("control_hz must be <= 10000 Hz");
    }
    cfg.ramp_duration_s = require_non_negative("ramp_duration_s", value_or(root, "ramp_duration_s", 2.0));
    cfg.fade_in_s = require_non_negative("fade_in_s", value_or(root, "fade_in_s", 1.0));
    cfg.duration_s = require_non_negative("duration_s", value_or(root, "duration_s", 0.0));
    cfg.startup_timeout_s = require_positive("startup_timeout_s", value_or(root, "startup_timeout_s", 5.0));

    cfg.hot_reload = value_or(root, "hot_reload", false);
    cfg.enforce_urdf_limits = value_or(root, "enforce_urdf_limits", true);

    cfg.print_hz = require_non_negative("print_hz", value_or(root, "print_hz", 5.0));
    const auto raw_csv = value_or(root, "log_csv", std::string(""));
    if (!raw_csv.empty())
    {
        cfg.log_csv = resolve_relative(sine_config_path, raw_csv);
    }

    if (overrides.duration_s)
    {
        cfg.duration_s = require_non_negative("--duration", *overrides.duration_s);
    }
    if (overrides.log_csv)
    {
        cfg.log_csv = *overrides.log_csv;
    }
    if (overrides.hot_reload)
    {
        cfg.hot_reload = *overrides.hot_reload;
    }

    const auto targets_node = root["targets"];
    const bool has_cli_single_override =
        overrides.joint_name.has_value() || overrides.frequency_hz.has_value() ||
        overrides.amplitude.has_value() || overrides.center_rad.has_value() || overrides.center_auto;

    if (targets_node && !targets_node.IsNull() && !overrides.joint_name.has_value())
    {
        if (!targets_node.IsSequence() || targets_node.size() == 0)
        {
            throw std::invalid_argument("targets must be a non-empty YAML sequence");
        }
        std::set<std::string> seen;
        for (std::size_t i = 0; i < targets_node.size(); ++i)
        {
            auto target = parse_target_node(
                targets_node[i], cfg, robot_config, "targets[" + std::to_string(i) + "]");
            if (!seen.insert(target.joint_name).second)
            {
                throw std::invalid_argument("duplicate joint_name in targets: " + target.joint_name);
            }
            if (overrides.frequency_hz)
            {
                target.frequency_hz = require_non_negative("--freq", *overrides.frequency_hz);
            }
            if (overrides.amplitude)
            {
                target.amplitude = require_non_negative("--amp", *overrides.amplitude);
            }
            if (overrides.center_auto)
            {
                target.center_rad = std::nullopt;
            }
            else if (overrides.center_rad)
            {
                target.center_rad = require_finite("--center", *overrides.center_rad);
            }
            cfg.targets.push_back(std::move(target));
        }
    }
    else
    {
        // If --joint matches an entry in targets:, inherit its defaults before applying CLI overrides.
        YAML::Node source_node = root;
        if (targets_node && targets_node.IsSequence() && overrides.joint_name.has_value())
        {
            for (std::size_t i = 0; i < targets_node.size(); ++i)
            {
                const auto entry = targets_node[i];
                if (!entry.IsMap())
                {
                    continue;
                }
                const auto name_node = entry["joint_name"] ? entry["joint_name"] : entry["joint"];
                if (name_node && !name_node.IsNull() && name_node.as<std::string>() == *overrides.joint_name)
                {
                    source_node = entry;
                    break;
                }
            }
        }

        SineTargetConfig target;
        if (overrides.joint_name)
        {
            target.joint_name = *overrides.joint_name;
        }
        else
        {
            target.joint_name = read_required_string(source_node, "joint_name", "joint", "sine_config");
        }
        target.joint_index = robot_config.getJointsIndex(target.joint_name);
        if (target.joint_index < 0)
        {
            throw std::invalid_argument("unknown joint_name '" + target.joint_name +
                                        "'. Valid joints: " + valid_joint_names_list(robot_config));
        }
        target.control_mode = source_node["control_mode"]
                                  ? parse_control_mode(source_node["control_mode"].as<std::string>())
                                  : cfg.default_control_mode;
        target.frequency_hz = overrides.frequency_hz
                                  ? require_non_negative("--freq", *overrides.frequency_hz)
                                  : require_non_negative(
                                        "frequency_hz",
                                        read_required_double(source_node, {"frequency_hz", "frequency"}, "sine_config"));
        target.amplitude = overrides.amplitude
                               ? require_non_negative("--amp", *overrides.amplitude)
                               : require_non_negative(
                                     "amplitude_rad",
                                     read_required_double(source_node, {"amplitude_rad", "amplitude", "amplitude_nm"}, "sine_config"));
        if (overrides.center_auto)
        {
            target.center_rad = std::nullopt;
        }
        else if (overrides.center_rad)
        {
            target.center_rad = require_finite("--center", *overrides.center_rad);
        }
        else
        {
            target.center_rad = parse_center_node(source_node["center_rad"], "center_rad");
        }
        target.phase_rad = require_finite("phase_rad", value_or(source_node, "phase_rad", 0.0));
        target.kp = require_non_negative("kp", value_or(source_node, "kp", cfg.default_kp));
        target.kd = require_non_negative("kd", value_or(source_node, "kd", cfg.default_kd));
        (void)has_cli_single_override;
        cfg.targets.push_back(std::move(target));
    }

    return cfg;
}

std::vector<std::string> validate_limits(
    const SineConfig& config,
    const std::map<std::string, UrdfJointLimit>& limits,
    const minione::JointValues* startup_positions)
{
    std::vector<std::string> warnings;
    for (const auto& target : config.targets)
    {
        if (target.control_mode != ControlMode::Position)
        {
            continue;
        }
        const auto it = limits.find(target.joint_name);
        if (it == limits.end())
        {
            continue;
        }
        const auto& lim = it->second;
        const double span = lim.upper_rad - lim.lower_rad;
        if (2.0 * target.amplitude > span + 1e-9)
        {
            std::ostringstream oss;
            oss << target.joint_name << ": peak-to-peak amplitude (" << (2.0 * target.amplitude)
                << " rad) exceeds URDF range [" << lim.lower_rad << ", " << lim.upper_rad << "] rad";
            if (config.enforce_urdf_limits)
            {
                throw std::invalid_argument(oss.str());
            }
            warnings.push_back(oss.str());
            continue;
        }

        std::optional<double> center = target.center_rad;
        if (!center && startup_positions != nullptr)
        {
            center = (*startup_positions)[static_cast<std::size_t>(target.joint_index)];
        }
        if (center)
        {
            const double low = *center - target.amplitude;
            const double high = *center + target.amplitude;
            if (low < lim.lower_rad - 1e-6 || high > lim.upper_rad + 1e-6)
            {
                std::ostringstream oss;
                oss << target.joint_name << ": sine trajectory [" << low << ", " << high
                    << "] rad exceeds URDF limits [" << lim.lower_rad << ", " << lim.upper_rad << "] rad";
                if (config.enforce_urdf_limits)
                {
                    throw std::invalid_argument(oss.str());
                }
                warnings.push_back(oss.str());
            }
        }
    }
    return warnings;
}

SineGenerator::SineGenerator(const SineConfig& config, const minione::JointValues& start_positions)
    : config_(config), start_positions_(start_positions), centers_(start_positions)
{
    target_slot_.fill(-1);
    bool needs_ramp = false;
    for (std::size_t i = 0; i < config_.targets.size(); ++i)
    {
        const auto& target = config_.targets[i];
        const auto idx = static_cast<std::size_t>(target.joint_index);
        target_slot_[idx] = static_cast<int>(i);
        if (target.control_mode == ControlMode::Position && target.center_rad.has_value())
        {
            centers_[idx] = *target.center_rad;
            if (std::abs(centers_[idx] - start_positions_[idx]) > 1e-6)
            {
                needs_ramp = true;
            }
        }
    }
    ramp_duration_s_ = needs_ramp ? config_.ramp_duration_s : 0.0;
}

SampleResult SineGenerator::evaluate(double elapsed_s) const
{
    SampleResult result;
    if (elapsed_s < 0.0)
    {
        elapsed_s = 0.0;
    }
    const bool in_ramp = ramp_duration_s_ > 0.0 && elapsed_s < ramp_duration_s_;
    result.ramping = in_ramp;
    const double sine_t = in_ramp ? 0.0 : (elapsed_s - ramp_duration_s_);
    if (config_.duration_s > 0.0 && sine_t >= config_.duration_s)
    {
        result.finished = true;
    }

    const double ramp_u = in_ramp ? (elapsed_s / ramp_duration_s_) : 1.0;
    const double ramp_s = in_ramp ? smoothstep(ramp_u) : 1.0;
    const double ramp_ds = in_ramp ? smoothstep_deriv(ramp_u, ramp_duration_s_) : 0.0;

    const double fade_u =
        (config_.fade_in_s > 0.0 && sine_t < config_.fade_in_s) ? (sine_t / config_.fade_in_s) : 1.0;
    const double env = (config_.fade_in_s > 0.0 && sine_t < config_.fade_in_s) ? smoothstep(fade_u) : 1.0;
    const double denv =
        (config_.fade_in_s > 0.0 && sine_t < config_.fade_in_s) ? smoothstep_deriv(fade_u, config_.fade_in_s) : 0.0;

    for (std::size_t i = 0; i < minione::kNumJoints; ++i)
    {
        auto& cmd = result.commands[i];
        cmd.motor_id = static_cast<int>(i);

        const int slot = target_slot_[i];
        if (slot < 0)
        {
            if (config_.other_joints_mode == OtherJointsMode::Hold)
            {
                cmd.pos = start_positions_[i];
                cmd.vel = 0.0;
                cmd.tau = 0.0;
                cmd.kp = config_.hold_kp;
                cmd.kd = config_.hold_kd;
            }
            else
            {
                cmd.pos = start_positions_[i];
                cmd.vel = 0.0;
                cmd.tau = 0.0;
                cmd.kp = 0.0;
                cmd.kd = 0.0;
            }
            continue;
        }

        const auto& target = config_.targets[static_cast<std::size_t>(slot)];
        const double omega = kTwoPi * target.frequency_hz;
        if (target.control_mode == ControlMode::Torque)
        {
            cmd.pos = start_positions_[i];
            cmd.vel = 0.0;
            cmd.kp = 0.0;
            cmd.kd = 0.0;
            if (in_ramp)
            {
                cmd.tau = 0.0;
            }
            else
            {
                const double theta = omega * sine_t + target.phase_rad;
                cmd.tau = env * target.amplitude * std::sin(theta);
            }
            continue;
        }

        cmd.kp = target.kp;
        cmd.kd = target.kd;
        cmd.tau = 0.0;
        if (in_ramp)
        {
            const double delta = centers_[i] - start_positions_[i];
            cmd.pos = start_positions_[i] + delta * ramp_s;
            cmd.vel = delta * ramp_ds;
        }
        else
        {
            const double theta = omega * sine_t + target.phase_rad;
            const double s = std::sin(theta);
            const double c = std::cos(theta);
            cmd.pos = centers_[i] + env * target.amplitude * s;
            cmd.vel = denv * target.amplitude * s + env * target.amplitude * omega * c;
        }
    }
    return result;
}

SimPlant::SimPlant(const minione::Config& robot_config,
                   const std::map<std::string, UrdfJointLimit>& limits,
                   double inertia,
                   double damping)
    : effective_config_(robot_config), inertia_(inertia), damping_(damping)
{
    const bool all_zero_effort = std::all_of(
        effective_config_.joints.begin(), effective_config_.joints.end(),
        [](const minione::JointConfig& j) { return j.max_effort_nm <= 0.0; });

    for (std::size_t i = 0; i < minione::kNumJoints; ++i)
    {
        const auto& joint = effective_config_.joints[i];
        const auto it = limits.find(joint.name);
        if (it != limits.end())
        {
            lower_[i] = it->second.lower_rad;
            upper_[i] = it->second.upper_rad;
            if (all_zero_effort)
            {
                effective_config_.joints[i].max_effort_nm = it->second.effort_nm;
                used_urdf_effort_fallback_ = true;
            }
        }
        else
        {
            lower_[i] = -3.14159265;
            upper_[i] = 3.14159265;
            if (all_zero_effort)
            {
                effective_config_.joints[i].max_effort_nm = 10.0;
                used_urdf_effort_fallback_ = true;
            }
        }
        const double init_q = std::clamp(0.0, lower_[i], upper_[i]);
        states_[i].position_rad = init_q;
        states_[i].velocity_rad_s = 0.0;
        states_[i].acceleration_rad_s2 = 0.0;
        states_[i].effort_nm = 0.0;
        states_[i].fault = 0;
        states_[i].valid = true;
        states_[i].acceleration_valid = true;
    }
}

void SimPlant::step(const minione::MotorCommands& commands, double dt, int substeps)
{
    if (dt <= 0.0)
    {
        return;
    }
    const auto torques = minione::compute_joint_torques(effective_config_, commands, states_);
    const int n_sub = std::max(1, substeps);
    const double sub_dt = dt / static_cast<double>(n_sub);

    for (std::size_t i = 0; i < minione::kNumJoints; ++i)
    {
        double q = states_[i].position_rad;
        double dq = states_[i].velocity_rad_s;
        double ddq = 0.0;
        const double tau = torques[i];
        for (int s = 0; s < n_sub; ++s)
        {
            ddq = (tau - damping_ * dq) / inertia_;
            dq += ddq * sub_dt;
            q += dq * sub_dt;
            if (q < lower_[i])
            {
                q = lower_[i];
                if (dq < 0.0)
                {
                    dq = 0.0;
                }
            }
            else if (q > upper_[i])
            {
                q = upper_[i];
                if (dq > 0.0)
                {
                    dq = 0.0;
                }
            }
        }
        states_[i].position_rad = q;
        states_[i].velocity_rad_s = dq;
        states_[i].acceleration_rad_s2 = ddq;
        states_[i].effort_nm = tau;
        states_[i].valid = true;
        states_[i].acceleration_valid = true;
    }
}

} // namespace minione_sine
