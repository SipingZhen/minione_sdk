#include "minione_sdk/recorder.hpp"
#include "minione_sdk/transmission.hpp"
#include "minione_sdk/ankle_transmission.hpp"

#include "canport.h"
#include "convert.h"
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <utility>

namespace minione
{
using Clock = std::chrono::steady_clock;

namespace
{
// On Linux, a single HT_COMM_7CAN board exposes 7 USB CDC-ACM interfaces numbered
// 00, 02, 04, 06, 08, 0a, 0c corresponding to CAN 1..7. Resolving by USB interface
// avoids depending on ttyACM* enumeration order across reboots or USB hubs.
std::map<uint8_t, std::string> find_single_ht_comm_7can_ports()
{
    const std::filesystem::path by_id("/dev/serial/by-id");
    std::error_code ec;
    if (!std::filesystem::is_directory(by_id, ec))
    {
        return {};
    }

    constexpr std::string_view prefix = "usb-Livelybot_HT_COMM_7CAN_";
    constexpr std::string_view if_tag = "-if";
    std::map<std::string, std::map<uint8_t, std::string>> boards;
    for (const auto& entry : std::filesystem::directory_iterator(by_id, ec))
    {
        const auto name = entry.path().filename().string();
        if (name.rfind(prefix, 0) != 0)
        {
            continue;
        }
        const auto tag_pos = name.rfind(if_tag);
        if (tag_pos == std::string::npos || tag_pos + if_tag.size() + 2 != name.size())
        {
            continue;
        }
        unsigned int interface_num = 0;
        const auto hex = name.substr(tag_pos + if_tag.size());
        if (std::sscanf(hex.c_str(), "%2x", &interface_num) != 1 || (interface_num % 2) != 0 || interface_num > 12)
        {
            continue;
        }
        const auto bus = static_cast<uint8_t>(1 + interface_num / 2);
        boards[name.substr(0, tag_pos)][bus] = entry.path().string();
    }
    if (boards.size() == 1)
    {
        return boards.begin()->second;
    }
    return {};
}
}  // namespace

std::map<uint8_t, std::string> resolve_can_ports(const Config& config, uint8_t selected)
{
    std::map<uint8_t, std::string> resolved;
    std::optional<std::map<uint8_t, std::string>> by_id_board;
    std::optional<std::vector<std::string>> detected;
    std::set<std::filesystem::path> used;
    if (const auto imu = std::getenv("MINIONE_ACTIVE_IMU_PORT"); imu && *imu)
    {
        used.insert(std::filesystem::weakly_canonical(imu));
    }
    for (const auto& [id, path] : config.can_ports)
    {
        std::string device = path;
        if (device == "auto")
        {
            if (selected && selected != id)
            {
                continue;
            }
            if (!by_id_board)
            {
                by_id_board = find_single_ht_comm_7can_ports();
            }
            if (const auto it = by_id_board->find(id); it != by_id_board->end())
            {
                device = it->second;
            }
            else
            {
                if (!detected)
                {
                    detected = CanPort::get_ser_list();
                }
                if (id > detected->size())
                {
                    throw std::runtime_error("CAN " + std::to_string(id) + " unavailable in auto mode, found " +
                                             std::to_string(detected->size()) + " communication ports");
                }
                device = detected->at(id - 1);
            }
        }
        const auto physical = std::filesystem::weakly_canonical(device);
        if (!used.insert(physical).second)
        {
            throw std::runtime_error("CAN " + std::to_string(id) + " shares a serial device: " + device);
        }
        if (!selected || selected == id)
        {
            if (!std::filesystem::is_character_file(physical))
            {
                throw std::runtime_error("CAN " + std::to_string(id) + " serial device unavailable: " + device);
            }
            resolved.emplace(id, physical.string());
        }
    }
    return resolved;
}

struct Robot::Impl
{
    struct Port
    {
        uint8_t number;
        std::unique_ptr<CanPort> device;
        std::vector<std::size_t> joints;
    };

    struct Sample
    {
        JointState state;
        Clock::time_point time{};
        uint32_t number = 0;
    };

    struct Ankle
    {
        std::unique_ptr<const AnkleTransmission> transmission;
        std::array<std::size_t, 2> indices;
    };

    Impl(const std::string& file, AnkleTransmissions transmissions) : config(load_config(file))
    {
        if (!transmissions.left && !transmissions.right)
            transmissions = make_ankle_transmissions(config);
        if (config.ankle_mode == AnkleMode::Parallel && (!transmissions.left || !transmissions.right))
        {
            throw std::logic_error("parallel ankle_mode requires left and right ankle solvers");
        }
        if (config.ankle_mode == AnkleMode::Direct && (transmissions.left || transmissions.right))
        {
            throw std::logic_error("direct ankle_mode cannot use an ankle solver");
        }
        register_ankle(std::move(transmissions.left), "l_ankle_pitch_joint", "l_ankle_roll_joint");
        register_ankle(std::move(transmissions.right), "r_ankle_pitch_joint", "r_ankle_roll_joint");

        std::map<uint8_t, std::vector<std::size_t>> groups;
        for (std::size_t i = 0; i < config.joints.size(); ++i)
        {
            groups[config.joints[i].can_port].push_back(i);
        }
        const auto devices = resolve_can_ports(config);
        for (const auto& entry : groups)
        {
            std::map<uint8_t, std::string> ids;
            for (const auto index : entry.second)
            {
                const auto& joint = config.joints[index];
                ids.emplace(joint.motor_id, joint.name);
            }
            ports.push_back({entry.first, std::make_unique<CanPort>(entry.first, ids, devices.at(entry.first)),
                             entry.second});
            buses.push_back({entry.first, FDCAN_STATUS_UNKNOWN, 0, 0});
        }
        worker = std::thread([this] { work(); });
    }

    void register_ankle(std::unique_ptr<const AnkleTransmission> transmission,
                        const char* pitch, const char* roll)
    {
        if (!transmission)
        {
            return;
        }
        const auto p = config.getJointsIndex(pitch);
        const auto r = config.getJointsIndex(roll);
        if (p < 0 || r < 0)
        {
            throw std::invalid_argument("ankle solver requires named pitch and roll joints");
        }
        ankles.push_back({std::move(transmission), {static_cast<std::size_t>(p), static_cast<std::size_t>(r)}});
    }

    ~Impl()
    {
        {
            const std::lock_guard<std::mutex> lock(mutex);
            exiting = true;
        }
        wake.notify_one();
        status_wake.notify_one();
        worker.join();
        if (status_worker.joinable())
        {
            status_worker.join();
        }
    }

    void update(const Port& port, std::size_t index, Clock::time_point now)
    {
        auto& sample = samples[index];
        const auto& joint = config.joints[index];
        motor_state_t raw{};
        if (!port.device->get_motor_state(joint.motor_id, raw) || raw.num == 0 ||
            raw.position == 999.0f || now - raw.time > config.feedback_timeout)
        {
            raw_states[index] = {};
            sample = {};
            return;
        }
        if (sample.state.valid && sample.number == raw.num && sample.time == raw.time)
        {
            return;
        }

        JointState next;
        next.position_rad = joint.direction * (raw.position - joint.zero_rad) / joint.ratio;
        next.velocity_rad_s = joint.direction * raw.velocity / joint.ratio;
        next.effort_nm = joint.direction * raw.torque * joint.ratio;
        next.fault = raw.fault;
        next.valid = std::isfinite(next.position_rad) && std::isfinite(next.velocity_rad_s) &&
                     std::isfinite(next.effort_nm);
        const auto dt = raw.time - sample.time;
        if (next.valid && sample.state.valid && raw.fault == 0 && sample.state.fault == 0 &&
            dt > Clock::duration::zero() && dt <= config.feedback_timeout)
        {
            next.acceleration_rad_s2 = (next.velocity_rad_s - sample.state.velocity_rad_s) /
                                       std::chrono::duration<double>(dt).count();
            next.acceleration_valid = std::isfinite(next.acceleration_rad_s2);
        }
        auto& motor = raw_states[index];
        motor = next;
        motor.position_rad = raw.position;
        motor.velocity_rad_s = raw.velocity;
        motor.effort_nm = raw.torque;
        motor.acceleration_rad_s2 *= joint.direction * joint.ratio;
        sample = {next, raw.time, raw.num};
    }

    void update_joint_samples()
    {
        JointStates actuators;
        for (std::size_t i = 0; i < samples.size(); ++i)
            actuators[i] = samples[i].state;
        const auto joints = MinioneTransmission::to_joints(actuators);
        for (std::size_t i = 0; i < samples.size(); ++i)
            joint_samples[i] = {joints[i], samples[i].time, samples[i].number};
        for (const auto& ankle : ankles)
        {
            const auto [p, r] = ankle.indices;
            const auto& pitch = samples[p];
            const auto& roll = samples[r];
            const auto oldest = std::min(pitch.time, roll.time);
            AnkleState result{};
            if (pitch.state.valid && roll.state.valid && pitch.state.fault == 0 && roll.state.fault == 0)
            {
                try
                {
                    result = ankle.transmission->joint_state({pitch.state, roll.state});
                }
                catch (...)
                {
                    // Either invalid axis leaves both outputs unavailable for this sample.
                }
            }
            const bool valid_pair = std::all_of(result.begin(), result.end(), [](const JointState& axis) {
                return axis.valid && std::isfinite(axis.position_rad) && std::isfinite(axis.velocity_rad_s) &&
                       std::isfinite(axis.effort_nm);
            });
            for (std::size_t i = 0; i < result.size(); ++i)
            {
                auto& axis = result[i];
                axis.valid = valid_pair;
                axis.acceleration_valid &= axis.valid && std::isfinite(axis.acceleration_rad_s2);
                if (axis.fault == 0)
                {
                    axis.fault = pitch.state.fault != 0 ? pitch.state.fault : roll.state.fault;
                }
                joint_samples[ankle.indices[i]] = {axis, oldest, 0};
            }
        }
    }

    bool ready(Clock::time_point now) const
    {
        return std::all_of(joint_samples.begin(), joint_samples.end(), [&](const Sample& s) {
            return s.state.valid && s.state.fault == 0 && now - s.time <= config.feedback_timeout;
        }) && std::all_of(buses.begin(), buses.end(), [](const BusState& bus) {
            return bus.fault == FDCAN_STATUS_OK;
        });
    }

    JointState read_sample(std::size_t index, Clock::time_point now) const
    {
        const auto& sample = joint_samples[index];
        auto state = sample.state;
        if (now - sample.time > config.feedback_timeout)
        {
            state.valid = false;
            state.acceleration_valid = false;
        }
        return state;
    }

    RobotHardwareStatus hardware_status() const
    {
        const auto now = Clock::now();
        JointStates joints;
        for (std::size_t i = 0; i < joints.size(); ++i)
            joints[i] = read_sample(i, now);
        auto status = RobotHardwareStatus::from_joints(joints);
        status.can_data = buses;
        for (std::size_t i = 0; i < joints.size(); ++i)
            status.joint_stamps[i] = joint_samples[i].time;
        return status;
    }

    void publish_status()
    {
        std::unique_lock<std::mutex> lock(mutex);
        while (!exiting)
        {
            status_wake.wait(lock, [this] { return exiting || status_callback; });
            if (exiting)
            {
                break;
            }
            const auto next = Clock::now() + config.period;
            const auto status = hardware_status();
            auto callback = status_callback;
            lock.unlock();
            try
            {
                (*callback)(status);
            }
            catch (const std::exception& error)
            {
                std::fprintf(stderr, "Minione hardware status callback: %s\n", error.what());
            }
            catch (...)
            {
                std::fputs("Minione hardware status callback failed\n", stderr);
            }
            callback.reset();
            lock.lock();
            status_wake.wait_until(lock, next, [this] { return exiting; });
        }
    }

    void send_stop()
    {
        if (sending_effort)
        {
            for (auto& port : ports)
            {
                port.device->stop();
                if (!port.device->send_checked())
                {
                    stop_write_failed = interrupted = true;
                    std::fprintf(stderr, "Minione CAN %u stop write failed, output locked until restart\n",
                                 static_cast<unsigned>(port.number));
                }
            }
            sending_effort = false;
        }
    }

    void clear_command()
    {
        command.reset();
        send_stop();
    }

    JointValues motor_torques(const MotorCommands& motorcmd, JointValues* calculated = nullptr) const
    {
        JointStates states;
        for (std::size_t i = 0; i < states.size(); ++i)
        {
            states[i] = joint_samples[i].state;
        }
        const auto joint_efforts = compute_joint_torques(config, motorcmd, states);
        if (calculated) *calculated = joint_efforts;
        JointStates actuators;
        for (std::size_t i = 0; i < samples.size(); ++i)
            actuators[i] = samples[i].state;
        auto torques = MinioneTransmission::to_actuator_efforts(actuators, joint_efforts);
        for (const auto& ankle : ankles)
        {
            const auto [p, r] = ankle.indices;
            const auto effort = ankle.transmission->actuator_efforts(
                {samples[p].state, samples[r].state}, {joint_efforts[p], joint_efforts[r]});
            torques[p] = effort[0];
            torques[r] = effort[1];
        }
        for (std::size_t i = 0; i < torques.size(); ++i)
        {
            const auto& joint = config.joints[i];
            torques[i] = joint.direction * torques[i] / joint.ratio;
            if (!std::isfinite(torques[i]) || std::abs(torques[i]) > 32765.0 / TQE_SCALE)
            {
                throw std::invalid_argument(joint.name + ": actuator torque is outside the protocol range");
            }
        }
        return torques;
    }

    void set_command(const MotorCommands& motorcmd, bool reject_excess_effort, CommandTag tag = {})
    {
        try
        {
            if (interrupted) throw std::runtime_error("PD output interrupted, call stop() before rearming");
            if (exiting)
            {
                throw std::runtime_error("Minione controller is shutting down");
            }
            for (std::size_t i = 0; i < motorcmd.size(); ++i)
            {
                const auto& joint = config.joints[i];
                const auto& target = motorcmd[i];
                if (target.motor_id != -1 && target.motor_id != static_cast<int>(i))
                {
                    throw std::invalid_argument(joint.name + ": motor_id does not match SDK index");
                }
                if (reject_excess_effort &&
                    (!std::isfinite(target.tau) || std::abs(target.tau) > joint.max_effort_nm))
                {
                    throw std::invalid_argument(joint.name + ": effort exceeds configured range");
                }
            }
            if (std::none_of(config.joints.begin(), config.joints.end(),
                             [](const JointConfig& joint) { return joint.max_effort_nm > 0; }))
            {
                throw std::logic_error("configure measured joint effort limits before using torque control");
            }
            const auto now = Clock::now();
            if (command && now - last_command > config.command_timeout)
                throw std::runtime_error("previous command expired");
            if (!ready(now))
            {
                throw std::runtime_error("fresh, fault-free feedback is required on all configured buses");
            }
            motor_torques(motorcmd);
            const bool starting = !command;
            command = motorcmd;
            command_tag = tag;
            last_command = now;
            if (starting)
            {
                wake.notify_one();
            }
        }
        catch (...)
        {
            interrupted = true;
            clear_command();
            throw;
        }
    }

    std::optional<JointValues> active_torques(Clock::time_point now, JointValues& calculated) const
    {
        if (!command || now - last_command > config.command_timeout || !ready(now))
        {
            return std::nullopt;
        }
        try
        {
            return motor_torques(*command, &calculated);
        }
        catch (...)
        {
            // Reject the entire frame if shifting feedback invalidates the torque or transmission.
            return std::nullopt;
        }
    }

    void work()
    {
        std::unique_lock<std::mutex> lock(mutex);
        auto next = Clock::now();
        while (!exiting)
        {
            const auto now = Clock::now();
            for (std::size_t i = 0; i < ports.size(); ++i)
            {
                const auto& port = ports[i];
                const auto status = port.device->copy_can_port_state();
                buses[i] = {port.number, status.fault, status.rx_err_num, status.tx_err_num};
                for (const auto index : port.joints)
                {
                    update(port, index, now);
                }
            }
            update_joint_samples();

            JointValues calculated{}, sent{};
            bool write_ok = true;
            if (const auto torques = active_torques(now, calculated))
            {
                for (auto& port : ports)
                {
                    for (const auto index : port.joints)
                    {
                        const auto& joint = config.joints[index];
                        const float value = static_cast<float>((*torques)[index]);
                        port.device->torque(joint.motor_id, value);
                        if (recorder) sent[index] = tqe_int2float(tqe_float2int(value));
                    }
                    if (!port.device->send_checked())
                    {
                        write_ok = false;
                        break;
                    }
                }
                sending_effort = true;
            }
            else
            {
                if (command) interrupted = true;
                clear_command();
                for (auto& port : ports)
                {
                    port.device->request_motor_state();
                }
            }
            if (recorder)
            {
                JointStates feedback;
                for (std::size_t i = 0; i < feedback.size(); ++i)
                    feedback[i] = joint_samples[i].state;
                recorder->control(now.time_since_epoch(), command ? command_tag : CommandTag{}, feedback,
                                  command ? &*command : nullptr, calculated, sent, raw_states, write_ok);
            }
            if (!write_ok)
            {
                interrupted = true;
                clear_command();
            }
            // Stay on the original time grid. Skip missed slots instead of
            // sending a burst of stale torques after a scheduling delay.
            const auto period = sending_effort ? config.pd_period : config.period;
            next += period;
            const auto after_io = Clock::now();
            if (next <= after_io)
            {
                next += period * ((after_io - next) / period + 1);
            }
            if (wake.wait_until(lock, next, [this] { return exiting || (!sending_effort && command); }))
            {
                next = Clock::now();
            }
        }
        send_stop();
    }

    const Config config;
    std::vector<Port> ports;
    mutable std::mutex mutex;
    std::condition_variable wake;
    std::condition_variable status_wake;
    JointStates raw_states{};
    std::array<Sample, kNumJoints> samples{};
    std::array<Sample, kNumJoints> joint_samples{};
    std::vector<Ankle> ankles;
    std::vector<BusState> buses;
    std::optional<MotorCommands> command;
    Clock::time_point last_command{};
    bool sending_effort = false;
    bool interrupted = false;
    bool stop_write_failed = false;
    CommandTag command_tag{};
    std::shared_ptr<RunRecorder> recorder;
    bool exiting = false;
    std::thread worker;
    std::thread status_worker;
    std::shared_ptr<const RobotHardwareStatusCallback> status_callback;
};

Robot::Robot(const std::string& config_path) : Robot(config_path, {}) {}
Robot::Robot(const std::string& config_path, AnkleTransmissions ankles)
    : impl_(std::make_unique<Impl>(config_path, std::move(ankles))) {}
Robot::~Robot() = default;

const Config& Robot::config() const { return impl_->config; }

int Robot::getJointsIndex(std::string_view name) const
{
    return impl_->config.getJointsIndex(name);
}

std::vector<JointState> Robot::read() const
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto now = Clock::now();
    std::vector<JointState> states;
    states.reserve(impl_->samples.size());
    for (std::size_t i = 0; i < impl_->samples.size(); ++i)
    {
        states.push_back(impl_->read_sample(i, now));
    }
    return states;
}

FeedbackSnapshot Robot::read_feedback() const
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    FeedbackSnapshot result;
    const auto now = Clock::now();
    for (std::size_t i = 0; i < kNumJoints; ++i)
    {
        const auto& joint = impl_->config.joints[i];
        auto& motor = result.motors[i];
        motor = {joint.can_port, joint.motor_id, impl_->raw_states[i], impl_->samples[i].time};
        if (now - motor.stamp > impl_->config.feedback_timeout)
            motor.state.valid = motor.state.acceleration_valid = false;
        result.joints[i] = impl_->read_sample(i, now);
    }
    return result;
}

std::vector<BusState> Robot::read_buses() const
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->buses;
}

RobotHardwareStatus Robot::read_hardware_status() const
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->hardware_status();
}

void Robot::subscribe_robot_hardware_status(RobotHardwareStatusCallback callback)
{
    auto next = callback ? std::make_shared<const RobotHardwareStatusCallback>(std::move(callback)) : nullptr;
    {
        const std::lock_guard<std::mutex> lock(impl_->mutex);
        if (next && !impl_->status_worker.joinable() && !impl_->exiting)
        {
            impl_->status_worker = std::thread([impl = impl_.get()] { impl->publish_status(); });
        }
        impl_->status_callback.swap(next);
    }
    impl_->status_wake.notify_one();
}

void Robot::set_joint(const MotorCommands& motorcmd)
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->set_command(motorcmd, false);
}

void Robot::set_recorder(std::shared_ptr<RunRecorder> recorder)
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->recorder = std::move(recorder);
}

bool Robot::output_interrupted() const
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->interrupted;
}

void Robot::set_joint(const MotorCommands& command, const CommandTag& tag)
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->set_command(command, false, tag);
}

void Robot::command_efforts(const std::vector<double>& effort_nm)
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    if (effort_nm.size() != kNumJoints)
    {
        impl_->interrupted = true;
        impl_->clear_command();
        throw std::invalid_argument("effort command must contain all 21 joints");
    }
    MotorCommands motorcmd{};
    for (std::size_t i = 0; i < motorcmd.size(); ++i)
    {
        motorcmd[i].tau = effort_nm[i];
    }
    impl_->set_command(motorcmd, true);
}

void Robot::stop()
{
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->clear_command();
    impl_->interrupted = impl_->stop_write_failed;
}
} // namespace minione
