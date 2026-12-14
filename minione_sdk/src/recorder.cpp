#include "minione_sdk/recorder.hpp"

#include <atomic>
#include <charconv>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>
#include <unistd.h>

namespace minione
{
namespace
{
namespace fs = std::filesystem;
// Avoid filling the system volume on long runs. Check only in the writer.
constexpr std::uintmax_t reserve_bytes = 1024ULL * 1024 * 1024;

struct InferenceRow
{
    ControlTime time;
    InferenceTrace trace;
};

struct ControlRow
{
    ControlTime time;
    CommandTag tag;
    JointStates joints;
    MotorCommands targets;
    JointValues effort, sent, measured;
    bool active, write_ok;
};

template<class Row, std::size_t N>
struct Queue
{
    std::array<Row, N> rows;
    std::atomic<std::size_t> head{0}, tail{0}, dropped{0};

    void push(const Row& row)
    {
        const auto index = head.load();
        if (index - tail.load() >= N)
        {
            ++dropped;
            return;
        }
        rows[index % N] = row;
        head.store(index + 1);
    }

    bool pop(Row& row)
    {
        const auto index = tail.load();
        if (index == head.load()) return false;
        row = rows[index % N];
        tail.store(index + 1);
        return true;
    }
};

template<class T>
void field(std::string& line, T value)
{
    char buffer[64];
    const auto end = std::to_chars(buffer, buffer + sizeof(buffer), value).ptr;
    line.push_back(',');
    line.append(buffer, end);
}

void format(std::string& line, const InferenceRow& row)
{
    line = std::to_string(row.time.count());
    field(line, row.trace.id);
    for (auto x : row.trace.observation) field(line, x);
    for (auto x : row.trace.raw) field(line, x);
    for (auto x : row.trace.action) field(line, x);
}

void format(std::string& line, const ControlRow& row)
{
    line = std::to_string(row.time.count());
    line += row.tag.stage == Stage::Init ? ",INIT" : row.tag.stage == Stage::Stand ? ",STAND" : ",POLICY";
    field(line, row.tag.inference_id);
    field(line, int(row.active));
    field(line, int(row.write_ok));
    for (auto x : row.tag.base) field(line, x);
    for (std::size_t i = 0; i < kNumJoints; ++i)
    {
        const auto& q = row.joints[i];
        const auto& cmd = row.targets[i];
        field(line, int(q.valid));
        field(line, int(q.fault));
        for (double x : {q.position_rad, q.velocity_rad_s, q.effort_nm, cmd.pos, cmd.vel, cmd.kp,
                         cmd.kd, cmd.tau, row.effort[i], row.sent[i], row.measured[i]})
            field(line, x);
    }
}
} // namespace

struct RunRecorder::Impl
{
    Queue<ControlRow, 4096> control;
    Queue<InferenceRow, 256> policy;
    std::atomic<bool> done{false};
    std::ofstream controls, inferences;
    fs::path folder;
    std::thread writer;

    void write_rows()
    {
        std::string line;
        ControlRow c;
        InferenceRow p;
        auto flush = std::chrono::steady_clock::now();
        while (true)
        {
            const bool ending = done.load();
            const bool got_control = control.pop(c);
            const bool got_policy = policy.pop(p);
            if (got_control)
            {
                format(line, c);
                controls << line << '\n';
            }
            if (got_policy)
            {
                format(line, p);
                inferences << line << '\n';
            }
            const auto now = std::chrono::steady_clock::now();
            if (now >= flush)
            {
                std::error_code error;
                if (fs::space(folder, error).available < reserve_bytes || error)
                {
                    std::cerr << "Minione recording stopped: check free disk space in " << folder << std::endl;
                    return;
                }
                controls.flush();
                inferences.flush();
                flush = now + std::chrono::milliseconds(250);
            }
            if (!controls || !inferences)
            {
                std::cerr << "Minione recording failed: " << folder << std::endl;
                return;
            }
            if (!got_control && !got_policy)
            {
                if (ending) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        controls.close();
        inferences.close();
        if (control.dropped || policy.dropped || !controls || !inferences)
            std::cerr << "Minione incomplete recording: " << folder << std::endl;
        if (controls && inferences)
            std::ofstream(folder / "finished.txt") << control.dropped << ' ' << policy.dropped << ' '
                                                   << control.tail << ' ' << policy.tail << '\n';
    }

    void run() noexcept
    {
        try
        {
            write_rows();
        }
        catch (const std::exception& error)
        {
            std::cerr << "Minione recording failed: " << error.what() << std::endl;
        }
    }

    ~Impl()
    {
        done = true;
        if (writer.joinable()) writer.join();
    }
};

RunRecorder::RunRecorder(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
RunRecorder::~RunRecorder() = default;

std::shared_ptr<RunRecorder> RunRecorder::open(const std::string& source, const Config& config,
                                               const std::string& model, const std::string& policy)
{
    const char* root = std::getenv("MINIONE_RECORD_DIR");
    if (!root || !*root) return {};
    auto impl = std::make_unique<Impl>();
    const auto epoch = std::chrono::system_clock::now().time_since_epoch();
    const auto name = std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(epoch).count())
                      + "-" + source + "-" + std::to_string(getpid());
    const auto dir = fs::path(root) / name;
    if (!fs::create_directories(dir)) throw std::runtime_error("duplicate recording directory");
    impl->folder = dir;
    if (fs::space(dir).available < reserve_bytes)
        throw std::runtime_error("less than 1 GiB available for recording, use --no-record");
    std::ofstream metadata(dir / "session.txt");
    metadata << "source " << source << "\nankle_mode "
             << (config.ankle_mode == AnkleMode::Parallel ? "parallel" :
                 config.ankle_mode == AnkleMode::Direct ? "direct" : "unconfigured") << '\n';
    if (!model.empty()) metadata << "parameters onnx_v1\n";
    metadata.close();
    if (!metadata) throw std::runtime_error("cannot write session metadata");
    if (!model.empty())
    {
        fs::copy_file(model, dir / "policy.onnx");
        fs::copy_file(policy, dir / "policy.yaml");
    }
    std::ofstream info(dir / "joints.csv");
    info.precision(17);
    info << "joint,can,id,limit_nm,direction,ratio,zero_rad\n";
    auto& c = impl->controls;
    auto& p = impl->inferences;
    c.open(dir / "control.csv");
    p.open(dir / "policy.csv");
    c << "time_ns,stage,inference_id,active,write_ok,x,y,z,qx,qy,qz,qw";
    for (const auto& j : config.joints)
    {
        info << j.name << ',' << int(j.can_port) << ',' << int(j.motor_id) << ',' << j.max_effort_nm
             << ',' << j.direction << ',' << j.ratio << ',' << j.zero_rad << '\n';
        for (const auto* key : {"valid","fault","q","dq","tau_feedback","q_des","dq_des","kp","kd",
                                "tau_ff","tau_joint","tau_sent","tau_motor_feedback"})
            c << ',' << j.name << '/' << key;
    }
    info.close();
    c << std::endl;
    p << "time_ns,inference_id";
    for (std::size_t i = 0; i < LocomotionObservation{}.size(); ++i) p << ",obs_" << i;
    for (auto key : {"raw_action_", "action_"})
        for (std::size_t i = 0; i < kNumJoints; ++i) p << ',' << key << i;
    p << std::endl;
    if (!c || !p || !info) throw std::runtime_error("cannot create recording files");
    std::cerr << "Minione recording " << dir << std::endl;
    impl->writer = std::thread(&Impl::run, impl.get());
    return std::shared_ptr<RunRecorder>(new RunRecorder(std::move(impl)));
}

void RunRecorder::inference(ControlTime time, const InferenceTrace& trace)
{
    impl_->policy.push({time, trace});
}

void RunRecorder::control(ControlTime time, const CommandTag& tag, const JointStates& joints,
                          const MotorCommands* targets, const JointValues& effort,
                          const JointValues& sent, const JointStates& motors, bool write_ok)
{
    ControlRow row{time, tag, joints, targets ? *targets : MotorCommands{}, effort, sent, {},
                   targets != nullptr, write_ok};
    for (std::size_t i = 0; i < motors.size(); ++i)
        row.measured[i] = motors[i].effort_nm;
    impl_->control.push(row);
}
} // namespace minione
