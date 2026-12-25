#include "canport.h"
#include "convert.h"
#include "crc.h"
#include "serial_struct.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <map>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace
{
std::vector<uint8_t> make_frame(uint8_t cmd, const std::vector<uint8_t>& body_after_fdcan,
                                bool include_fdcan = true, uint16_t override_len = 0,
                                bool use_override_len = false)
{
    std::vector<uint8_t> payload;
    if (include_fdcan)
    {
        payload.push_back(0); // FDCAN_STATUS_OK
        payload.push_back(0); // tx_err_num
        payload.push_back(0); // rx_err_num
    }
    payload.insert(payload.end(), body_after_fdcan.begin(), body_after_fdcan.end());

    const uint16_t len = use_override_len ? override_len : static_cast<uint16_t>(payload.size());
    std::vector<uint8_t> frame(6 + payload.size());
    frame[0] = PROT_HEAD;
    frame[1] = cmd;
    frame[2] = static_cast<uint8_t>(len & 0xFF);
    frame[3] = static_cast<uint8_t>((len >> 8) & 0xFF);
    frame[4] = crc8_ccitt(&frame[1], 3);
    frame[5] = payload.empty() ? 0 : crc8_ccitt(payload.data(), payload.size());
    if (!payload.empty())
    {
        std::memcpy(&frame[6], payload.data(), payload.size());
    }
    return frame;
}

void write_all(int fd, const std::vector<uint8_t>& bytes)
{
    std::size_t written = 0;
    while (written < bytes.size())
    {
        const ssize_t n = ::write(fd, bytes.data() + written, bytes.size() - written);
        if (n <= 0)
        {
            break;
        }
        written += static_cast<std::size_t>(n);
    }
}

void require(bool cond, const char* msg)
{
    if (!cond)
    {
        throw std::runtime_error(msg);
    }
}
} // namespace

int main()
{
    // Verify NaN / +/-Inf conversion safety (non-finite safely encodes 0, finite overflow clamps to +/-32765)
    require(tqe_float2int(std::nanf("")) == 0, "tqe_float2int(NaN) must return 0");
    require(pos_float2int(std::nanf("")) == 0, "pos_float2int(NaN) must return 0");
    require(tqe_float2int(INFINITY) == 0, "tqe_float2int(+Inf) must return 0");
    require(tqe_float2int(-INFINITY) == 0, "tqe_float2int(-Inf) must return 0");
    require(tqe_float2int(1000.0f) == 32765, "tqe_float2int(overflow) must clamp to +32765");
    require(tqe_float2int(-1000.0f) == -32765, "tqe_float2int(-overflow) must clamp to -32765");

    const int master = ::posix_openpt(O_RDWR | O_NOCTTY);
    require(master >= 0, "posix_openpt failed");
    require(::grantpt(master) == 0 && ::unlockpt(master) == 0, "grantpt/unlockpt failed");
    char slave_name[128]{};
    require(::ptsname_r(master, slave_name, sizeof(slave_name)) == 0, "ptsname_r failed");

    const int slave = ::open(slave_name, O_RDWR | O_NOCTTY);
    require(slave >= 0, "open slave failed");
    termios tio{};
    require(::tcgetattr(slave, &tio) == 0, "tcgetattr failed");
    ::cfmakeraw(&tio);
    require(::tcsetattr(slave, TCSANOW, &tio) == 0, "tcsetattr failed");

    const int flags = ::fcntl(master, F_GETFL, 0);
    ::fcntl(master, F_SETFL, flags | O_NONBLOCK);

    std::atomic<bool> done{false};
    std::atomic<bool> inject_malformed{false};
    std::atomic<bool> malformed_sent{false};

    std::thread mock_board([&] {
        std::vector<uint8_t> buf;
        uint8_t chunk[256];
        while (!done.load())
        {
            if (inject_malformed.load() && !malformed_sent.exchange(true))
            {
                // 1. Oversized len = 2000 (> PROT_DATA_LEN=506) with valid crc_head
                std::vector<uint8_t> oversized = make_frame(MODE_MOTOR_STATE, {QUERY_MODE_FAULT_POS_VEL_TQE}, true, 2000, true);
                write_all(master, oversized);

                // 2. Undersized lengths len = 0, 1, 2 with valid crc_head
                write_all(master, make_frame(MODE_MOTOR_STATE, {}, false));
                write_all(master, make_frame(MODE_MOTOR_STATE, {0x01}, false));
                write_all(master, make_frame(MODE_MOTOR_STATE, {0x01, 0x02}, false));

                // 3. MODE_MOTOR_STATE with len == 3 (used to unsigned-underflow len - 1 - 3!)
                write_all(master, make_frame(MODE_MOTOR_STATE, {}, true));

                // 4. Truncated/short frame (valid header claiming len=30, only 4 bytes sent)
                auto trunc = make_frame(MODE_MOTOR_STATE, std::vector<uint8_t>(27, 0), true);
                trunc.resize(10);
                write_all(master, trunc);
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
            }

            const ssize_t n = ::read(master, chunk, sizeof(chunk));
            if (n > 0)
            {
                buf.insert(buf.end(), chunk, chunk + n);
            }
            while (buf.size() >= 6)
            {
                if (buf[0] != PROT_HEAD)
                {
                    buf.erase(buf.begin());
                    continue;
                }
                const uint8_t cmd = buf[1];
                const uint16_t len = static_cast<uint16_t>(buf[2] | (buf[3] << 8));
                if (buf.size() < 6u + len)
                {
                    break;
                }
                buf.erase(buf.begin(), buf.begin() + 6 + len);

                if (cmd == MODE_COMM_VERSION)
                {
                    write_all(master, make_frame(cmd, {3, 0, 6, 0})); // v6.0.3
                }
                else if (cmd == MODE_COMM_INIT || cmd == MODE_CACHE_NUM)
                {
                    write_all(master, make_frame(cmd, {1}));
                }
                else if (cmd == MODE_MOTOR_VERSION)
                {
                    // Distinct versions: motor 1 = v6.1.2 (patch=2,minor=1,major=6), motor 2 = v6.3.4
                    write_all(master, make_frame(cmd, {1, 2, 1, 6, 2, 4, 3, 6}));
                }
                else if (cmd == MODE_MOTOR_MODEL)
                {
                    // Motor 1 normal len=5, Motor 2 corrupted len=255 (>20, must clamp to 20!)
                    std::vector<uint8_t> body;
                    auto push_model = [&](uint8_t id, uint8_t mlen, const char* tag) {
                        body.push_back(id);
                        body.push_back(mlen);
                        for (int i = 0; i < 20; ++i)
                        {
                            body.push_back(static_cast<uint8_t>(tag[i % std::strlen(tag)]));
                        }
                    };
                    push_model(1, 5, "M1234");
                    push_model(2, 255, "OVERLONG_MODEL_NAME_");
                    write_all(master, make_frame(cmd, body));
                }
                else if (cmd == MODE_MOTOR_STATE)
                {
                    // Return two valid motor state entries (ID 1 pos=1000, ID 2 pos=-1000)
                    std::vector<uint8_t> body{QUERY_MODE_FAULT_POS_VEL_TQE};
                    auto push_state = [&](uint8_t id, int16_t pos) {
                        body.push_back(id);
                        body.push_back(0); // fault
                        body.push_back(0); // mode
                        body.push_back(static_cast<uint8_t>(pos & 0xFF));
                        body.push_back(static_cast<uint8_t>((pos >> 8) & 0xFF));
                        body.push_back(0);
                        body.push_back(0);
                        body.push_back(0);
                        body.push_back(0);
                    };
                    push_state(1, 1000);
                    push_state(2, -1000);
                    write_all(master, make_frame(cmd, body));
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });

    try
    {
        CanPort port(1, {{1, "m1"}, {2, "m2"}}, slave_name);

        motor_state_t s1{}, s2{};
        require(port.get_motor_state(1, s1) && port.get_motor_state(2, s2), "missing motor states");

        // Verify per-motor firmware version indexing fix (motor_version[i] not motor_version->...)
        require(s1.fw_version.major == 6 && s1.fw_version.minor == 1 && s1.fw_version.patch == 2,
                "motor 1 fw_version mismatch");
        require(s2.fw_version.major == 6 && s2.fw_version.minor == 3 && s2.fw_version.patch == 4,
                "motor 2 fw_version mismatch (motor_version[i] bug!)");

        // Verify model length clamping (<= 20)
        require(s1.model == "M1234", "motor 1 model mismatch");
        require(s2.model.size() == 20, "motor 2 model length not clamped to 20");

        // Inject oversized, undersized, underflow, and truncated frames
        const uint32_t prev_num1 = s1.num;
        inject_malformed.store(true);
        while (!malformed_sent.load())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(250));

        // Verify CanPort recovers cleanly and parses subsequent valid frames
        bool recovered = false;
        for (int i = 0; i < 20; ++i)
        {
            port.request_motor_state();
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            port.get_motor_state(1, s1);
            port.get_motor_state(2, s2);
            if (s1.num > prev_num1 && s1.position != 999.0f && s2.position != 999.0f &&
                s1.position > 0.5f && s2.position < -0.5f)
            {
                recovered = true;
                break;
            }
        }
        require(recovered, "CanPort did not recover cleanly after malformed frames");
        std::puts("[PASS] test_canport_recv: bounds checks, underflow guards, short reads, model clamp & motor_version[i]");
    }
    catch (const std::exception& err)
    {
        done.store(true);
        mock_board.join();
        ::close(slave);
        ::close(master);
        std::fprintf(stderr, "FAILED: %s\n", err.what());
        return 1;
    }

    done.store(true);
    mock_board.join();
    ::close(slave);
    ::close(master);
    return 0;
}
