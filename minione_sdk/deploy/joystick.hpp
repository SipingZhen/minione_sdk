#pragma once

#include "minione_sdk/stages.hpp"
#include <array>
#include <bitset>
#include <chrono>
#include <linux/joystick.h>
#include <string>

namespace minione
{
struct JoystickSample
{
    static constexpr unsigned kModifier = 4; // LB
    static constexpr unsigned kStand = 6;    // Back
    static constexpr unsigned kPolicy = 2;   // X
    static constexpr unsigned kStart = 7;
    static constexpr unsigned kHome = 8;

    std::array<double, 3> velocity{};
    std::bitset<14> pressed;
    std::bitset<14> with_modifier;
    bool connected = false;

    Request request(bool active) const
    {
        if (pressed[kHome]) return Request::Stop;
        // Start while controlling must drop ALL output, never start another trajectory.
        if (pressed[kStart]) return active ? Request::Stop : Request::Toggle;
        if (pressed[11]) return Request::Back;
        if (with_modifier[kStand]) return Request::Switch;
        if (with_modifier[kPolicy]) return Request::Policy;
        return Request::None;
    }
};

class Joystick
{
public:
    explicit Joystick(std::string device);
    ~Joystick();

    Joystick(const Joystick&) = delete;
    Joystick& operator=(const Joystick&) = delete;

    JoystickSample poll();
    bool owns_velocity() const { return connected_once_; }
    void require_center() { centered_ = false; pressed_at_.fill(std::nullopt); }

private:
    using Clock = std::chrono::steady_clock;

    void connect();
    void disconnect();
    void log_axis_button(const js_event& event);

    const std::string device_;
    int fd_ = -1;
    Clock::time_point next_open_ = Clock::time_point::min();
    std::array<double, 2> axes_{}; // forward, yaw
    std::bitset<2> received_axes_;
    std::bitset<256> down_;
    // Valid only for observed button-down edges, never Linux JS_EVENT_INIT snapshots.
    std::array<std::optional<uint32_t>, 14> pressed_at_{};
    std::array<__u16, KEY_MAX - BTN_MISC + 1> button_map_{};
    std::array<__u8, ABS_CNT> axis_map_{};
    std::array<int, ABS_CNT> axis_buttons_{};
    bool connected_once_ = false;
    bool centered_ = false;
};
} // namespace minione
