#include "joystick.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <utility>

namespace minione
{
namespace
{
constexpr int kForwardAxis = 1;
constexpr int kYawAxis = 3;
constexpr int kDeadzone = 100;

const char* button_name(unsigned code)
{
    switch (code)
    {
        case BTN_A: return "A";
        case BTN_B: return "B";
        case BTN_X: return "X";
        case BTN_Y: return "Y";
        case BTN_TL: return "LB";
        case BTN_TR: return "RB";
        case BTN_TL2: return "LT";
        case BTN_TR2: return "RT";
        case BTN_SELECT: return "Back";
        case BTN_START: return "Start";
        case BTN_MODE: return "Home";
        case BTN_THUMBL: return "L3";
        case BTN_THUMBR: return "R3";
        case BTN_DPAD_UP: return "D-pad Up";
        case BTN_DPAD_DOWN: return "D-pad Down";
        case BTN_DPAD_LEFT: return "D-pad Left";
        case BTN_DPAD_RIGHT: return "D-pad Right";
        default: return "Button";
    }
}

double axis_value(int raw)
{
    // Linux joydev reports down and right as positive. The policy uses forward and left.
    const double magnitude = std::clamp((std::abs(raw) - kDeadzone) / (32767.0 - kDeadzone), 0.0, 1.0);
    return raw > 0 ? -magnitude : magnitude;
}
} // namespace

Joystick::Joystick(std::string device) : device_(std::move(device)) {}

Joystick::~Joystick()
{
    disconnect();
}

void Joystick::connect()
{
    if (device_.empty() || Clock::now() < next_open_)
    {
        return;
    }
    next_open_ = Clock::now() + std::chrono::seconds(1);
    fd_ = open(device_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    unsigned char axes = 0;
    if (fd_ >= 0 && (ioctl(fd_, JSIOCGAXES, &axes) < 0 || axes <= kYawAxis))
    {
        disconnect();
    }
    if (fd_ >= 0)
    {
        if (ioctl(fd_, JSIOCGBTNMAP, button_map_.data()) < 0) button_map_.fill(0);
        if (ioctl(fd_, JSIOCGAXMAP, axis_map_.data()) < 0) axis_map_.fill(0);
        axis_buttons_.fill(0);
    }
    connected_once_ |= fd_ >= 0;
}

void Joystick::log_axis_button(const js_event& event)
{
    // Xbox joydev exposes the D-pad and triggers as axes. Ignore both sticks.
    const auto index = event.number;
    if (index >= axis_map_.size()) return;
    auto& previous = axis_buttons_[index];
    int value = (event.value > 0) - (event.value < 0);
    const char* name;
    switch (axis_map_[index])
    {
        case ABS_HAT0X: name = value < 0 ? "D-pad Left" : "D-pad Right"; break;
        case ABS_HAT0Y: name = value < 0 ? "D-pad Up" : "D-pad Down"; break;
        case ABS_Z:
        case ABS_RZ:
            if (axis_map_[3] != ABS_RX || axis_map_[4] != ABS_RY ||
                axis_map_[2] != ABS_Z || axis_map_[5] != ABS_RZ) return;
            name = axis_map_[index] == ABS_Z ? "LT" : "RT";
            value = event.value > (previous ? -8000 : 0);
            break;
        default: return;
    }
    if (!(event.type & JS_EVENT_INIT) && value && value != previous)
        std::fprintf(stderr, "[手柄] 按下 %s (axis %u)\n", name, unsigned(index));
    previous = value;
}

void Joystick::disconnect()
{
    if (fd_ >= 0)
    {
        close(fd_);
        fd_ = -1;
    }
    received_axes_.reset();
    down_.reset();
    pressed_at_.fill(std::nullopt);
    require_center();
}

JoystickSample Joystick::poll()
{
    if (fd_ < 0)
    {
        connect();
    }
    if (fd_ < 0)
    {
        return {};
    }

    JoystickSample sample;
    for (int i = 0; i < 256; ++i)
    {
        js_event event{};
        const auto bytes = read(fd_, &event, sizeof(event));
        if (bytes < 0 && errno == EINTR)
        {
            continue;
        }
        if (bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            centered_ |= received_axes_.all() && axes_[0] == 0.0 && axes_[1] == 0.0;
            if (centered_)
            {
                sample.velocity = {axes_[0], 0.0, axes_[1]};
            }
            sample.connected = true;
            return sample;
        }
        if (bytes != sizeof(event))
        {
            disconnect();
            return {};
        }
        const auto type = event.type & ~JS_EVENT_INIT;
        const auto index = event.number;
        if (type == JS_EVENT_AXIS) log_axis_button(event);
        if (type == JS_EVENT_AXIS && (index == kForwardAxis || index == kYawAxis))
        {
            const std::size_t slot = index == kForwardAxis ? 0 : 1;
            axes_[slot] = axis_value(event.value);
            received_axes_.set(slot);
        }
        if (type == JS_EVENT_BUTTON)
        {
            const bool down = event.value != 0;
            if (index < pressed_at_.size() && !down) pressed_at_[index].reset();
            if (!(event.type & JS_EVENT_INIT) && down && !down_.test(index))
            {
                const auto* name = button_name(button_map_[index]);
                constexpr auto modifier = JoystickSample::kModifier;
                if (down_[modifier])
                    std::fprintf(stderr, "[手柄] 按下 %s (%u)  组合 %s + %s (%u+%u)\n",
                                 name, unsigned(index), button_name(button_map_[modifier]), name,
                                 modifier, unsigned(index));
                else
                    std::fprintf(stderr, "[手柄] 按下 %s (%u)\n", name, unsigned(index));
                if (index < sample.pressed.size())
                {
                    sample.pressed.set(index);
                    pressed_at_[index] = event.time;
                    if (down_[modifier]) sample.with_modifier.set(index);
                    // Simultaneous presses can be delivered with Back/X first. Require
                    // actual overlap and never pair LB with a long-held button.
                    if (index == modifier)
                    {
                        for (const unsigned key : {JoystickSample::kStand, JoystickSample::kPolicy})
                        {
                            if (down_[key] && pressed_at_[key] && event.time - *pressed_at_[key] <= 80u)
                            {
                                sample.with_modifier.set(key);
                                std::fprintf(stderr, "[手柄] 组合 LB + %s (4+%u)\n",
                                             button_name(button_map_[key]), key);
                            }
                        }
                    }
                }
            }
            down_.set(index, down);
        }
    }
    // Any queued input is processed on the next tick. Use zero speed while behind.
    sample.connected = true;
    return sample;
}
} // namespace minione
