#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;

double number(const char* text)
{
    std::size_t consumed = 0;
    const double value = std::stod(text, &consumed);
    if (text[consumed] != '\0' || !std::isfinite(value))
    {
        throw std::invalid_argument("expected finite numeric arguments");
    }
    return value;
}
}

int main(int argc, char** argv)
{
    if (argc < 4 || argc > 6)
    {
        std::fprintf(stderr, "Usage: %s forward lateral yaw [seconds [topic-prefix]]\n", argv[0]);
        return 2;
    }

    try
    {
        gz::msgs::Twist command;
        command.mutable_linear()->set_x(number(argv[1]));
        command.mutable_linear()->set_y(number(argv[2]));
        command.mutable_angular()->set_z(number(argv[3]));
        const double duration = argc >= 5 ? number(argv[4]) : 3.0;
        if (duration <= 0 || duration > 3600)
        {
            throw std::invalid_argument("duration must be between 0 and 3600 seconds");
        }

        const std::string prefix = argc == 6 ? argv[5] : "/minione";
        gz::transport::Node node;
        auto publisher = node.Advertise<gz::msgs::Twist>(prefix + "/cmd_vel");
        const auto discovery_deadline = Clock::now() + 2s;
        while (publisher && !publisher.HasConnections() && Clock::now() < discovery_deadline)
        {
            std::this_thread::sleep_for(20ms);
        }
        if (!publisher || !publisher.HasConnections())
        {
            throw std::runtime_error("no Gazebo simulator is subscribed to " + prefix + "/cmd_vel");
        }

        std::signal(SIGINT, [](int) { interrupted = 1; });
        std::signal(SIGTERM, [](int) { interrupted = 1; });
        const auto end = Clock::now() + std::chrono::duration<double>(duration);
        while (!interrupted && Clock::now() < end)
        {
            publisher.Publish(command);
            std::this_thread::sleep_for(20ms);
        }
        publisher.Publish(gz::msgs::Twist{});
        std::this_thread::sleep_for(30ms);
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "minione_sim_cmd: %s\n", error.what());
        return 1;
    }
    return 0;
}
