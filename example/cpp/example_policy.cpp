#include "minione_sdk/policy.hpp"

#include <cstdio>
#include <exception>

using namespace minione;

int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::fprintf(stderr, "Usage: %s <minione.yaml>\n", argv[0]);
        return 2;
    }

    try
    {
        const auto config = load_config(argv[1]);
        const int waist_index = config.getJointsIndex("waist_yaw_joint");
        if (waist_index < 0)
        {
            std::fprintf(stderr, "The configuration has no waist_yaw_joint\n");
            return 1;
        }

        PolicyConfig policy_config{};
        std::size_t waist_action = 0;
        for (std::size_t i = 0; i < policy_config.size(); ++i)
        {
            // The model may use a different order from the SDK.
            const auto sdk_index = policy_config.size() - 1 - i;
            policy_config[i].name = config.joints[sdk_index].name;
            if (sdk_index == static_cast<std::size_t>(waist_index))
            {
                waist_action = i;
            }
        }
        policy_config[waist_action].action_scale = 0.2;
        policy_config[waist_action].kp = 4.0;
        policy_config[waist_action].kd = 0.5;
        LocomotionPolicy policy(config, policy_config);

        // Simulate feedback and a single inference output.
        RobotHardwareStatus status{};
        for (auto& state : status.motor_data)
        {
            state.valid = true;
        }
        status.motor_data[waist_index].pos = 0.05;
        status.motor_data[waist_index].vel = 0.2;
        const auto motorcmd = policy.step(status, {}, [waist_action](const LocomotionObservation& observation) {
            std::printf("Offline locomotion: %zu inputs, waist q_offset=%.3f rad, dq=%.3f rad/s\n",
                        observation.size(), observation[8 + waist_action],
                        observation[8 + kNumJoints + waist_action]);
            JointValues actions{};
            actions[waist_action] = 0.5;
            return actions;
        });
        JointState measured;
        measured.valid = true;
        measured.position_rad = status.motor_data[waist_index].pos;
        measured.velocity_rad_s = status.motor_data[waist_index].vel;
        const double torque = compute_joint_torque(motorcmd[waist_index], measured, 1.0);

        std::printf("Waist target: %.3f rad, PD torque: %.3f N.m\n", motorcmd[waist_index].pos, torque);
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "example_policy: %s\n", error.what());
        return 1;
    }
}
