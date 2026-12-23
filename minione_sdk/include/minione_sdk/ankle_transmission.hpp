#pragma once

#include "minione_sdk/robot.hpp"

namespace minione
{
using AnkleState = std::array<JointState, 2>;
using AnkleEfforts = std::array<double, 2>;

// Both arrays are ordered by the configured pitch and roll slots. The actuator
// coordinates already include direction, zero offset and ratio compensation.
class AnkleTransmission
{
public:
    virtual ~AnkleTransmission() = default;

    virtual AnkleState joint_state(const AnkleState& actuator_state) const = 0;
    virtual AnkleEfforts actuator_efforts(const AnkleState& actuator_state,
                                          const AnkleEfforts& joint_efforts) const = 0;
};

enum class AnkleSide { Left, Right };

class ParallelAnkle final : public AnkleTransmission
{
public:
    ParallelAnkle(AnkleSide side, ParallelAnkleConfig config);
    // Inverse kinematics for offline calibration, in normalized actuator slots.
    std::array<double, 2> actuator_positions(double pitch_rad, double roll_rad) const;
    AnkleState joint_state(const AnkleState& actuator_state) const override;
    AnkleEfforts actuator_efforts(const AnkleState& actuator_state,
                                  const AnkleEfforts& joint_efforts) const override;

private:
    ParallelAnkleConfig config_;
    double pitch_sign_;
};

struct AnkleTransmissions
{
    std::unique_ptr<const AnkleTransmission> left;
    std::unique_ptr<const AnkleTransmission> right;
};

AnkleTransmissions make_ankle_transmissions(const Config& config);
} // namespace minione
