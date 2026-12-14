#pragma once

#include "minione_sdk/policy.hpp"

namespace minione
{
class OnnxLocomotionModel
{
public:
    OnnxLocomotionModel(const std::string& model_path, const PolicyConfig& policy_config,
                        bool legacy_yaml_replay = false);
    const PolicyConfig& config() const;
    // Missing frame metadata denotes the original base_link policy.
    const std::string& imu_frame() const;
    ~OnnxLocomotionModel();

    JointValues infer(const LocomotionObservation& observation);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace minione
