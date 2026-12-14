#include "minione_sdk/onnx_policy.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace minione
{
namespace
{
void check_tensor(const Ort::TypeInfo& info, std::size_t count, const char* label)
{
    if (info.GetONNXType() == ONNX_TYPE_TENSOR)
    {
        const auto tensor = info.GetTensorTypeAndShapeInfo();
        const auto shape = tensor.GetShape();
        if (tensor.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT &&
            shape.size() == 2 && (shape[0] == 1 || shape[0] == -1) &&
            shape[1] == static_cast<int64_t>(count))
        {
            return;
        }
    }
    throw std::runtime_error(std::string("locomotion ONNX ") + label + " must be float [1, " +
                             std::to_string(count) + "]");
}

Ort::SessionOptions session_options()
{
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    return options;
}
}

struct OnnxLocomotionModel::Impl
{
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "minione_locomotion"};
    Ort::Session session;
    Ort::MemoryInfo memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::string input_name;
    std::string output_name;

    PolicyConfig parameters;
    std::string frame = "base_link";

    Impl(const std::string& path, const PolicyConfig& config, bool legacy)
        : session(env, std::filesystem::path(path).c_str(), session_options())
    {
        if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        {
            throw std::runtime_error("locomotion ONNX must have one input and one output");
        }
        check_tensor(session.GetInputTypeInfo(0), LocomotionObservation{}.size(), "input");
        check_tensor(session.GetOutputTypeInfo(0), kNumJoints, "output");
        Ort::AllocatorWithDefaultOptions allocator;
        input_name = session.GetInputNameAllocated(0, allocator).get();
        output_name = session.GetOutputNameAllocated(0, allocator).get();

        const auto metadata = session.GetModelMetadata();
        parameters = config;
        // Older recordings used the saved YAML, with optional model joint order validation.
        if (legacy && !metadata.LookupCustomMetadataMapAllocated("joint_names", allocator)) return;
        if (auto value = metadata.LookupCustomMetadataMapAllocated("imu_frame", allocator))
        {
            frame = value.get();
            if (frame != "base_link" && frame != "waist_yaw_link")
                throw std::invalid_argument("unsupported ONNX imu_frame: " + frame);
        }

        auto entries = [&](const char* key, auto consume) {
            auto value = metadata.LookupCustomMetadataMapAllocated(key, allocator);
            const std::string prefix = std::string("ONNX metadata ") + key;
            if (!value) throw std::invalid_argument(prefix + " is required");
            std::string text(value.get());
            if (std::count(text.begin(), text.end(), ',') != kNumJoints - 1)
                throw std::invalid_argument(prefix + " requires 21 entries");
            std::istringstream stream(text);
            for (auto& joint : parameters)
            {
                std::string token;
                std::getline(stream, token, ',');
                const auto start = token.find_first_not_of(" \t\r\n");
                if (start == std::string::npos)
                    throw std::invalid_argument(prefix + " empty entry at " + joint.name);
                consume(joint, token.substr(start, token.find_last_not_of(" \t\r\n") - start + 1));
            }
        };
        entries("joint_names", [](PolicyJoint& joint, const std::string& name) {
            if (joint.name != name)
                throw std::invalid_argument("ONNX joint_names mismatch at " + joint.name + " vs " + name);
        });
        if (legacy) return;
        auto numbers = [&](const char* key, double PolicyJoint::*field, bool gain = false) {
            entries(key, [&](PolicyJoint& joint, const std::string& token) {
                std::istringstream stream(token);
                stream.imbue(std::locale::classic());
                double value;
                if (!(stream >> value) || !stream.eof() || !std::isfinite(value) || (gain && value < 0))
                    throw std::invalid_argument(std::string("invalid ONNX ") + key + " at " + joint.name);
                if (joint.*field != value)
                    std::cerr << "Minione " << joint.name << " " << key << " YAML=" << joint.*field
                              << ", using ONNX=" << value << '\n';
                joint.*field = value;
            });
        };
        numbers("default_joint_pos", &PolicyJoint::default_joint_pos);
        numbers("action_scale", &PolicyJoint::action_scale);
        numbers("joint_stiffness", &PolicyJoint::kp, true);
        numbers("joint_damping", &PolicyJoint::kd, true);
        std::clog << "Minione ONNX: 21 joints, default_joint_pos, action_scale, Kp/Kd from model, imu_frame="
                  << frame << '\n';
    }
};

OnnxLocomotionModel::OnnxLocomotionModel(const std::string& model_path, const PolicyConfig& policy_config,
                                         bool legacy_yaml_replay)
    : impl_(std::make_unique<Impl>(model_path, policy_config, legacy_yaml_replay)) {}

const PolicyConfig& OnnxLocomotionModel::config() const { return impl_->parameters; }
const std::string& OnnxLocomotionModel::imu_frame() const { return impl_->frame; }

OnnxLocomotionModel::~OnnxLocomotionModel() = default;

JointValues OnnxLocomotionModel::infer(const LocomotionObservation& observation)
{
    auto input_data = observation;
    const std::array<int64_t, 2> shape{1, static_cast<int64_t>(input_data.size())};
    auto input = Ort::Value::CreateTensor<float>(impl_->memory, input_data.data(), input_data.size(),
                                                shape.data(), shape.size());
    const char* input_name = impl_->input_name.c_str();
    const char* output_name = impl_->output_name.c_str();
    const auto output = impl_->session.Run(Ort::RunOptions{nullptr}, &input_name, &input, 1, &output_name, 1);
    check_tensor(output.front().GetTypeInfo(), kNumJoints, "result");
    const auto* values = output.front().GetTensorData<float>();
    JointValues actions;
    std::copy_n(values, actions.size(), actions.begin());
    return actions;
}
} // namespace minione
