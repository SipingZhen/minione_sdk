#ifndef HIGHTORQUE_IMU_ROS2_YESENSE_PROTOCOL_HPP
#define HIGHTORQUE_IMU_ROS2_YESENSE_PROTOCOL_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace yesense {

struct Sample {
  std::optional<std::array<double, 3>> acceleration;
  std::optional<std::array<double, 3>> angular_velocity_deg;
  std::optional<std::array<double, 3>> pitch_roll_yaw_deg;
  std::optional<std::array<double, 4>> quaternion_wxyz;
  std::uint16_t sequence = 0;
};

class FrameDecoder {
 public:
  std::vector<Sample> consume(const std::uint8_t* data, std::size_t size);
  void reset() { pending_.clear(); }
  std::size_t checksum_errors() const { return checksum_errors_; }

 private:
  std::vector<std::uint8_t> pending_;
  std::size_t checksum_errors_ = 0;
};

}  // namespace yesense

#endif
