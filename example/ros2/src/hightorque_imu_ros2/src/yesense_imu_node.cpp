#include "yesense_protocol.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <serial/serial.h>
#if __has_include(<tf2/LinearMath/Quaternion.hpp>)
#include <tf2/LinearMath/Quaternion.hpp>
#else
#include <tf2/LinearMath/Quaternion.h>
#endif

namespace {

constexpr double kDegToRad = 0.017453292519943295;

std::optional<tf2::Quaternion> orientation_from(const yesense::Sample& sample) {
  if (sample.quaternion_wxyz) {
    const auto& [w, x, y, z] = *sample.quaternion_wxyz;
    tf2::Quaternion orientation(x, y, z, w);
    if (orientation.length2() > 0.0) {
      return orientation.normalized();
    }
  }
  if (sample.pitch_roll_yaw_deg) {
    const auto& [pitch, roll, yaw] = *sample.pitch_roll_yaw_deg;
    tf2::Quaternion orientation;
    orientation.setRPY(roll * kDegToRad, pitch * kDegToRad, yaw * kDegToRad);
    return orientation;
  }
  return std::nullopt;
}

class YesenseImuNode : public rclcpp::Node {
 public:
  YesenseImuNode() : Node("yesense_imu_node") {
    rcl_interfaces::msg::ParameterDescriptor startup_parameter;
    startup_parameter.read_only = true;
    const auto port = declare_parameter<std::string>("port", "", startup_parameter);
    const auto baudrate = declare_parameter<std::int64_t>("baudrate", 460800, startup_parameter);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link", startup_parameter);

    if (port.empty()) {
      throw std::invalid_argument("Set the port parameter to the IMU device, e.g. -p port:=/dev/ttyUSB0");
    }
    if (baudrate <= 0 || baudrate > std::numeric_limits<std::uint32_t>::max()) {
      throw std::invalid_argument("baudrate must be a positive 32-bit integer");
    }
    if (frame_id_.empty()) {
      throw std::invalid_argument("frame_id must not be empty");
    }

    serial_.setPort(port);
    serial_.setBaudrate(static_cast<std::uint32_t>(baudrate));
    auto timeout = serial::Timeout::simpleTimeout(0);
    serial_.setTimeout(timeout);
    serial_.open();

    publisher_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { read_serial(); });
    RCLCPP_INFO(get_logger(), "Reading Yesense IMU on %s at %u baud", port.c_str(),
                static_cast<unsigned>(baudrate));
  }

 private:
  void read_serial() {
    const auto available = std::min(serial_.available(), buffer_.size());
    if (available == 0) {
      return;
    }
    const auto count = serial_.read(buffer_.data(), available);
    const auto stamp = now();
    for (const auto& sample : decoder_.consume(buffer_.data(), count)) {
      publish_sample(sample, stamp);
    }
  }

  void publish_sample(const yesense::Sample& sample, const rclcpp::Time& stamp) {
    sensor_msgs::msg::Imu message;
    message.header.stamp = stamp;
    message.header.frame_id = frame_id_;

    if (const auto orientation = orientation_from(sample)) {
      message.orientation.x = orientation->x();
      message.orientation.y = orientation->y();
      message.orientation.z = orientation->z();
      message.orientation.w = orientation->w();
    } else {
      message.orientation.w = 1.0;
      message.orientation_covariance[0] = -1.0;
    }
    if (sample.angular_velocity_deg) {
      const auto& [x, y, z] = *sample.angular_velocity_deg;
      message.angular_velocity.x = x * kDegToRad;
      message.angular_velocity.y = y * kDegToRad;
      message.angular_velocity.z = z * kDegToRad;
    } else {
      message.angular_velocity_covariance[0] = -1.0;
    }
    if (sample.acceleration) {
      const auto& [x, y, z] = *sample.acceleration;
      message.linear_acceleration.x = x;
      message.linear_acceleration.y = y;
      message.linear_acceleration.z = z;
    } else {
      message.linear_acceleration_covariance[0] = -1.0;
    }
    publisher_->publish(message);
  }

  serial::Serial serial_;
  yesense::FrameDecoder decoder_;
  std::array<std::uint8_t, 4096> buffer_{};
  std::string frame_id_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<YesenseImuNode>());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("yesense_imu_node"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
