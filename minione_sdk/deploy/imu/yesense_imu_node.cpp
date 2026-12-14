#include "yesense_protocol.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <serial/serial.h>
#if __has_include(<tf2/LinearMath/Quaternion.hpp>)
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#else
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#endif

namespace {

constexpr double kDegToRad = 0.017453292519943295;
using Clock = std::chrono::steady_clock;

// Fixed sensor orientation in the output frame. R = Rz(yaw) Ry(pitch) Rx(roll).
tf2::Quaternion mount_rotation(const std::string& text) {
  std::istringstream input(text);
  double roll, pitch, yaw;
  char comma1, comma2, extra;
  if (!(input >> roll >> comma1 >> pitch >> comma2 >> yaw) ||
      comma1 != ',' || comma2 != ',' || (input >> extra) ||
      !std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
    throw std::invalid_argument("mount_rpy_deg requires roll,pitch,yaw in degrees");
  }
  tf2::Quaternion rotation;
  rotation.setRPY(roll * kDegToRad, pitch * kDegToRad, yaw * kDegToRad);
  return rotation;
}

std::optional<tf2::Quaternion> orientation_from(const yesense::Sample& sample) {
  if (sample.quaternion_wxyz) {
    const auto& [w, x, y, z] = *sample.quaternion_wxyz;
    tf2::Quaternion orientation(x, y, z, w);
    if (orientation.length2() >= 0.25) {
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
    mount_ = mount_rotation(declare_parameter<std::string>("mount_rpy_deg", "0,0,0", startup_parameter));
    const bool monitor = declare_parameter<bool>("monitor", false, startup_parameter);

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
    if (monitor) {
      window_start_ = Clock::now();
      monitor_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { report(); });
    }
    RCLCPP_INFO(get_logger(), "Reading Yesense IMU on %s at %u baud", port.c_str(),
                static_cast<unsigned>(baudrate));
  }

 private:
  void report() {
    const auto time = Clock::now();
    const double seconds = std::chrono::duration<double>(time - window_start_).count();
    window_start_ = time;
    const double hz = complete_ / seconds;
    complete_ = 0;
    if (!latest_ || time - last_complete_ > std::chrono::milliseconds(150)) {
      RCLCPP_WARN(get_logger(), "No fresh orientation + gyro. Check port, baud and IMU output. "
                  "Checksum errors=%zu", decoder_.checksum_errors());
      return;
    }
    const auto& q = latest_->orientation;
    const auto& g = latest_->angular_velocity;
    const auto& a = latest_->linear_acceleration;
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
    RCLCPP_INFO(get_logger(),
        "%s %.1f Hz | RPY(deg) %+.2f %+.2f %+.2f | gyro(rad/s) %+.4f %+.4f %+.4f | "
        "acc(m/s^2) %s | seq_breaks=%zu checksum_errors=%zu",
        frame_id_.c_str(), hz, roll / kDegToRad, pitch / kDegToRad, yaw / kDegToRad,
        g.x, g.y, g.z, latest_->linear_acceleration_covariance[0] < 0 ? "N/A" :
        (std::to_string(a.x) + " " + std::to_string(a.y) + " " + std::to_string(a.z)).c_str(),
        sequence_breaks_, decoder_.checksum_errors());
  }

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

    if (const auto sensor = orientation_from(sample)) {
      // q_world_base = q_world_sensor * inverse(q_base_sensor).
      const auto orientation = *sensor * mount_.inverse();
      message.orientation.x = orientation.x();
      message.orientation.y = orientation.y();
      message.orientation.z = orientation.z();
      message.orientation.w = orientation.w();
    } else {
      message.orientation.w = 1.0;
      message.orientation_covariance[0] = -1.0;
    }
    if (sample.angular_velocity_deg) {
      const auto& [x, y, z] = *sample.angular_velocity_deg;
      const auto gyro = tf2::quatRotate(mount_, tf2::Vector3(x, y, z));
      message.angular_velocity.x = gyro.x() * kDegToRad;
      message.angular_velocity.y = gyro.y() * kDegToRad;
      message.angular_velocity.z = gyro.z() * kDegToRad;
    } else {
      message.angular_velocity_covariance[0] = -1.0;
    }
    if (sample.acceleration) {
      const auto& [x, y, z] = *sample.acceleration;
      const auto accel = tf2::quatRotate(mount_, tf2::Vector3(x, y, z));
      message.linear_acceleration.x = accel.x();
      message.linear_acceleration.y = accel.y();
      message.linear_acceleration.z = accel.z();
    } else {
      message.linear_acceleration_covariance[0] = -1.0;
    }
    if (monitor_timer_) {
      if (sequence_ && sample.sequence != static_cast<std::uint16_t>(*sequence_ + 1)) {
        ++sequence_breaks_;
      }
      sequence_ = sample.sequence;
      if (message.orientation_covariance[0] >= 0 && message.angular_velocity_covariance[0] >= 0) {
        ++complete_;
        latest_ = message;
        last_complete_ = Clock::now();
      }
    }
    publisher_->publish(message);
  }

  serial::Serial serial_;
  yesense::FrameDecoder decoder_;
  std::array<std::uint8_t, 4096> buffer_{};
  std::string frame_id_;
  tf2::Quaternion mount_;
  std::optional<std::uint16_t> sequence_;
  std::optional<sensor_msgs::msg::Imu> latest_;
  std::size_t complete_ = 0;
  std::size_t sequence_breaks_ = 0;
  Clock::time_point window_start_, last_complete_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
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
