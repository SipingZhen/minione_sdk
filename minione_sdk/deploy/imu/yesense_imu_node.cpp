#include "yesense_protocol.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <geometry_msgs/msg/vector3_stamped.hpp>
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

std::string resolve_imu_port(const std::string& requested) {
  if (requested != "auto") {
    return requested;
  }
  const std::filesystem::path by_id("/dev/serial/by-id");
  std::error_code ec;
  if (!std::filesystem::is_directory(by_id, ec)) {
    throw std::runtime_error("Cannot auto-detect Yesense IMU: /dev/serial/by-id is unavailable");
  }
  constexpr std::string_view prefix = "usb-Silicon_Labs_CP2102N_";
  std::vector<std::string> matches;
  for (const auto& entry : std::filesystem::directory_iterator(by_id, ec)) {
    const auto name = entry.path().filename().string();
    if (name.rfind(prefix, 0) == 0 && name.find("-port") != std::string::npos) {
      matches.push_back(entry.path().string());
    }
  }
  if (matches.size() != 1) {
    throw std::runtime_error("Expected 1 CP2102N IMU device in /dev/serial/by-id, found " +
                             std::to_string(matches.size()));
  }
  return matches.front();
}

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
    requested_port_ = declare_parameter<std::string>("port", "", startup_parameter);
    const auto baudrate = declare_parameter<std::int64_t>("baudrate", 460800, startup_parameter);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link", startup_parameter);
    mount_ = mount_rotation(declare_parameter<std::string>("mount_rpy_deg", "0,0,0", startup_parameter));
    const bool monitor = declare_parameter<bool>("monitor", false, startup_parameter);
    auto_reconnect_ = declare_parameter<bool>("auto_reconnect", true, startup_parameter);
    const auto reconnect_ms = declare_parameter<std::int64_t>("reconnect_period_ms", 1000, startup_parameter);

    if (requested_port_.empty()) {
      throw std::invalid_argument("Set the port parameter to the IMU device, e.g. -p port:=/dev/ttyUSB0 or auto");
    }
    if (baudrate <= 0 || baudrate > std::numeric_limits<std::uint32_t>::max()) {
      throw std::invalid_argument("baudrate must be a positive 32-bit integer");
    }
    if (frame_id_.empty()) {
      throw std::invalid_argument("frame_id must not be empty");
    }
    if (reconnect_ms <= 0) {
      throw std::invalid_argument("reconnect_period_ms must be positive");
    }
    baudrate_ = static_cast<std::uint32_t>(baudrate);
    reconnect_period_ = std::chrono::milliseconds(reconnect_ms);

    publisher_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS());
    euler_publisher_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("imu/euler_deg", rclcpp::SensorDataQoS());

    if (!try_open_serial() && !auto_reconnect_) {
      throw std::runtime_error("Failed to open Yesense IMU port: " + requested_port_);
    }

    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { read_serial(); });
    if (monitor) {
      window_start_ = Clock::now();
      monitor_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { report(); });
    }
  }

 private:
  bool try_open_serial() {
    last_open_attempt_ = Clock::now();
    try {
      const auto resolved = resolve_imu_port(requested_port_);
      if (serial_.isOpen()) {
        serial_.close();
      }
      serial_.setPort(resolved);
      serial_.setBaudrate(baudrate_);
      auto timeout = serial::Timeout::simpleTimeout(0);
      serial_.setTimeout(timeout);
      serial_.open();
      active_port_ = resolved;
      decoder_.reset();
      sequence_.reset();
      last_rx_ = Clock::now();
      RCLCPP_INFO(get_logger(), "Reading Yesense IMU on %s at %u baud", active_port_.c_str(), baudrate_);
      return true;
    } catch (const std::exception& error) {
      if (auto_reconnect_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Waiting for Yesense IMU (%s): %s. Retrying every %lld ms.",
                             requested_port_.c_str(), error.what(),
                             static_cast<long long>(reconnect_period_.count()));
      } else {
        RCLCPP_ERROR(get_logger(), "Failed to open Yesense IMU (%s): %s",
                     requested_port_.c_str(), error.what());
      }
      return false;
    }
  }

  void handle_disconnect(const char* reason) {
    RCLCPP_WARN(get_logger(), "Yesense IMU disconnected on %s: %s",
                active_port_.empty() ? requested_port_.c_str() : active_port_.c_str(), reason);
    try {
      if (serial_.isOpen()) {
        serial_.close();
      }
    } catch (const std::exception&) {
    }
    decoder_.reset();
    sequence_.reset();
    last_open_attempt_ = Clock::now();
    if (!auto_reconnect_) {
      throw std::runtime_error(std::string("Yesense IMU disconnected: ") + reason);
    }
  }

  void report() {
    const auto time = Clock::now();
    const double seconds = std::chrono::duration<double>(time - window_start_).count();
    window_start_ = time;
    const double hz = complete_ / seconds;
    complete_ = 0;
    if (!serial_.isOpen()) {
      RCLCPP_WARN(get_logger(), "IMU serial port disconnected (%s). Waiting to reconnect...",
                  requested_port_.c_str());
      return;
    }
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
    const auto now_steady = Clock::now();
    if (!serial_.isOpen()) {
      if (now_steady - last_open_attempt_ >= reconnect_period_) {
        try_open_serial();
      }
      return;
    }
    try {
      const auto available = std::min(serial_.available(), buffer_.size());
      if (available == 0) {
        if (auto_reconnect_ && now_steady - last_rx_ > std::chrono::milliseconds(500)) {
          std::error_code ec;
          if (!std::filesystem::exists(active_port_, ec)) {
            handle_disconnect("serial device disappeared");
          }
        }
        return;
      }
      const auto count = serial_.read(buffer_.data(), available);
      if (count == 0) {
        return;
      }
      last_rx_ = now_steady;
      const auto stamp = now();
      for (const auto& sample : decoder_.consume(buffer_.data(), count)) {
        publish_sample(sample, stamp);
      }
    } catch (const std::exception& error) {
      handle_disconnect(error.what());
    }
  }

  void publish_sample(const yesense::Sample& sample, const rclcpp::Time& stamp) {
    sensor_msgs::msg::Imu message;
    message.header.stamp = stamp;
    message.header.frame_id = frame_id_;

    std::optional<tf2::Quaternion> mounted_orientation;
    if (const auto sensor = orientation_from(sample)) {
      // q_world_base = q_world_sensor * inverse(q_base_sensor).
      mounted_orientation = *sensor * mount_.inverse();
      message.orientation.x = mounted_orientation->x();
      message.orientation.y = mounted_orientation->y();
      message.orientation.z = mounted_orientation->z();
      message.orientation.w = mounted_orientation->w();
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
    if (mounted_orientation) {
      double roll, pitch, yaw;
      tf2::Matrix3x3(*mounted_orientation).getRPY(roll, pitch, yaw);
      geometry_msgs::msg::Vector3Stamped euler;
      euler.header = message.header;
      euler.vector.x = roll / kDegToRad;
      euler.vector.y = pitch / kDegToRad;
      euler.vector.z = yaw / kDegToRad;
      euler_publisher_->publish(euler);
    }
  }

  serial::Serial serial_;
  yesense::FrameDecoder decoder_;
  std::array<std::uint8_t, 4096> buffer_{};
  std::string requested_port_;
  std::string active_port_;
  std::uint32_t baudrate_ = 460800;
  std::string frame_id_;
  tf2::Quaternion mount_;
  bool auto_reconnect_ = true;
  std::chrono::milliseconds reconnect_period_{1000};
  std::optional<std::uint16_t> sequence_;
  std::optional<sensor_msgs::msg::Imu> latest_;
  std::size_t complete_ = 0;
  std::size_t sequence_breaks_ = 0;
  Clock::time_point window_start_, last_complete_, last_open_attempt_, last_rx_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr euler_publisher_;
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
