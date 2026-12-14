#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

// Visualization only. The IMU driver has already applied the mounting rotation.
// Preserve the sensor timestamp and never integrate acceleration into position.
class ImuOrientationTf : public rclcpp::Node {
 public:
  ImuOrientationTf() : Node("imu_orientation_tf"), broadcaster_(*this) {
    frame_ = declare_parameter<std::string>("imu_frame", "base_link");
    if (frame_ == "waist_yaw_link") {
      joints_ = create_subscription<sensor_msgs::msg::JointState>(
          "joint_states", rclcpp::SensorDataQoS().keep_last(1),
          [this](const sensor_msgs::msg::JointState& msg) {
            if (msg.header.stamp.sec < 0) return;
            const auto stamp = rclcpp::Time(msg.header.stamp);
            if (!fresh(stamp) || stamp.nanoseconds() <= waist_stamp_) return;
            for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
              if (msg.name[i] == "waist_yaw_joint" && std::isfinite(msg.position[i])) {
                // Minione URDF: base_link -> waist_yaw_link rotates about local +Z.
                base_to_waist_.setRPY(0, 0, msg.position[i]);
                waist_stamp_ = stamp.nanoseconds();
                break;
              }
            }
          });
    } else if (frame_ != "base_link") {
      throw std::invalid_argument("IMU visualization requires base_link or waist_yaw_link");
    }
    subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu/data", rclcpp::SensorDataQoS().keep_last(1),
        [this](const sensor_msgs::msg::Imu& msg) { receive(msg); });
    watchdog_ = create_wall_timer(std::chrono::milliseconds(100), [this] {
      if (Clock::now() - last_valid_ > std::chrono::milliseconds(150)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
            "Waiting for valid IMU in '%s'%s. RViz pose is stale.", frame_.c_str(),
            joints_ ? " and waist_yaw_joint feedback" : "");
      }
    });
  }

 private:
  using Clock = std::chrono::steady_clock;

  bool fresh(const rclcpp::Time& stamp) const {
    return stamp.nanoseconds() > 0 && std::abs((now() - stamp).nanoseconds()) <= kMaxAgeNs;
  }

  void receive(const sensor_msgs::msg::Imu& msg) {
    if (msg.header.stamp.sec < 0) return;
    const auto& q = msg.orientation;
    tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
    const double norm2 = orientation.length2();
    const auto stamp = rclcpp::Time(msg.header.stamp);
    if (msg.header.frame_id != frame_ || !(msg.orientation_covariance[0] >= 0.0) ||
        !std::isfinite(norm2) || norm2 < 0.25 || norm2 > 2.25 ||
        !fresh(stamp) || stamp.nanoseconds() <= last_stamp_) {
      return;
    }
    if (joints_) {
      if (!waist_stamp_ || std::abs(stamp.nanoseconds() - waist_stamp_) > kMaxAgeNs) return;
      // robot_state_publisher applies the waist rotation once in the child TF.
      orientation *= base_to_waist_.inverse();
    }
    orientation.normalize();
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = msg.header.stamp;
    tf.header.frame_id = "world";
    tf.child_frame_id = "base_link";
    tf.transform.rotation.x = orientation.x();
    tf.transform.rotation.y = orientation.y();
    tf.transform.rotation.z = orientation.z();
    tf.transform.rotation.w = orientation.w();
    broadcaster_.sendTransform(tf);
    last_stamp_ = stamp.nanoseconds();
    last_valid_ = Clock::now();
  }

  static constexpr int64_t kMaxAgeNs = 150000000;
  std::string frame_;
  int64_t last_stamp_ = 0;
  int64_t waist_stamp_ = 0;
  tf2::Quaternion base_to_waist_{0, 0, 0, 1};
  Clock::time_point last_valid_ = Clock::now();
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuOrientationTf>());
  rclcpp::shutdown();
  return 0;
}
