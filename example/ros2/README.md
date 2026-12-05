# ROS2 示例工作空间

本目录可直接作为 ROS2 工作空间使用。电机示例包位于 `src/hightorque_robot_ros2_example`，Yesense IMU 包位于 `src/hightorque_imu_ros2`。

[包内说明](src/hightorque_robot_ros2_example/README.md#文件说明) 列出了 8 个节点源码的用途和消息定义。

```bash
cd /path/to/hightorque_robot/example/ros2
source /opt/ros/humble/setup.bash  # 按实际 ROS2 发行版替换 humble
colcon build --packages-select hightorque_robot_ros2_example
source install/setup.bash
ros2 run hightorque_robot_ros2_example motors_feedback
```

所有例程的循环目标频率为 100 Hz，每轮为每台电机向 `/motor_states` 发布一条消息，类型为
`hightorque_robot_ros2_example/msg/MotorState`。

## 读取 Yesense IMU

`hightorque_imu_ros2` 读取兼容旧 `livelybot_hardware_sdk` 的 Yesense 标准串口数据。可单独构建、启动和读取。

```bash
cd /path/to/hightorque_robot/example/ros2
source /opt/ros/humble/setup.bash  # 按实际 ROS2 发行版替换 humble
colcon build --packages-select hightorque_imu_ros2
source install/setup.bash
ros2 run hightorque_imu_ros2 yesense_imu_node --ros-args \
  -p port:=/dev/ttyUSB0 -p baudrate:=460800 -p frame_id:=imu_link
```

将 `port` 替换为 IMU 实际串口，USB 设备可以使用 `/dev/serial/by-id/` 下的路径。`baudrate` 默认是 `460800`，需要与 IMU 的串口输出设置一致。`frame_id` 默认为 `imu_link`，应与 URDF 或 TF 中的 IMU 安装坐标系对应。

在另一个已加载 ROS2 环境的终端查看一帧和频率。

```bash
ros2 topic echo /imu/data --once
ros2 topic hz /imu/data
```

`/imu/data` 的类型为 `sensor_msgs/msg/Imu`，使用传感器数据 QoS（Best Effort）。C++ 订阅者可用 `rclcpp::SensorDataQoS()`。消息包含四元数、角速度（rad/s）和加速度（m/s²），时间戳取自主机读取串口时的 ROS 时钟。某项数据缺失时，其协方差数组的首元素为 `-1`。`frame_id` 标识测量坐标系，数据沿用 IMU 输出的轴方向。控制程序需要机身坐标系下的数据时，使用 IMU 的实际安装旋转进行转换。
