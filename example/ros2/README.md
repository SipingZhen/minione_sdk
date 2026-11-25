# ROS2 示例工作空间

本目录可直接作为 ROS2 工作空间使用，ROS 包位于 `src/hightorque_robot_ros2_example`。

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
