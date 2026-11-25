# ROS1 示例工作空间

本目录可直接作为 catkin 工作空间使用，ROS 包位于 `src/hightorque_robot_ros1_example`。

[src/CMakeLists.txt](src/CMakeLists.txt) 是 catkin 工作空间的构建入口。
[包内说明](src/hightorque_robot_ros1_example/README.md#文件说明) 列出了 8 个节点源码的用途和消息定义。

```bash
cd /path/to/hightorque_robot/example/ros1
catkin_make
source devel/setup.bash
rosrun hightorque_robot_ros1_example motors_feedback
```

状态话题：`/motor_states`。
