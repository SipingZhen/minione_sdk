# hightorque_robot ROS 2 examples

本目录是独立的 ROS 2 `ament_cmake` 包，不参与项目根目录的普通 CMake 构建。它包含与
`example/cpp/` 同名的 8 个独立 `canport_*` 和 `motors_*` 例程；`example/ros2` 已配置为可直接使用的 ROS 2 工作空间。

## 构建

直接在 `example/ros2` 目录执行：

```bash
cd /path/to/hightorque_robot/example/ros2
source /opt/ros/humble/setup.bash  # 按实际 ROS2 发行版替换 humble
colcon build --packages-select hightorque_robot_ros2_example
source install/setup.bash
```

包会在自身构建目录中编译项目根目录的 `hightorque_robot` 目标，不会加入项目根目录的普通 CMake 构建。安装后默认配置位于包共享目录；也可以通过 `robot_config` 参数指定入口 YAML：

```bash
ros2 run hightorque_robot_ros2_example motors_feedback
ros2 run hightorque_robot_ros2_example motors_run --ros-args \
  -p robot_config:=/absolute/path/to/robot_config.yaml
```

## 状态话题

所有例程的循环目标频率为 100 Hz，每轮为每台电机发布一条 `motor_states` 消息，类型为
`hightorque_robot_ros2_example/msg/MotorState`。可通过以下命令查看状态。

```bash
ros2 topic echo /motor_states
```

`motors_*` 使用 `Robot + Motor` 和 YAML 配置；`canport_*` 直接创建一个 `CanPort` 并在代码中指定电机 ID。

## 文件说明

| 文件 | 作用 |
| --- | --- |
| [canport_feedback.cpp](src/canport_feedback.cpp) | 查询 CAN 通道 1 上电机 1 的状态并发布反馈。 |
| [canport_move_zero.cpp](src/canport_move_zero.cpp) | 重新标定通道 1 上电机 1 的零位，随后查询并发布反馈。 |
| [canport_run.cpp](src/canport_run.cpp) | 控制通道 1 上的电机 1、2、3，每秒在 ±0.314 rad 间切换一次目标，并发布反馈。 |
| [canport_set_zero.cpp](src/canport_set_zero.cpp) | 让通道 1 上的电机 1、2、3 移动到当前零位并发布反馈。 |
| [motors_feedback.cpp](src/motors_feedback.cpp) | 加载 YAML 中的电机配置，查询并发布所有电机的状态。 |
| [motors_move_zero.cpp](src/motors_move_zero.cpp) | 以给定的速度和加速度让配置中的电机移动到当前零位，并发布反馈。 |
| [motors_run.cpp](src/motors_run.cpp) | 让配置中的电机在 ±0.314 rad 的目标间往复，并发布反馈。 |
| [motors_set_zero.cpp](src/motors_set_zero.cpp) | 重新标定配置中所有电机的零位，随后查询并发布状态。 |
| [MotorState.msg](msg/MotorState.msg) | 定义单个电机的 CAN 通道号、ID、模式、故障码、位置、速度和转矩。 |
| [CMakeLists.txt](CMakeLists.txt) | 通过 ament 生成 ROS 接口，编译核心 SDK 和 8 个示例节点。 |
| [package.xml](package.xml) | 声明 ROS 2 包信息及 ament、rclcpp 和消息相关依赖。 |

控制示例会访问真实电机，同一时间只运行一个控制节点；运行前确认设备连接和机械结构安全。
