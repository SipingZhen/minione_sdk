# ROS2 电机与 CAN 联调指南

按 **单个电机 → 同一条 CAN FD 总线上的多个电机 → 多条 CAN FD 总线上的多个电机** 的顺序联调。三个阶段均使用仓库已有的 ROS2 节点和独立的测试 YAML。每次改变接线或拓扑后，先运行 `motors_feedback` 核对全部反馈，通过后再切换到 `motors_run` 执行位置测试。

| 阶段 | 台架接线示例 | 应看到的 `(can_port_id, id)` |
| --- | --- | --- |
| 1 | 通道 1 接 A1 | `(1, 1)` |
| 2 | 通道 1 接 A1、A2 | `(1, 1)`、`(1, 2)` |
| 3 | 通道 1 接 A1、A2，通道 2 接 B1 | `(1, 1)`、`(1, 2)`、`(2, 1)` |

表中的 ID 是示例。将 YAML 中的 `id` 改成电机驱动实际配置的地址。同一条总线内的电机 ID 必须互不重复。两条独立总线可以各自使用 ID `1`。当前 SDK 接受 `1` 至 `30` 的电机 ID。 [SDK 地址校验](../src/canport.cpp)

## 准备台架和 ROS2 环境

### 接线和地址确认

```text
电脑或 Jetson Orin ── USB 数据线 ── 高擎通信板
                                   ├─ 物理 CAN FD 口 A ── A1 ── A2
                                   └─ 物理 CAN FD 口 B ── B1
```

1. 固定电机外壳，给输出端留足运动空间，首次测试用无负载台架。有重力负载时先机械支撑。在更换接线前停止节点、切断动力并确认无残余电压。准备能独立停止驱动的硬件急停。 [动力供电与急停](21自由度机器人部署建议.md#动力供电与急停)
2. 按通信板和电机型号的手册核对连接器针脚、供电电压及极性。USB 数据线连接主机和通信板。电机动力按配电方案接入，每加一台都核对电源和接头的承载能力。CAN_H 接 CAN_H，CAN_L 接 CAN_L，同一总线沿双绞线主干并联电机，支线尽量短。通信参考地、屏蔽及隔离按对应设备手册处理。 [高擎官方硬件资料](https://www.hightorque.cn/category/service)
3. 每条普通线性 CAN FD 总线的两个物理末端各配置一处 120 Ω 终端。设备内置或已开启的终端计入其中。阶段 2 把末端电机从 A1 延长到 A2 时，复核终端位置。若两端各为 120 Ω，可在整条总线彻底断电后检查 CAN_H 与 CAN_L 间是否约为 60 Ω。 [TI 总线终端说明](https://www.ti.com/lit/an/slla270/slla270.pdf#page=7)
4. 逐台确认电机 ID 并贴标签。若新电机出厂 ID 相同，按对应型号的调试工具或手册单台读取和设置，每次只接该电机，设置后再合入同一条总线。YAML 的 `id` 用于访问已有地址。 [高擎电机调试助手与资料](https://www.hightorque.cn/category/service)

通信板固件至少为 `v6.0.0`。上电后检查 USB 设备和串口权限。若设备归属 `dialout`，且当前用户缺少该组权限，可执行 `sudo usermod -aG dialout "$USER"` 后退出系统会话并重新登录。 [SDK 固件及 USB 识别](../src/canport.cpp) · [Orin 串口权限配置](Jetson-Orin-ROS2安装指南.md)

```bash
lsusb -d caf1:ffff
ls -l /dev/ttyACM*
id -nG
```

### 理清物理口、串口和 SDK 通道的关系

当前 SDK 扫描 USB 标识为 `CAF1:FFFF` 的串口，按枚举结果从 1 开始编号。日志中的 `[CanPort1] serial -> /dev/ttyACM…` 表示列表第一项。先按板卡资料和单电机反馈核对每个物理 CAN 口，再记录对应的串口和 SDK 通道号。USB 重新插拔、重启或从电脑迁到 Orin 后，重新核对启动日志和物理映射。 [SDK 串口枚举](../src/canport.cpp)

`Robot` 按 YAML 中 `robot.canport` 的**书写顺序**创建逻辑通道 1、2、3……，因此请把 `canport_1`、`canport_2` 等按顺序写，`canport_id` 也填写对应编号。`canport_num` 要等于列出的通道数，每个 `motor_num` 要等于该通道列出的电机数。要用到逻辑通道 2，SDK 启动时就要识别到至少两个匹配的串口。 [YAML 解析器](../src/parse_robot_params.cpp) · [Robot 通道初始化](../src/robot.cpp)

### 编译电机示例和创建配置入口

下面使用当前电脑的仓库路径，迁到 Orin 时按实际存放位置替换。`source` 的发行版按系统安装情况选用，示例用 Humble，Jazzy 则把 `humble` 换成 `jazzy`。 [ROS2 示例工作区](../example/ros2/README.md)

```bash
cd /home/zsp/deploy/hightorque_robot/example/ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select hightorque_robot_ros2_example --cmake-args -DBUILD_SHARED_LIBS=ON
source install/setup.bash
source install/hightorque_robot_ros2_example/share/hightorque_robot_ros2_example/local_setup.bash
MOTOR_SERIAL_LIB="$PWD/build/hightorque_robot_ros2_example/hightorque_robot/lib/serial"
export LD_LIBRARY_PATH="$MOTOR_SERIAL_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ros2 pkg executables hightorque_robot_ros2_example

BENCH="$HOME/hightorque_ros2_bench"
mkdir -p "$BENCH"
printf '%s\n' 'param_file: "./stage1_params.yaml"' > "$BENCH/stage1_config.yaml"
printf '%s\n' 'param_file: "./stage2_params.yaml"' > "$BENCH/stage2_config.yaml"
printf '%s\n' 'param_file: "./stage3_params.yaml"' > "$BENCH/stage3_config.yaml"
```

当前电机包在 `colcon` 中会被识别为 `ros.catkin`。额外加载包自己的 `local_setup.bash` 后，`ros2 pkg executables` 应列出 `motors_feedback` 和 `motors_run`。使用共享库构建以便 Humble 加载消息类型支持，并把仓库自带的 `libserial.so` 构建目录加入当前终端的库搜索路径。以上路径对应 `colcon` 默认的独立安装布局。 [电机包声明](../example/ros2/src/hightorque_robot_ros2_example/package.xml)

每个 `*_config.yaml` 是传给 ROS2 节点的入口。它的 `param_file` 相对入口文件所在目录解析，请把下面各阶段的 `*_params.yaml` 保存在同一目录。`name` 供配置和 SDK 使用，可填台架标签或关节名。拓扑变更后重新启动节点即可加载 YAML。 [配置读取逻辑](../src/parse_robot_params.cpp)

### 反馈检查和位置测试的切换方法

下文的节点命令在终端 A 运行。终端 B 进入相同工作区，运行上面的三条 `source` 命令，再用 `ros2 topic echo /motor_states` 观察反馈。消息每次对应一台电机，按 `can_port_id` 和 `id` 两个字段一起核对。`position` 为 rad，`velocity` 为 rad/s，`torque` 为 N·m。 [MotorState 定义](../example/ros2/src/hightorque_robot_ros2_example/msg/MotorState.msg) · [SDK 量纲](使用文档.md)

每个阶段都先检查以下两项，再进入位置测试。

1. 在 `/motor_states` 中持续看到本阶段预期的每一组地址。位置应是合理的实测值，故障码应为 `0`。`position: 999.0` 是 SDK 的无效位置标记，初始化尚未收到位置，或接收线程发现约 200 ms 未更新位置时会出现。节点会重复发布缓存，所以仅看到话题、`init ok` 或 `fault: 0` 都不足以判定电机反馈正常。 [SDK 反馈缓存](使用文档.md#电机状态字段)
2. 检查待测轴的当前位置、零位、机械行程以及所有轴同时运动的空间。**`motors_run` 启动后会立即给 YAML 中所有电机发送同一个绝对位置目标**。第一个目标为 `+0.314 rad`，每秒切换一次，范围为 `±0.314 rad`（约 ±18°），速度参数为 `0.314 rad/s`，加速度参数为 `3.14 rad/s²`。要确认从当前实际位置到两个目标的路径都能安全通过。需要更小行程时，先在台架版本的 `motors_run.cpp` 中调整目标范围及速度和加速度，重新编译后再运行。运动目标由示例 C++ 节点直接发送，`/motor_states` 用于观测反馈。 [位置示例源码](../example/ros2/src/hightorque_robot_ros2_example/src/motors_run.cpp)

在终端 A 按 `Ctrl+C` 结束反馈节点，等待它退出，然后启动运动节点。两个节点都访问通信板串口，同一时间保持一个电机节点运行。测试结束后也用 `Ctrl+C` 正常退出，示例会尝试发送 `stop()` 和 `send()`。遇到意外动作立即用硬件急停，串口失联或进程被强制结束时，软件停机帧可能发不出去。 [反馈节点退出流程](../example/ros2/src/hightorque_robot_ros2_example/src/motors_feedback.cpp) · [SDK 停机说明](注意事项.md)

## 阶段 1 单个 CAN 通道接一个电机

只在映射到 SDK 通道 1 的 CAN FD 总线上接 A1。以下假设它已有 ID `1`。将以下内容保存为 `$HOME/hightorque_ros2_bench/stage1_params.yaml`。

```yaml
robot:
  robot_name: "bench_stage1"
  canport_num: 1
  canport:
    canport_1:
      canport_id: 1
      motor_num: 1
      motor:
        motor_1:
          id: 1
          name: "A1"
```

终端 A 先运行反馈节点。在终端 B 连续观测 `(1, 1)` 的反馈。

```bash
ros2 run hightorque_robot_ros2_example motors_feedback --ros-args \
  -p robot_config:="$BENCH/stage1_config.yaml"
```

```bash
ros2 topic echo /motor_states --filter 'm.can_port_id == 1 and m.id == 1'
```

检查通过后，在终端 A 停掉 `motors_feedback`，再运行位置示例。终端 B 继续观察实际位置和故障码。

```bash
ros2 run hightorque_robot_ros2_example motors_run --ros-args \
  -p robot_config:="$BENCH/stage1_config.yaml"
```

看到 A1 按预期往复，方向、行程和反馈都吻合，且无故障，结束节点后进入阶段 2。

## 阶段 2 同一 CAN 通道接多个电机

断电后把 A2 加入 A1 所在的总线。先确认 A2 的物理 ID 为 `2`，复核主干末端的终端配置和动力分路。将以下内容保存为 `$HOME/hightorque_ros2_bench/stage2_params.yaml`。

```yaml
robot:
  robot_name: "bench_stage2"
  canport_num: 1
  canport:
    canport_1:
      canport_id: 1
      motor_num: 2
      motor:
        motor_1:
          id: 1
          name: "A1"
        motor_2:
          id: 2
          name: "A2"
```

先运行 `motors_feedback`，用终端 B 核对 `(1, 1)` 和 `(1, 2)` 都有有效反馈。可以将过滤命令中的 `m.id == 1` 改为 `m.id == 2`，单独观察 A2。

```bash
ros2 run hightorque_robot_ros2_example motors_feedback --ros-args \
  -p robot_config:="$BENCH/stage2_config.yaml"
```

两台电机均通过反馈和运动范围检查后，停掉反馈节点，再执行位置测试。

```bash
ros2 run hightorque_robot_ros2_example motors_run --ros-args \
  -p robot_config:="$BENCH/stage2_config.yaml"
```

两台电机应各自跟踪同一个绝对位置目标。增加第三台时，断电接线，设置该总线上的另一个唯一 ID，追加 `motor_3`，把 `motor_num` 改为 `3`，重新从反馈检查开始。

## 阶段 3 多个 CAN 通道各接一个或多个电机

保留通道 1 上已经通过测试的 A1 和 A2。断电后，另起一条 CAN FD 总线，从映射到 SDK 通道 2 的物理口接 B1。两条总线各自配置终端，CAN_H 和 CAN_L 分别留在各自总线内。此例给 B1 使用 ID `1`，所在总线与 A1 独立。

将以下内容保存为 `$HOME/hightorque_ros2_bench/stage3_params.yaml`。

```yaml
robot:
  robot_name: "bench_stage3"
  canport_num: 2
  canport:
    canport_1:
      canport_id: 1
      motor_num: 2
      motor:
        motor_1:
          id: 1
          name: "A1"
        motor_2:
          id: 2
          name: "A2"
    canport_2:
      canport_id: 2
      motor_num: 1
      motor:
        motor_1:
          id: 1
          name: "B1"
```

先启动反馈节点，核对 SDK 打印的两条串口映射和三组反馈地址。首次确认物理映射时，可给 B1 使用暂时不同的已知 ID，并同步修改 YAML，或用单台已知电机逐口核对。两条总线上都有 ID `1` 时，仅在终端看到 `id: 1` 无法确认是哪一台。

```bash
ros2 run hightorque_robot_ros2_example motors_feedback --ros-args \
  -p robot_config:="$BENCH/stage3_config.yaml"
```

在终端 B 可单独查看通道 2 上的 ID `1`。若 B1 使用其他实际 ID，则同步修改过滤条件。

```bash
ros2 topic echo /motor_states --filter 'm.can_port_id == 2 and m.id == 1'
```

所有配置内电机确认通过后，停掉反馈节点，再运行位置示例。一个进程会给各 `Motor` 写入目标，再由 `Robot::send()` 逐通道发送。[跨通道发送实现](../src/robot.cpp)

```bash
ros2 run hightorque_robot_ros2_example motors_run --ros-args \
  -p robot_config:="$BENCH/stage3_config.yaml"
```

在通道 2 增加 B2 时，按阶段 2 的方法给 B2 分配该总线内唯一 ID，在 `canport_2` 下新增 `motor_2`，把该通道的 `motor_num` 改为 `2`。再增加通道时，每次先为新通道接一台已知 ID 的电机，按顺序新增 `canport_3` 等、更新 `canport_num`，确认新旧通道的反馈均正常后再逐台扩展。

联调完成后，如果需要在自己的控制节点里让不同电机跟踪不同目标，可用 `robot.pos_vel_acc(通道号, 电机ID, 位置目标, 速度参数, 加速度参数)` 逐台写入本轮目标，然后调用一次 `robot.send()`。例如 `(1, 1)` 和 `(2, 1)` 可分别设置 A1 和 B1。 [SDK 控制接口与发送规则](使用文档.md#先写目标再发送)

## 常见现象与排查

| 现象 | 排查顺序 |
| --- | --- |
| `Package 'hightorque_robot_ros2_example' not found` 或 `libserial.so` 找不到 | 在运行电机节点的终端按准备章节加载工作区和包环境，设置 `LD_LIBRARY_PATH` |
| `no comm board serial ports found` | 检查通信板供电、USB 数据线和 `lsusb -d caf1:ffff`，再检查实际串口设备 |
| `Permission denied` 或串口打不开 | 检查设备权限、用户组和串口是否被原节点或调试助手占用 |
| `not enough serial ports: found 1, need 2` | 查看 SDK 枚举日志，确认通信板固件和 USB 接口确实向主机提供两路 SDK 可识别的串口。增加 YAML 条目不会增加可用通道 |
| 部分电机 `position: 999.0` 或出现故障码 | 保持反馈检查，逐台核对地址、动力供电、CAN 极性和终端。多台在同一总线时优先排查重复 ID |
| 第二条总线反馈来自错误的物理电机 | 核对串口枚举顺序和物理通道映射，按 `(can_port_id, id)` 过滤，再用已知 ID 验证每条总线 |
| `/motor_states` 的频率比 100 Hz 高 | 示例以 100 Hz 为循环目标，每轮为每台电机发布一条缓存消息。`ros2 topic hz /motor_states` 观察的是整条话题的发布流量，单电机的新鲜反馈要结合该轴的位置和状态判断 |

完成台架联调后，把实际的 **物理 CAN 口、SDK 通道号、电机 ID、关节名** 逐行记录。确认 21 自由度机器人每个实际驱动轴的对应关系后，再写入 Minione 的拓扑。 [Minione 拓扑配置](../robot_param/minione_21dof_params.yaml) · [21 自由度机器人部署建议](21自由度机器人部署建议.md)
