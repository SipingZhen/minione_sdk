# Minione 实机部署

仓库根目录的 `./build.sh` 构建整机 C++、Gazebo 和 ROS 2 实机入口。仿真与实机共用 `LocomotionRunner`、ONNX 推理适配器、关节名称映射、观测和整组 PD 算法。实机侧经 `Robot` 读取 CAN，按配置转换关节量，再把力矩发送到驱动器。

## 启动与配置

```bash
./build.sh real
./run.sh --check
./run.sh
```

`--check` 离线校验关节配置、ONNX 张量和模型关节顺序，不打开硬件或 RViz。普通 `./run.sh` 加载项目自带策略并发布实机关节反馈，等待显式使能。`--feedback-only` 只读取反馈。默认使用 [minione.yaml](../config/minione.yaml)，可通过 `--config` 选择实机标定文件。根目录脚本在本工作区内串行占用硬件入口。运行前退出手动启动的串口调试和零位程序。

图形桌面下的整机部署和反馈预览均默认打开 RViz 2。使用 `--no-rviz` 可关闭可视化。未检测到 `DISPLAY` 或 `WAYLAND_DISPLAY` 时默认转为终端模式。`--imu-only` 保留终端监测方式，可加 `--rviz` 查看姿态。**关闭 RViz 窗口不会停止步态策略或外部力矩控制进程。** 仅反馈或仅 IMU 预览会随窗口退出。

### 串口映射

整机默认订阅外部 `/imu/data`。使用内置 Yesense 驱动时，传入 `--imu-port auto` 自动寻找唯一的 CP2102N，或传入设备绝对路径。电机指令和反馈共用各自通信板的串口。默认配置保留原来的逻辑编号和自动枚举方式。

```yaml
can_ports: {1: auto, 2: auto, 4: auto, 5: auto, 7: auto}
```

在 `auto` 模式下，CAN N 使用枚举结果中的第 N 个通信端口。自动模式不会根据反馈推断肢体，也不会跳过手工指定的端口重新排序。CAN 7 仍要求枚举出至少七个端口。若系统只有五个通信端口，可以分别指定五条路径，保留原有的 CAN 编号和关节配置。

Minione 的 IMU 和电机通信板各接一个物理 USB 口。电机侧的一根 USB 线可提供多个虚拟串口。以下示例沿用开发电脑上七个虚拟串口的枚举顺序，五路 CAN 分别使用其中的第 1、2、4、5、7 个。先查看本机设备，再根据实际连线替换。尽量使用唯一的 `/dev/serial/by-id/` 路径，或在 USB 插口固定时使用 `/dev/serial/by-path/`。

```bash
ls -l /dev/serial/by-id/ /dev/serial/by-path/
./run.sh --check --imu-port /dev/ttyUSB0 \
  --can-port 1=/dev/ttyACM0 --can-port 2=/dev/ttyACM1 \
  --can-port 4=/dev/ttyACM3 --can-port 5=/dev/ttyACM4 \
  --can-port 7=/dev/ttyACM6
```

`--can-port` 只覆盖本次进程指定的通道，其他通道沿用 YAML。也可以传入 `--can-port 7=auto`。若要让 `minione_state`、`minione_zero` 和整机部署共用映射，在同一份实机 YAML 的 `can_ports` 中填写路径，并让各程序读取该文件。原有按序号构造 `CanPort` 的台架示例沿用原来的枚举逻辑。

`--check` 只做离线检查，显示配置并检查显式路径冲突，不打开硬件。核对设备后，保留相同参数，把 `--check` 换成 `--feedback-only` 读取反馈。连接时还会检查解析出的设备是否存在、是否重复占用同一串口。左右腿、左右臂各自的 ID 相同，仍需核对每路反馈与实际部位的对应关系。

### Jetson Orin

首次配置请按 [Jetson Orin ARM64 环境配置指南](../../doc/Jetson-Orin-ARM64环境配置.md) 安装 ROS 2、迁移源码并逐步验收。以下为已安装 ROS 2 时的简要步骤。

建议先用 [JetPack 6.2 的 Ubuntu 22.04 系统](https://developer.nvidia.com/embedded/jetpack-sdk-62)、[ROS 2 Humble 的 ARM64 发行包](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst#humble-hawksbill-may-2022---may-2027) 和 [ONNX Runtime Linux aarch64](https://github.com/microsoft/onnxruntime/releases/tag/v1.22.0) 在板上编译。复制完整工作区源码和模型，排除本机的 `build/`、`install/`、`log/` 和 x86 Conda 环境。仅部署实机时使用 `real`，无需安装 Gazebo 或 MuJoCo。

以下命令假定已安装 ROS 2 Humble ros-base 并配置好软件源。在项目根目录执行。

```bash
uname -m  # 预期输出 aarch64
source /opt/ros/humble/setup.bash
sudo apt install build-essential cmake curl python3-colcon-common-extensions \
  ros-humble-control-msgs ros-humble-tf2 ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher ros-humble-rviz2
mkdir -p "$HOME/opt"
ort=onnxruntime-linux-aarch64-1.22.0
curl -fL "https://github.com/microsoft/onnxruntime/releases/download/v1.22.0/$ort.tgz" -o "$HOME/opt/$ort.tgz"
tar -xzf "$HOME/opt/$ort.tgz" -C "$HOME/opt"
export MINIONE_ONNXRUNTIME_ROOT="$HOME/opt/$ort"
./build.sh real
./run.sh --check
```

再次构建时保留 `MINIONE_ONNXRUNTIME_ROOT`，指向包含 `include/` 和 `lib/` 的目录。仅在无界面模式部署时可省略 `ros-humble-rviz2`。目前使用 CPU 推理，尚未配置 CUDA 或 TensorRT。

现有 Orin NX 使用 [独立的 Humble 环境](../../doc/Jetson-Orin-ARM64环境配置.md#当前-orin-nx-的日常用法)，通过了原生编译、本机消息收发和离线检查。串口权限、关节映射、反馈连续性，以及负载下 500 Hz PD 与 50 Hz 策略的实际周期和抖动仍需实机验证。

### 步态策略

按照已确认的机构、力矩和坐标标定填写实机 YAML。每个轴的 `max_effort_nm` 是关节侧力矩上限，策略使能时要求 21 轴均有有效反馈、正常 CAN 状态和已配置的正力矩上限。`ankle_mode` 默认值为 `unconfigured`，可读取反馈。核对机构后，独立驱动的配置可设为 `direct`。采用并联踝的配置为 `parallel`，需要实际解算器和该机构的电机限值。

同时传入模型和策略参数可选择其他兼容权重。

```bash
./run.sh --check --model /path/to/minione.onnx --policy-config /path/to/minione-policy.yaml
./run.sh --config /path/to/robot.yaml \
  --model /path/to/minione.onnx --policy-config /path/to/minione-policy.yaml
```

模型与策略 YAML 使用 [Minione 的 355 维输入、21 维动作约定](../README.md#locomotion-策略部署)。节点启动后先接收关节和 IMU 反馈。实机测试需有可靠的机构支撑、已确认的运动范围和可用急停。程序按下文的坐标系约定转换上身 IMU。

INIT 持续自检。按 Start（7） 显式确认关节归零，到位后按 LB + Back（4+6） 过渡到 STAND，站稳后再按 LB + X（4+2） 进入 POLICY。两个姿态过渡与 Gazebo 共用线性插值，进入时锁定 21 轴实测起点，按经过时间更新位置目标。默认每 2 ms 生成一次，过渡各至少 2000 ms，STAND 默认取策略名义姿态，可传 `--stand-config` 单独设置。故障时停止，回到 INIT 等待重新确认。运行时默认写入 `logs/real/`，使用 `--no-record` 可关闭。见 [状态切换、记录和回放](../../doc/Minione三阶段控制与回放.md)。

默认配置下，ROS 参数 `policy_period_ms` 为 20 ms（50 Hz），进入 POLICY 后每次策略定时回调执行一次推理。INIT、STAND 期间按独立的姿态定时器更新目标，不运行策略推理。真机工作线程在有命令时按 YAML 的 `pd_period_ms: 2`（500 Hz）读取反馈、重算 PD 并逐路发送力矩，跨过的周期不补发。空闲反馈查询和状态发布仍由 `period_ms: 20` 控制。旧标定文件若省略 `pd_period_ms`，力矩周期沿用该文件的 `period_ms`。实际收发频率取决于主机调度、通信板和总线负载。

| 输入或服务 | 用途 |
| --- | --- |
| `/imu/data` | `sensor_msgs/msg/Imu`。整机默认接收 `waist_yaw_link` 的姿态四元数与机体系角速度，要求有效且递增的 ROS 时间戳，角速度单位为 rad/s。接收超时默认为 150 ms。可用 `--imu-topic` 和 `--imu-frame` 选择已对齐的输入 |
| `/cmd_vel` | `geometry_msgs/msg/Twist`。使用话题控制时读取 `linear.x`、`linear.y` 和 `angular.z`，超时后将零速度输入策略。可用 `--cmd-topic` 切换话题，使用 `--no-joystick` 只接受话题速度 |
| `/minione/control_state` | String，当前阶段、自检结果或停用原因，使用 transient_local |
| `/minione/motor_states` | JointState，电机原始位置、速度与力矩，使用 CAN 和 ID 命名 |
| `/minione/confirm_zero` | Trigger，在 INIT 显式确认移动到关节零位 |
| `/minione/stand` | Trigger，归零完成后进入站姿或从 POLICY 返回站姿 |
| `/minione/set_policy_enabled` | SetBool，true 仅允许从已到位的 STAND 进入策略，false 停用 |
| `/minione/set_effort_enabled` 与 `/minione/effort_command` | `./run.sh --effort` 启用的独立调试入口，可接收按关节名排列的直接力矩 |

默认从已有的 ROS 2 IMU 话题获取反馈。如果设备为 Yesense 且输出标准二进制帧，可以直接通过 `--imu-port` 启动串口驱动，通过 `--imu-baud` 指定设备波特率，默认为 460800。安装姿态必须与标注坐标系一致。传感器安装方向不同，应由上游 IMU 节点转换到基座约定后发布。 [ROS 2 IMU 消息定义](https://raw.githubusercontent.com/ros2/common_interfaces/humble/sensor_msgs/msg/Imu.msg)

### 策略参数与 IMU 坐标系

从仓库根目录运行 `./run.sh --check`，无需打开串口。当前模型应显示 `IMU sensor=waist_yaw_link policy=base_link`。前者说明收到的数据属于哪条连杆，后者说明策略训练时使用哪条连杆。两者独立配置。

| 数据 | 来源与检查 |
|---|---|
| 关节顺序 | 模型的 `joint_names` 与策略 YAML 顺序必须一致，再按名映射到 SDK |
| 21 轴名义角、action_scale、Kp、Kd | 从 ONNX 的 `default_joint_pos`、`action_scale`、`joint_stiffness`、`joint_damping` 读取。每个字段使用逗号分隔的 21 项。缺项、非有限值和负增益会阻止启动 |
| YAML 数值 | 仍需提供结构完整的策略 YAML。数值不一致时终端逐轴提示，策略采用模型值。独立的 `--stand-config` 只影响 INIT 和 STAND。Gazebo 的自由保持与落地等待保留仿真保持增益 |
| 传感器坐标 | 整机默认 `--imu-frame waist_yaw_link`。如果外部程序已经把姿态和角速度换到骨盆，使用 `--imu-frame base_link`。输入消息的 `header.frame_id` 必须对应 |
| 策略观测坐标 | ONNX 自定义元数据 `imu_frame` 支持 `base_link`、`waist_yaw_link`。缺省按当前策略的 `base_link` 处理，其他名称会报错 |

**当前模型保持原样。** 对于安装在随腰转动的上身 IMU，程序先使用已完成固定安装角校正的数据，再按 [URDF 中的腰部正 Z 轴](../../assets/robot/Minione/urdf/Minione_21dof.urdf#L48) 和关节侧腰角 `q`、角速度 `dq` 计算基座输入。

```text
R_world_base = R_world_waist × Rz(−q)
gyro_base    = Rz(q) × gyro_waist − [0, 0, dq]
```

例如骨盆静止、腰轴正转时，上身测得的偏航角速度应与腰关节速度接近，换算后的基座偏航角速度应接近零。这里使用标定后的关节量，腰部方向或零位配置错误会影响观测。当前没有对 IMU 和关节做硬件级同步或轨迹插值。

**后续改用腰部训练**时，在模型导出步骤中给新 ONNX 写入字符串元数据 `imu_frame=waist_yaw_link`。训练端若使用 Python 的 onnx 包，可在保存模型前执行以下代码，保留原有的关节元数据。

```python
metadata = {item.key: item.value for item in model.metadata_props}
metadata["imu_frame"] = "waist_yaw_link"
onnx.helper.set_model_props(model, metadata)
```

只有训练观测确实改成腰部、其余 355 维输入定义与 21 维输出约定保持兼容时才使用这个标记。新模型配合腰部 IMU 时直接使用上身姿态与角速度。Gazebo 和 MuJoCo 从仿真基座状态和腰关节状态正向计算腰部观测。RViz 和回放始终以骨盆为整机根坐标。仅修改模型标记不会改变已经训练好的策略。

### 诊断话题与保护行为

ROS 2 策略节点提供下列只读话题。在已加载 ROS 2 环境且与节点处于同一 ROS 域的终端查看。

```bash
ros2 topic echo /minione/control_state --once --qos-durability transient_local
ros2 topic echo /minione/last_fault --once --qos-durability transient_local
ros2 topic echo /minione/rl_action --once --qos-reliability best_effort
ros2 topic hz /minione/rl_observation
```

- `last_fault` 保留本次节点运行中最近一次策略故障。没有故障时查询会等待。普通状态更新不会覆盖它。
- `rl_observation` 为 5 帧 × 71 维，`rl_action_raw` 和 `rl_action` 分别为 21 维原始与裁剪后动作。这三路使用 `Float64MultiArray`，在 POLICY 提交目标后按需发布，`layout.dim[0].label` 包含推理编号，采用模型顺序。它们是在线抽查数据，完整记录看 CSV。
- 真机策略和 Gazebo 发现目标角超出关节范围时，最多每秒提示一次首个越界关节、目标角和推理编号。保留原策略的 ±18 动作裁剪、动作历史和 PD 力矩限制。告警不修改该帧目标，也不能代替机械限位。
- INIT 与 STAND 需要连续 300 ms 满足位置、速度和数据新鲜度要求才显示就绪。4+6 可在姿态插值开始 0.8 秒后切换目标，4+2 仍须等待 STAND 就绪。保持中短时偏差会撤销就绪，恢复后重新按组合键。首次到位和保持失稳各自计时，分别有 3 秒期限。
- IMU 消息要带有效 ROS 时间戳，重复消息不刷新数据年龄。默认 IMU 超时 150 ms。涉及腰部数据时，程序估算 IMU 与腰部反馈时差，STAND 和 POLICY 默认最多 30 ms。INIT 兼顾待机查询间隔，当前配置下最多 50 ms。这个估算依赖主机时间与接收时刻，阈值需结合真机实测复核。
- 直接力矩入口需要使能后生成且严格递增的 `JointState.header.stamp`，拒绝旧包、未来包及超过 `command_timeout_ms` 的指令。超时后先排查故障，再通过 `/minione/set_effort_enabled` 显式停用、重新使能，发送新指令。C++ 接口在输出中断后须显式 `stop()` 并复核状态。停止帧串口写入失败会锁定本进程的输出，必须现场确认设备状态并排除故障。串口写入成功只表明发送端写入完成。

`./minione_sdk/tests/run.sh` 使用虚拟串口和合成 IMU 做回归测试。当前真实关节力矩上限与脚踝模式仍待实机确认，`--check` 通过只代表静态文件和模型检查通过。

### 单独检查 IMU

执行 `./build.sh real` 后，在仓库根目录运行以下命令。无需连接电机，不启动 CAN、策略或遥控器。按 Ctrl+C 结束。

```bash
./run.sh --imu-only
```

默认通过 `/dev/serial/by-id/` 选择唯一的 Silicon Labs CP2102N 串口，默认波特率 460800。CP2102N 是 USB 转串口芯片，只能作为端口线索。设备不唯一或型号不同时，显式指定端口，例如 `./run.sh --imu-only --imu-port /dev/ttyUSB0`。不要让两个进程同时读取同一串口。

每个解码样本发布到 `/imu/data`，类型为 `sensor_msgs/msg/Imu`，可用 `--imu-topic` 改名。终端每秒显示一次最近有效姿态和统计。Hz 统计同时含姿态与角速度的帧，RPY 为横滚、俯仰、偏航角度，gyro 单位为 rad/s，acc 单位为 m/s²。`seq_breaks` 是累计序号不连续次数，`checksum_errors` 是累计校验失败次数。最近 150 ms 没有完整数据时，下一次打印会提示失效。

默认单独监测使用 `imu_link`。若传感器刚性固定在基座上，可通过 `--imu-mount-deg R,P,Y` 指定传感器坐标系相对于基座的安装方向，单位为度，顺序为 roll、pitch、yaw，用英文逗号连接。传感器向量转入基座的旋转矩阵为 `Rz(Y) Ry(P) Rx(R)`，驱动同时变换姿态、角速度和加速度向量。指定安装角后输出帧默认是 `base_link`。加速度仍对应传感器所在点，不包含杆臂补偿。

整机入口默认订阅外部 IMU。传入 `--imu-port auto` 或显式设备路径时，由启动文件运行同一串口驱动，也可使用 `--imu-mount-deg`。整机默认假设传感器已对齐上身。`--imu-frame` 声明驱动输出或外部话题所在的连杆，固定安装角由串口驱动按 `--imu-mount-deg` 处理。请根据实际安装确定外参，不能从单次静态读数推算全部安装角。如果 IMU 随腰部相对基座运动，固定安装角无法补偿腰轴运动。

### RViz 上身 IMU 和关节反馈

当前 Orin 的 IMU 随上身 `waist_yaw_link` 转动。在开发电脑运行 `ssh nvidia@192.168.50.2 minione-rviz --live` 可同时读入 21 轴反馈和 IMU。关闭上一预览后再切换模式。详见 [Orin 预览入口](../../doc/Jetson-Orin-ARM64环境配置.md#在-orin-显示器上打开-minione-模型)。

在带图形界面的 ROS 2 环境中也可以使用根目录脚本。第二条命令要求已在 YAML 核对 CAN 映射，或另行传入 `--can-port` 参数。两条命令分开运行。

```bash
./run.sh --imu-only --rviz --imu-frame waist_yaw_link
./run.sh --feedback-only --rviz --imu-port auto --imu-frame waist_yaw_link
```

`--rviz` 和内置 IMU 串口一起使用时自动开启姿态显示。外部节点已发布安装方向对齐后的 IMU 消息时，可将第二条命令中的 `--imu-port auto` 换成 `--imu-tf --imu-topic /imu/data`，确保消息帧名与 `--imu-frame` 一致。若其他定位程序已发布基座的父变换，请勿再启动此 TF 发布器。

模型以 `world` 为固定坐标系。上身四元数乘以腰关节旋转的逆，得到骨盆姿态。随后 `robot_state_publisher` 根据 URDF 叠加实际腰角和各关节角，避免重复计算腰转。仅 IMU 预览使用默认关节角，腰角按零处理。固定在骨盆时可选 `--imu-frame base_link`。姿态变换只含旋转，平移为零，不估计行走位置。无效四元数、帧名不符或缺少 150 ms 内的有效姿态与所需腰角时，停止更新 TF 并输出警告。画面可能保留上一次姿态。

安装角默认 `0,0,0`，假定 IMU 轴向已对齐上身。若不一致，用 `--imu-mount-deg R,P,Y` 指定传感器相对安装连杆的旋转角度。RViz 单独计算基座 TF。策略按下文处理原始话题，已由外部转换好的基座输入应声明为 `base_link`。

### 遥控速度

`./run.sh` 默认监听 `/dev/input/js0`。可用 `./run.sh --joystick /dev/input/js1` 或传入 `/dev/input/by-id/` 下对应的 `*-joystick` 路径。运行账号需要有设备读取权限。与 Gazebo 共用 Bumi 映射，轴 1（左摇杆上下）控制前后，轴 3（右摇杆左右）控制偏航，侧向速度为零。连上设备或使能策略后，摇杆先回中，再输入速度。

按 LB + Back（4+6）在 INIT 与 STAND 之间双向切换，间隔至少 0.8 秒。进入 POLICY 至少 0.2 秒后，按同一组合键从实测姿态插值回 STAND。运行时按 Start（7）、Home（8）或断开已连接的遥控器都会停用控制。收到停用请求后，SDK 清空 PD 目标，向当前输出的五路 CAN 发送覆盖已注册电机的 STOP，不再保持站姿或继续发送力矩。串口写入成功不能证明驱动器已经卸力。卸力时机器人可能直接倒下，实机验证前请先支撑机身并准备硬件急停。重连后需重新确认。调试 `/cmd_vel` 时可用 `./run.sh --no-joystick`。 [Gazebo 遥控操作](../sim/README.md#遥控操作)

## 脚踝解算接入点

[parallel_ankle.cpp](../src/parallel_ankle.cpp) 集中实现双曲柄、双连杆踝的正解、逆解和力矩换算。`Robot(config_path)` 在 `ankle_mode: parallel` 时自动创建左右解算器，按 URDF 关节名匹配，不依赖 YAML 顺序。其他机构仍可通过 `Robot(config_path, AnkleTransmissions{left, right})` 注入 [自定义实现](../include/minione_sdk/ankle_transmission.hpp)。Gazebo 和 MuJoCo 直接读取关节量。

### 模型与标定

[硬件 YAML](../config/minione.yaml) 保留了注释模板。**模板仅供离线调试。** 曲柄长 32 mm、上轴高度 141 mm、下轴高度 78.5 mm 来自小腿和足部 STL 的孔位估算。球心横向半距 43.15 mm 是按安装面与接头宽度推算的假设值。模型无法确认实际球心、杆长、电机 ID、编码器方向及零位，需用装配图或实测数据复核。

以踝两轴交点为原点，X 向前，Y 向左，Z 向上。零位曲柄朝后，连杆竖直。每条杆上端为 `B = (-a cos m, b, h + a sin m)`，下端为 `C = Ry(s pitch) Rx(-roll) (-a, b, 0)`。按 Minione URDF，左脚 s = −1，右脚 s = +1。若实物存在轴线偏移、杆长与轴高不同或曲柄初始倾角，应修改源码中的几何约束。

| 左右脚各自填写的字段 | 含义 |
| --- | --- |
| `crank_mm` | 曲柄长 a，同时为零位足端球心向后的距离 |
| `half_width_mm` | 横距绝对值 `abs(b)`。左上杆在 +Y，右上杆在 −Y，下杆各在另一侧 |
| `upper_height_mm`、`lower_height_mm` | 上下电机轴到踝中心的高度 h，模型假设各自等于杆长 |
| `upper_slot` | 上电机对应 `pitch` 还是 `roll` 这一行的 CAN/ID。另一行对应下电机 |
| `max_actuator_effort_nm` | 按 pitch、roll 槽顺序填写归一化执行器力矩上限。若已知原始电机侧上限，乘该槽的 `ratio`。关节侧仍使用 `max_effort_nm` |

电机归一化角 `m = direction × (raw − zero_rad) / ratio`，正向绕 +Y。关节为零时两曲柄角均应为零。纯 pitch 时两角都等于 `s × pitch`。核对纯 roll 时还需区分上下电机。每只脚只要任一踝关节允许非零力矩，就要同时设置两个正的执行器限值。

### 离线调试

从仓库根目录运行以下命令，无需连接 CAN。单元测试使用固定的示例几何，涵盖左右脚、上下电机互换、可达姿态往返、速度和加速度差分、力矩与功率、故障及限值。

```bash
./build.sh core
cmake --build build --target minione_ankle_test
./build/minione-deploy/minione_ankle_test
```

在硬件 YAML 副本中取消 `parallel_ankle` 模板的注释并设置 `ankle_mode: parallel`。可用 `./build/minione-deploy/minione_state --check-config 文件路径` 或 ROS 部署的 `./run.sh --check --config 文件路径` 检查配置。保留零力矩上限可做只读调试。检查通过仅表示配置可加载。

- `actuator_positions(pitch, roll)` 给出与零位连续的逆解，供离线对照。超出 URDF 范围或几何不可达时抛出异常。
- `joint_state()` 用两条 `|B-C|² = h²` 约束迭代求解。令 `J = ∂m/∂q`，则 `dq = J⁻¹ dm`，反馈力矩 `τq = Jᵀ τm`。两轴加速度都有效时才计算关节加速度。一轴丢失、故障、奇异、分支错误或不收敛时整对反馈失效。
- `actuator_efforts()` 在关节 PD 和限幅后求解 `Jᵀ τm = τq`。解算失败或超出执行器限值时，驱动清除整组命令。

## 文件说明

| 文件或目录 | 作用 |
| --- | --- |
| [ros_policy.hpp](ros_policy.hpp) | 声明实机策略适配器、订阅、计时与使能状态 |
| [ros_policy.cpp](ros_policy.cpp) | 实现 IMU 与速度接入、实机反馈检查、站姿过渡和策略循环 |
| [joystick.hpp](joystick.hpp) | 声明实机与仿真共用的遥控速度与按键事件 |
| [joystick.cpp](joystick.cpp) | 从 Linux joydev 读取 Bumi 遥控器，处理轴方向、回中、重连和按钮按下边沿 |
| [imu/](imu/) | Yesense 串口 IMU 驱动和协议解析 |
| [imu/yesense_imu_node.cpp](imu/yesense_imu_node.cpp) | 读取指定串口，将 IMU 样本发布为 ROS 2 标准消息 |
| [imu/yesense_protocol.hpp](imu/yesense_protocol.hpp) | 定义二进制解码器和出样字段 |
| [imu/yesense_protocol.cpp](imu/yesense_protocol.cpp) | 同步帧头、验证校验和并解析有效的传感器字段 |
