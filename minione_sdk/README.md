# Minione 21 轴部署 SDK

Minione SDK 负责五路 CAN 上 21 个关节的反馈、整组力矩控制、位置 PD、步态策略接入和零位维护。C++ 应用可直接链接 `minione_robot`。ROS 2 节点复用同一套驱动，将关节状态发布给 RViz，也可接收按关节名排列的整组力矩目标。

[三阶段控制与回放手册](../doc/Minione三阶段控制与回放.md) 介绍 Xbox 手柄按钮、真机服务、仿真话题、两个反馈层和自动记录。

## 目录

- [功能概览](#功能概览)
- [构建和快速验证](#构建和快速验证)
- [CAN 拓扑与关节配置](#can-拓扑与关节配置)
- [C++ 接口和反馈](#c-接口和反馈)
- [整组力矩与位置 PD](#整组力矩与位置-pd)
- [Locomotion 策略部署](#locomotion-策略部署)
- [Gazebo 仿真](#gazebo-仿真)
- [MuJoCo 仿真](#mujoco-仿真)
- [实机部署](#实机部署)
- [ROS 2 接口与 RViz](#ros-2-接口与-rviz)
- [零位维护](#零位维护)
- [单电机和多电机台架调试](#单电机和多电机台架调试)
- [SDK 目录和文件说明](#sdk-目录和文件说明)

## 功能概览

| 功能 | 入口 | 用途 |
| --- | --- | --- |
| 21 轴反馈 | `minione_state`、`Robot::read()` | 读取关节位置、速度、加速度、力矩、反馈有效性、电机故障和各路 CAN 错误计数 |
| 整组直接力矩 | `Robot::command_efforts()` | 提交 21 个关节侧力矩，SDK 按地址换算成电机侧力矩，每个控制周期按 CAN 通道依次发送 |
| 位置 PD 与前馈 | `Robot::set_joint()` | 一次提交所有关节的期望位置、速度、前馈力矩和增益，SDK 用最新反馈持续计算输出 |
| 步态策略 | `Policy`、`LocomotionPolicy` | 按模型顺序组织观测和动作，支持 Bumi 行走策略的 5 帧历史、355 维输入和 21 维动作 |
| Gazebo 仿真 | `sim/run_gazebo.py` | 复用实机的步态与 PD 计算，提供自由基座、脚底接触、IMU、延迟、目标与反馈日志 |
| MuJoCo 仿真 | `mujoco/run.sh` | 独立使用 MuJoCo、键盘输入和无界面速度回放，接入同一份 Minione 策略和 PD |
| ROS 2 与 RViz | `view_minione.launch.py` | 离线预览模型，或用实机编码器反馈驱动 21 轴模型。可选启用 ROS 2 整组力矩入口 |
| 软件零位标定 | `recalibrate_zero.sh`、`minione_zero` | 查询电机原始位置，将当前参考姿态写入 YAML `zero_rad` 并复验（不修改电机硬件内部零位） |
| 台架调试 | 仓库的 `example/cpp/` | 用底层 `CanPort` 或 `Robot`、`Motor` 控制指定电机，支持单电机、多电机和五路简谐运动 |

## 构建和快速验证

在仓库根目录使用 CMake 3.16 及以上和支持 C++17 的编译器构建。串口库和 YAML 解析库随仓库提供。纯 C++ 构建可独立运行，实机接入需要 HighTorque 通信板固件 v6.0.0 或以上及可访问的串口设备。

```bash
cmake -S . -B build -DMINIONE_BUILD_ROS2=OFF -DHIGHTORQUE_BUILD_DEMO=ON
cmake --build build --parallel
./build/minione-deploy/minione_state --check-config minione_sdk/config/minione.yaml
./build/minione-deploy/example_policy minione_sdk/config/minione.yaml
```

`--check-config` 离线校验并按 SDK 顺序打印 21 轴的 `CAN / ID / 关节名`。`example_policy` 使用模拟反馈和动作，打印行走策略的输入维度、腰轴位置目标和 PD 力矩。

连接实机后，关闭其他占用同一通信板的进程，再执行下面的只读查询。驱动会打印 `[CanPortN] serial -> ...`，以日志中的 SDK 编号核对接线。`minione_state` 会尝试取得完整反馈，打印一次快照后退出。通道状态异常、电机报告故障或关节反馈缺失时返回非零退出码。

```bash
./build/minione-deploy/minione_state minione_sdk/config/minione.yaml
```

在已有的 CMake 工程中，可以引入本仓库的 `minione_sdk/` 子目录。编译时保留它与仓库底层驱动、模型资源的相对布局。

```cmake
add_subdirectory(/path/to/minione_sdk/minione_sdk minione-deploy)
target_link_libraries(your_app PRIVATE minione_robot)
```

## CAN 拓扑与关节配置

关节总数为 21，电机 ID 在每条肢体上按距腰部从近到远排列。实际地址以 [minione.yaml](config/minione.yaml) 为准。

| SDK CAN 通道 | 部位 | 电机 ID 和关节顺序 |
| --- | --- | --- |
| 1 | 腰 | 1 腰 yaw |
| 2 | 右腿 | 1 髋 pitch，2 髋 roll，3 髋 yaw，4 膝 pitch，5 踝 pitch，6 踝 roll |
| 7 | 左腿 | 1 髋 pitch，2 髋 roll，3 髋 yaw，4 膝 pitch，5 踝 pitch，6 踝 roll |
| 4 | 左臂 | 1 肩 pitch，2 肩 roll，3 肩 yaw，4 肘 pitch |
| 5 | 右臂 | 1 肩 pitch，2 肩 roll，3 肩 yaw，4 肘 pitch |

关节名使用 [Minione_21dof.urdf](../assets/robot/Minione/urdf/Minione_21dof.urdf) 中的名称。YAML 的 `joints` 条目顺序即 SDK 顺序，用于 C++ 状态数组和 21 轴命令数组。策略文件可使用训练时的顺序，SDK 按名称完成映射。`getJointsIndex(name)` 返回从零开始的 SDK 下标，未知关节返回 `-1`。底层地址由 `(can, id)` 共同确定。

| 配置项 | 默认值 | 作用 |
| --- | --- | --- |
| `can_ports` | 各路 `auto` | 将逻辑 CAN 编号映射到通信板串口，支持绝对路径。参见 [串口映射与命令行覆盖](deploy/README.md#串口映射) 和 [Jetson Orin 构建](deploy/README.md#jetson-orin) |
| `period_ms` | 20 ms | 空闲时查询反馈、状态发布和 C++ 状态回调的周期，默认 50 Hz |
| `pd_period_ms` | 2 ms | 真机有有效命令时读取反馈、重算 PD 和发送力矩的周期，默认配置为 500 Hz。旧配置缺此项时沿用其 `period_ms` |
| `feedback_timeout_ms` | 150 ms | 单轴反馈的新鲜度上限，超过后标记不可用 |
| `command_timeout_ms` | 200 ms | 已提交命令的有效时长，部署程序需要持续刷新 |
| `ankle_mode` | `unconfigured` | 确认独立驱动后可设为 `direct`。使用内置双连杆解算时设置为 `parallel` 并填写 [左右踝参数](deploy/README.md#脚踝解算接入点) |
| `joints.<name>.can` / `id` | 每轴必填 | SDK 通道和通道内电机 ID。每个地址只分配给一个关节 |
| `direction` | `+1` | 电机侧坐标到关节侧坐标的正方向，取 `+1` 或 `-1` |
| `zero_rad` | `0` rad | 与关节零角度对应的电机侧原始位置 |
| `ratio` | `1` | 电机侧反馈转角与关节转角的比值，必须大于零 |
| `max_effort_nm` | `0` N·m | 关节侧命令力矩的绝对值上限，按实机确认值设置 |

调用 `robot.read_feedback()` 可同时取得 `motors[i]` 的原始 CAN 数据与 `joints[i]` 的关节反馈。前者包含 CAN 编号、ID、时间戳和原始状态。旧的 `read()` 和 `read_hardware_status().motor_data` 仍提供关节量。ROS 2 分别使用 `/minione/motor_states` 和 `/joint_states`。

以下换算发生在后台控制循环。新加入的机构解算位于标定换算与关节 PD 之间，当前透传。力矩换算采用理想传动比，若驱动反馈已在关节输出轴，比例取 `1`。

```text
q                    = direction * (motor_position - zero_rad) / ratio
dq                   = direction * motor_velocity / ratio
effort               = direction * motor_torque * ratio
motor_torque_command = direction * joint_effort_command / ratio
```

## C++ 接口和反馈

`minione::Robot` 构造时加载 YAML、创建通道并启动后台循环。`minione::LowController` 是同一类型的别名，便于沿用 Bumi 风格的调用。

| 接口 | 行为 |
| --- | --- |
| `minione::load_config(path)` | 离线读取配置，检查配置数量、唯一名称、地址和数值范围 |
| `robot.config().joints` | 读取 SDK 顺序的关节配置列表 |
| `robot.getJointsIndex(name)` | 按关节名查 SDK 下标 |
| `robot.read()` | 读取 SDK 顺序的 `JointState` 列表 |
| `robot.read_buses()` | 读取各 CAN 通道的状态、接收错误数和发送错误数 |
| `robot.read_hardware_status()` | 一次取得 `motor_data` 和 `can_data` 快照 |
| `robot.subscribe_robot_hardware_status(callback)` | 在独立状态线程按配置周期回调。传入空回调可取消订阅，已开始执行的回调会继续完成 |
| `robot.command_efforts(effort_nm)` | 提交固定顺序的 21 个关节力矩 |
| `robot.set_joint(motorcmd)` | 提交固定顺序的 21 个位置 PD / 前馈命令 |
| `robot.stop()` | 清除已提交的控制目标，并尝试向本 SDK 正在进行力矩控制的电机发送停止帧 |
| `minione::compute_joint_torque(command, state, max_effort_nm)` | 纯计算接口，用于离线校验单轴 PD 结果和力矩限幅 |

普通读取和状态订阅提供同一组反馈，字段名分别采用 `JointState` 与 Bumi 风格的 `MotorState`。

| 含义 | `JointState` | `MotorState` |
| --- | --- | --- |
| 位置，rad | `position_rad` | `pos` |
| 速度，rad/s | `velocity_rad_s` | `vel` |
| 加速度，rad/s² | `acceleration_rad_s2` | `acc` |
| 力矩，N·m | `effort_nm` | `tau` |
| 电机故障码 | `fault` | `error` |
| 反馈和加速度有效性 | `valid`、`acceleration_valid` | `valid`、`acceleration_valid` |
| SDK 关节下标 | 数组下标 | `motor_id` 与数组下标一致 |

位置、速度和力矩来自电机回传。加速度由同一电机的两次有效速度反馈做差分，时间间隔取底层接收时间。首帧、断流恢复后的首帧，以及故障或无效反馈之间的样本没有可用加速度。控制程序应同时检查 `valid` 和电机故障码，并在使用加速度前检查 `acceleration_valid`。CAN 状态可用于诊断通道整体是否正常，`0` 表示正常，`-1` 表示未知，`1`、`2`、`3` 分别对应错误警告、被动错误和总线关闭。 [底层协议状态](../include/serial_struct.h)

## 整组力矩与位置 PD

### 直接下发力矩

`command_efforts()` 接收 `std::vector<double>`，长度为 21。每项为该关节的目标力矩，单位 N·m。输入中存在非有限值、超出该轴配置限值或长度错误时，命令会被拒绝，并清除上一条待执行的控制命令。

### 位置、速度、前馈和增益

`set_joint()` 接收 `MotorCommands`，即 21 个 `MotorCmd`。每周期使用最新的关节测量值 `q` 和 `dq`。

| 字段 | 含义 |
| --- | --- |
| `pos` | 期望关节位置，rad |
| `vel` | 期望关节速度，rad/s。静态目标常填 0 |
| `tau` | 前馈力矩，N·m。纯 PD 时填 0 |
| `kp` | 位置增益，N·m/rad，取非负值 |
| `kd` | 速度增益，N·m·s/rad，取非负值 |
| `motor_id` | 可选的 SDK 关节下标，设为 `-1` 时由数组下标决定。显式填写时必须与数组下标一致 |

```text
tau_joint = tau + kp * (pos - q) + kd * (vel - dq)
tau_cmd   = clamp(tau_joint, -max_effort_nm, max_effort_nm)
```

SDK 将 `tau_cmd` 转换为电机侧力矩，按通道将一轮目标写入发送缓冲区后发帧。若用 `set_joint()` 提交纯直接力矩，可把 `kp` 和 `kd` 设为零，再填入 `tau`。`set_joint()` 对合成输出做限幅，`command_efforts()` 对超限的输入直接报错。位置目标和速度目标的机械可达范围由部署程序负责核对。

### 命令生效与停止

实机接受控制需要 21 轴反馈有效且无电机故障、所有配置通道正常，以及至少一轴配置了已确认的正力矩上限。仓库默认每轴上限为零，适合读反馈和验证映射。每轴上限为零时，该轴的允许输出为零力矩。

控制程序要在 `command_timeout_ms` 内刷新整组目标。命令过期、反馈失效或通道出现故障时，SDK 清除当前目标并尝试发送停止帧。中断后，两个 `set_joint()` 重载与 `command_efforts()` 都拒绝新命令。检查故障后显式调用 `stop()` 清除中断，确认 `output_interrupted()` 为 false 再提交全新目标。停止帧写入失败会锁定本进程的输出。实机运动前确认方向、参考姿态和允许的机械行程，支撑机构并保证急停可用。软件停止依赖通信链路。 [机器人调试与维护防护](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4)

## Locomotion 策略部署

真机、Gazebo 和 MuJoCo 从 ONNX 元数据读取下表五项，`OnnxLocomotionModel::config()` 返回实际使用的 21 轴参数。策略 YAML 用来核对关节顺序，数值不一致时打印差异并使用模型值。单独使用 C++ 的 `Policy` 仍可自行提供配置。模型与 IMU 坐标系的对应关系见[部署说明](deploy/README.md#策略参数与-imu-坐标系)。

策略配置与实机 CAN 配置分开。调用 `load_policy_config(path)` 读取模型对应的 YAML，可在顶层填写，也可使用 Bumi 风格的 `run` 段。以下字段各填写 21 项，顺序与模型的关节输入和动作输出一致。

| 策略字段 | 作用 |
| --- | --- |
| `joint_names` | Minione 的 21 个关节名，用于从训练顺序映射到 SDK 顺序 |
| `default_joint_pos` | 模型的默认关节姿态，单位 rad |
| `action_scale` | 动作转换成关节角度偏移时的系数 |
| `joint_stiffness` | 每轴的位置增益 `kp` |
| `joint_damping` | 每轴的速度增益 `kd` |

`Policy::compute_observation()` 返回按模型顺序排列的 `q - default_joint_pos` 和 `dq`。`Policy::compute_command()` 用 `default_joint_pos + action_scale * action` 生成位置目标，填入增益，返回 SDK 顺序的 `MotorCommands`。构造时会核对关节名、重复项和增益。

### Bumi 行走观测格式

`LocomotionPolicy` 在 `Policy` 之上实现 Bumi 行走策略的观测排列和历史堆叠。以下是单帧 71 维向量中，从零开始的索引。

| 索引 | 维数 | 内容 |
| --- | --- | --- |
| 0–2 | 3 | 前向速度、侧向速度、偏航速度指令 |
| 3–5 | 3 | 机体系角速度 XYZ，rad/s |
| 6–7 | 2 | 机体 roll、pitch，rad |
| 8–28 | 21 | 相对默认姿态的关节位置 |
| 29–49 | 21 | 关节速度 |
| 50–70 | 21 | 上一轮经裁剪的模型动作 |

历史按从旧到新的顺序保存 5 帧，推理输入为 `1 × 355` 的 float，输出为 21 个动作。第一次推理时用首帧填满历史，上一轮动作初始化为零。真机由 ROS 定时器按 `policy_period_ms`（默认 20 ms）调用 `LocomotionRunner::step()`。两次推理之间，硬件线程按 `pd_period_ms` 使用最近的目标和最新反馈重算力矩。仿真在每个控制时刻调用 `LocomotionRunner::update()`，由仿真时间决定何时推理。

`LocomotionConfig` 在 C++ 构造时提供速度指令缩放、前向速度上限和裁剪阈值。默认按参考 Bumi 调用约定缩放三个速度输入，系数为 `0.5 / 0.5 / 1.0`，前向上限为 `1.5`，观测和动作的绝对值裁剪阈值均为 `18`。`step()` 还应用 Bumi 的前向与偏航死区。部署程序负责从指令源和 IMU 取得对应物理量，并通过 `infer` 提供模型推理。

```cpp
#include "minione_sdk/lowcontroller.hpp"
#include "minione_sdk/policy.hpp"
#include <exception>

minione::LowController ctrl(robot_config_path);
minione::LocomotionPolicy policy(ctrl.config(), minione::load_policy_config(policy_config_path));

// 在推理循环中执行。locomotion_input 来自速度指令和 IMU。
// infer 接收 355 个 float，返回 minione::JointValues。
try {
    const auto motorcmd = policy.step(ctrl.read_hardware_status(), locomotion_input, infer);
    ctrl.set_joint(motorcmd);
} catch (const std::exception&) {
    ctrl.stop();
    policy.reset();
    throw;
}
```

暂停或重新进入策略时调用 `reset()`，下一帧会重新填充历史。观测或推理失败时，`step()` 会重置历史并抛出异常。上述代码是接入片段，完整的离线演示在 [example_policy.cpp](../example/cpp/example_policy.cpp)。

如需与 Gazebo 使用同一套推理时序，部署程序可构造 `LocomotionRunner`，每次提交状态时传入单调时钟时长、最新关节反馈、速度指令和 `BaseImu`。Runner 负责四元数转换、倾倒判断和推理目标复用。`MINIONE_BUILD_ONNX=ON` 构建的 `minione_onnx` 提供 `OnnxLocomotionModel::infer()`，可把同一推理适配器接到仿真和实机。

## Gazebo 仿真

Gazebo Harmonic 使用 Minione 的 21 轴 URDF 和名义站姿，提供模拟关节、机体 IMU 和脚底接触反馈。Gazebo 插件与实机驱动共用 `minione_control` 中的步态处理和整组 PD 计算，也共用 Bumi 遥控速度映射。默认仿真物理步长 0.5 ms（2000 Hz），策略周期 20 ms，目标延迟 9 ms。支持按住 `Ctrl+Shift+R` 提起、松开后自然落下、关节正弦、固定基座、带坡道的地面、策略切换及 CSV 日志。 [仿真构建、遥控与话题](sim/README.md)

## MuJoCo 仿真

`mujoco/` 独立组织编译、启动、物理模型适配、输入和窗口。运行时把 Minione MJCF 转为 21 轴力矩模型，直接使用同一个 SDK 推理与关节控制库。窗口通过键盘控制前后、横移和转向，无界面测试通过命令行指定速度与时长。 [MuJoCo 构建、按键和回放](mujoco/README.md)

Gazebo 和 MuJoCo 均在构建时从 `minione.py` 导出同一组仿真限值。位置硬限位采用配置引用的 21 轴 URDF，速度与力矩限值采用执行器的 `velocity_limit_sim` 和 `effort_limit_sim`。`soft_joint_pos_limit_factor = 0.9` 描述训练的软范围。 [配置源](../assets/robot/Minione/minione.py)

## 实机部署

仅连接 IMU 时，在根目录运行 `./run.sh --imu-only`。该模式使用同一套 C++ 串口驱动并独立发布 IMU 话题，不启动机器人节点。设备选择、固定安装角和单位见 [单独检查 IMU](deploy/README.md#单独检查-imu)。

从仓库根目录运行 `./run.sh` 加载项目自带的 Minione 权重和配置，读取硬件反馈并等待使能。使用 `--feedback-only` 仅启动反馈，或同时传入 `--model` 和 `--policy-config` 调试其他兼容策略。策略适配器接收 ROS 2 IMU 和 Bumi 遥控速度，使用与 Gazebo 相同的 ONNX、观测和 PD 组件。脚踝接入点位于 CAN 反馈转换之后、关节力矩回写之前，接口可接受实际机构的左右脚踝解算器。 [启动、遥控、IMU 和踝解算说明](deploy/README.md)

## ROS 2 接口与 RViz

加载可用的 ROS 2 环境后，从仓库根目录构建和加载工作区。

```bash
colcon build --base-paths minione_sdk --packages-select minione_sdk --cmake-args -DMINIONE_BUILD_ROS2=ON
source install/setup.bash
```

离线预览由 `joint_state_publisher` 提供模型初始关节位置。实机预览由 `minione_node` 读取通信板并发布关节状态。启动不同模式前，应关闭原来在同一 ROS 域发布 Minione 关节状态的进程，以便明确每个画面使用的反馈来源。

```bash
# 离线模型预览
ros2 launch minione_sdk view_minione.launch.py

# 上身 IMU 预览，腰角和其他关节使用默认值，不连接 CAN
./run.sh --imu-only --rviz --imu-frame waist_yaw_link

# 实机反馈预览，保持力矩接收关闭
ros2 launch minione_sdk view_minione.launch.py hardware:=true allow_effort:=false \
  config:="$(realpath minione_sdk/config/minione.yaml)"
```

| Launch 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `hardware` | `false` | `false` 使用离线关节状态发布器，`true` 启动 Minione 实机节点 |
| `allow_effort` | `false` | 在实机节点中配置力矩订阅和使能服务 |
| `rviz` | `true` | 是否打开 RViz 窗口。根目录 `./simulation.sh` 和 `./run.sh` 在图形环境默认打开，可加 `--no-rviz` 关闭 |
| `gazebo` | `false` | Gazebo 入口自动指定为 `true`，使用仿真时钟、关节反馈及基座位姿，不启动实机节点或默认关节发布器 |
| `imu_tf` | `false` | 由 IMU 姿态发布 `world → base_link`，并将 RViz 固定坐标系切到 `world` |
| `imu_frame` | `waist_yaw_link` | 整机 IMU 数据的来源坐标系。外部已补偿的基座话题用 `base_link` |
| `close_with_rviz` | `false` | 关闭窗口时退出本次预览。根目录脚本的 IMU 预览和反馈预览会开启 |
| `config` | 安装目录内的 `config/minione.yaml` | 实机节点使用的关节 YAML。修改源码配置后，显式传入该文件的绝对路径可直接使用修改值 |

| 话题或服务 | 类型或发布者 | 作用 |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | 提供关节名、位置、速度和力矩。实机节点发布当前有效的关节 |
| `/dynamic_joint_states` | `control_msgs/msg/DynamicJointState` | 按关节名发布位置、速度、力矩和故障值。加速度有效时提供 `acceleration` |
| `/robot_description` | `robot_state_publisher` | 发布 URDF，供 RViz 加载 link 和网格 |
| `/tf`、`/tf_static` | `robot_state_publisher` | 将关节状态和 URDF 变成运动 link 与固定 link 的坐标变换 |
| `/minione/effort_command` | `sensor_msgs/msg/JointState` | 可选的整组力矩入口，按关节名匹配。每条消息填写使能后严格递增的新鲜 `header.stamp`、21 个唯一的关节名和对应的 `effort`，位置和速度数组留空 |
| `/minione/set_effort_enabled` | `std_srvs/srv/SetBool` | 可选的力矩开关。传 `data: true` 时检查上限和反馈，再决定是否使能。传 `data: false` 时停机并禁用 |

离线 RViz 的固定坐标系为 `base_link`。启用 [IMU 姿态显示](deploy/README.md#rviz-上身-imu-和关节反馈) 后，固定坐标系改为 `world`。实机预览可用 `ros2 topic echo /joint_states --once` 核对角度。若 ROS 2 力矩消息不符合要求，节点会停止当前控制并关闭力矩接收。位置 PD 和策略部署通过 C++ `set_joint()` 接入。 [ROS 2 JointState 定义](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/JointState.msg) · [Robot State Publisher](https://index.ros.org/p/robot_state_publisher/)

## 零位维护

移动到已有零位时，给目标关节下发关节角 `0`，电机按当前 `zero_rad` 偏置回到机器人参考姿态。整机命令行标零工具 `recalibrate_zero.sh` / `minione_zero` **不修改电机固件内部硬件零位**，而是将当前静止姿态下的电机原始角度写入 YAML 配置中的 `zero_rad` 字段（`q_joint = direction * (q_motor_raw - zero_rad) / ratio`），与 [Joint Studio](../joint_studio/README.md) 保持一致，掉电不丢零。

标定前退出占用通信板的控制程序，把机构固定在已确认的参考姿态，先只读查看所选范围的当前电机原始位置与偏置。目标参数支持 `all`（全部 21 轴）、CAN 通道号（如 `7`）或单个关节名（如 `waist_yaw_joint`）：

```bash
./minione_sdk/scripts/recalibrate_zero.sh minione_sdk/config/minione.yaml 7 | tee before_can7_zero.log
```

加 `--apply` 才会把新的 `zero_rad` 原子写入 YAML 文件。执行前校验无故障且静止（`|vel| ≤ 0.03 rad/s`），写入后重新读取并复验标定后的关节角在 `±0.02 rad` 内：

```bash
# 按 CAN 通道标定（例如 CAN 7 左腿）
./minione_sdk/scripts/recalibrate_zero.sh minione_sdk/config/minione.yaml 7 --apply

# 或按单个关节名标定
./minione_sdk/scripts/recalibrate_zero.sh minione_sdk/config/minione.yaml waist_yaw_joint --apply

# 或一次标定全部 21 轴
./minione_sdk/scripts/recalibrate_zero.sh minione_sdk/config/minione.yaml all --apply
```

脚本不会向电机发送硬件清零指令；默认的只读查询可作为标定前记录。用 `MINIONE_ZERO_BIN` 可以为自定义构建目录指定 `minione_zero` 的路径。

## 单电机和多电机台架调试

底层 C++ 示例保存在仓库的 [example/cpp/](../example/cpp/README.md)。需要直接检查某一路 CAN 时，用 `canport_*` 系列在源码指定通道和电机 ID。需要按 YAML 管理一台或多台电机时，用 `motors_*` 系列并修改 `robot_param/robot_config.yaml` 指向实际拓扑。常用功能包括反馈查询、往复运动、移动到现有零位和重标零。五路简谐示例另外使用 `motors_sine_5can.yaml` 的通道、ID 和行程范围。

```bash
# 离线检查五路简谐示例的配置
./build/motors_sine_5can --dry-run robot_param/motors_sine_5can.yaml

# 从 build 目录启动默认单电机配置的只读反馈
(cd build && ./motors_feedback)
```

整机策略程序、ROS 2 实机节点、标零工具和台架示例应依次使用同一通信板的串口。切换程序时先让当前程序退出。

## SDK 目录和文件说明

路径相对于本 README 所在的 `minione_sdk/`。根目录还提供 [仓库目录索引](../README.md#仓库目录和文件)，可查底层驱动、C++ 示例、台架配置和机器人模型资源。

| 目录或文件 | 作用 |
| --- | --- |
| `minione_sdk/` | 21 轴整机 SDK 与 ROS 2 包的根目录 |
| [CMakeLists.txt](CMakeLists.txt) | 构建整机驱动、共用控制库、反馈与零位工具。按选项构建 Gazebo、ONNX、策略示例和 ROS 2 节点，安装 ROS 2 模型和配置 |
| [package.xml](package.xml) | ROS 2 包清单，声明 `ament_cmake`、消息、节点、启动和 RViz 的依赖 |
| [README.md](README.md) | 本文，说明部署方式、关节映射、接口调用和源码位置 |
| [config/](config/) | 实机整机配置 |
| [config/minione.yaml](config/minione.yaml) | 定义 21 轴的 CAN / ID、方向、零位偏置、传动比和力矩上限，以及控制、反馈与命令的时间参数 |
| [policy/](policy/) | 实机与 Gazebo 共用的 Minione 步态权重及配套参数 |
| [policy/policy.onnx](policy/policy.onnx) | 项目发布的 Minione 步态模型，接收 355 个观测并输出 21 个关节动作 |
| [policy/locomotion.yaml](policy/locomotion.yaml) | 从 ONNX 元数据取出的关节顺序、名义姿态、动作缩放和 PD 增益 |
| [include/](include/) | 供 SDK 调用方使用的公开头文件根目录 |
| [include/minione_sdk/](include/minione_sdk/) | 用于 `#include "minione_sdk/..."` 的公开接口目录 |
| [include/minione_sdk/robot.hpp](include/minione_sdk/robot.hpp) | 声明整机配置、状态、力矩和 PD 命令类型，提供 `Robot`、状态订阅和单轴力矩计算接口 |
| [include/minione_sdk/lowcontroller.hpp](include/minione_sdk/lowcontroller.hpp) | 提供 Bumi 风格的 `LowController` 类型名，与 `Robot` 共用实现 |
| [include/minione_sdk/policy.hpp](include/minione_sdk/policy.hpp) | 声明策略配置、通用 `Policy`、步态输入输出和 `LocomotionPolicy` |
| [include/minione_sdk/onnx_policy.hpp](include/minione_sdk/onnx_policy.hpp) | 声明可复用的 C++ ONNX 步态推理接口 |
| [include/minione_sdk/transmission.hpp](include/minione_sdk/transmission.hpp) | Minione 执行器到关节的状态映射和逆向力矩映射，当前为恒等映射 |
| [include/minione_sdk/stages.hpp](include/minione_sdk/stages.hpp) | 声明三阶段状态、事件与姿态过渡接口 |
| [include/minione_sdk/recorder.hpp](include/minione_sdk/recorder.hpp) | 定义控制帧标签、推理和力矩记录入口 |
| [include/minione_sdk/ankle_transmission.hpp](include/minione_sdk/ankle_transmission.hpp) | 声明成对的踝反馈与力矩回映射接口 |
| [src/parallel_ankle.cpp](src/parallel_ankle.cpp) | 双连杆踝正逆解、雅可比和双向力矩换算 |
| [include/minione_sdk/simulation_limits.hpp](include/minione_sdk/simulation_limits.hpp) | 声明两套仿真共用的 21 轴位置、速度与力矩限值 |
| [src/](src/) | SDK 库、ROS 2 节点和命令行工具的实现 |
| [src/config.cpp](src/config.cpp) | 读取和校验整机 YAML，按配置顺序保存关节并实现名称查询 |
| [src/stages.cpp](src/stages.cpp) | 实现 INIT、STAND、POLICY 的切换条件、按实测起点线性插值和连续到位检查 |
| [src/recorder.cpp](src/recorder.cpp) | 用独立队列和后台线程保存推理、控制、反馈与模型快照 |
| [src/replay.cpp](src/replay.cpp) | 离线复算策略、目标、PD 与直接驱动发送值，检查完整性 |
| [src/control.cpp](src/control.cpp) | 实机与仿真共用的单轴、整组 PD 与力矩限幅 |
| [src/robot.cpp](src/robot.cpp) | 建立各路 CAN，循环查询状态、计算加速度、校验命令、计算 PD、限幅和发送力矩。负责状态线程、超时和停止处理 |
| [src/policy.cpp](src/policy.cpp) | 读取策略 YAML，映射模型与 SDK 顺序，将动作转换为位置目标，并实现 5 帧步态观测、裁剪和历史复位 |
| [src/onnx_policy.cpp](src/onnx_policy.cpp) | 校验 ONNX 张量，读取模型关节、增益、缩放与 IMU 帧，执行 CPU 推理 |
| [src/simulation_limits.cpp](src/simulation_limits.cpp) | 读取构建时从 Minione 模型配置导出的限值，按 SDK 关节顺序校验和组织 |
| [src/ros_node.cpp](src/ros_node.cpp) | 构建为 `minione_node`。发布 ROS 2 关节状态，并处理可选的力矩订阅和使能服务 |
| [src/state.cpp](src/state.cpp) | 构建为 `minione_state`。提供离线映射检查和一次性实机反馈快照 |
| [src/zero.cpp](src/zero.cpp) | 构建为 `minione_zero`。实现按全部/CAN 通道/单关节查询原始位置、检查静止、写入 YAML `zero_rad` 软件零偏并复验（不修改电机硬件零位） |
| [launch/](launch/) | ROS 2 启动文件目录 |
| [launch/view_minione.launch.py](launch/view_minione.launch.py) | 加载 21 轴 URDF、处理安装后的网格路径，启动 TF 发布器，并根据参数选择模拟状态或实机反馈及 RViz |
| [rviz/](rviz/) | RViz 显示配置目录 |
| [rviz/minione.rviz](rviz/minione.rviz) | 定义固定参考系、URDF 来源、RobotModel、网格、视角和窗口尺寸 |
| [tests/](tests/) | 不连接硬件的集成测试 |
| [tests/run.sh](tests/run.sh) | 加载 ROS 2 工作区并运行虚拟设备测试 |
| [tests/deployment.py](tests/deployment.py) | 模拟五路 CAN 和 IMU，检查状态、服务切换、故障停用和回放 |
| [scripts/](scripts/) | 维护和回放脚本入口 |
| [scripts/replay.py](scripts/replay.py) | 解析会话位置、调用复算程序并在独立 ROS 域播放 RViz 反馈 |
| [scripts/minione-rviz](scripts/minione-rviz) | Orin 宿主机 RViz 入口，选择离线、仅 IMU 或实机关节与 IMU 联合预览 |
| [scripts/recalibrate_zero.sh](scripts/recalibrate_zero.sh) | 在安装目录或 CMake 构建目录寻找 `minione_zero` 并转发参数，支持指定自定义可执行文件 |
| [scripts/environment.sh](scripts/environment.sh) | 根目录脚本共用的仓库路径和 ROS 2 / Gazebo 环境选择 |
| [deploy/](deploy/) | 共用遥控输入、实机步态运行与传感器适配 |
| [deploy/README.md](deploy/README.md) | 实机启动、使能条件和脚踝传动接入方法 |
| [deploy/joystick.hpp](deploy/joystick.hpp) | 声明共用的 Linux 遥控器输入和按键事件接口 |
| [deploy/joystick.cpp](deploy/joystick.cpp) | 非阻塞读取 joydev、按 Bumi 映射速度，并处理按键边沿、回中和重连 |
| [deploy/ros_policy.hpp](deploy/ros_policy.hpp) | 声明实机策略适配器和 ROS 2 输入接口 |
| [deploy/ros_policy.cpp](deploy/ros_policy.cpp) | 实现 IMU 及时性检查、速度输入、就绪检查、站姿过渡与步态调度 |
| [deploy/imu/](deploy/imu/) | Yesense 串口 IMU 驱动 |
| [deploy/imu/imu_orientation_tf.cpp](deploy/imu/imu_orientation_tf.cpp) | 读取 IMU 四元数，按安装位置补偿腰角，发布整机姿态 TF |
| [deploy/imu/yesense_imu_node.cpp](deploy/imu/yesense_imu_node.cpp) | 读取串口，应用固定安装旋转，发布标准 ROS 2 IMU 消息，支持独立监测 |
| [deploy/imu/yesense_protocol.hpp](deploy/imu/yesense_protocol.hpp) | 声明 IMU 解码器与样本字段 |
| [deploy/imu/yesense_protocol.cpp](deploy/imu/yesense_protocol.cpp) | 解码并校验 Yesense 二进制数据帧 |
| [sim/](sim/) | Gazebo Harmonic 的源码、世界、姿态配置和启动入口 |
| [sim/README.md](sim/README.md) | 仿真构建、模式操作和诊断话题说明 |
| [sim/CMakeLists.txt](sim/CMakeLists.txt) | 构建 Gazebo 原生系统插件与速度指令工具 |
| [sim/gazebo_system.cpp](sim/gazebo_system.cpp) | 将 Gazebo 反馈接入共用步态与 PD，处理延迟、切换控制模式并发布诊断 |
| [sim/minione_shortcuts.cpp](sim/minione_shortcuts.cpp) | 监听 Gazebo 快捷键，向仿真系统发送提起和释放请求 |
| [sim/MinioneShortcuts.qml](sim/MinioneShortcuts.qml) | 提供按住提起、松开释放的窗口按钮 |
| [sim/minione_shortcuts.qrc](sim/minione_shortcuts.qrc) | 将快捷键面板打包进 Gazebo GUI 插件 |
| [sim/run_gazebo.py](sim/run_gazebo.py) | 将 21 轴 URDF 转成完整的 SDF 世界，添加脚底传感器，管理 Gazebo 和 RViz 进程 |
| [sim/rviz_bridge.py](sim/rviz_bridge.py) | 将 Gazebo 关节状态和基座位姿单向转发给 ROS 2，同步发布仿真时钟 |
| [sim/minione_world.sdf](sim/minione_world.sdf) | 定义地面、重力、光照、物理步长和 GUI 相机 |
| [sim/standing.yaml](sim/standing.yaml) | 仿真默认姿态和保持增益 |
| [sim/sim_command.cpp](sim/sim_command.cpp) | 在 Gazebo Transport 上连续发送一组速度目标 |
| [mujoco/](mujoco/) | 独立 MuJoCo 仿真及本地输入 |
| [mujoco/README.md](mujoco/README.md) | MuJoCo 依赖、编译、窗口操作和回放说明 |
| [mujoco/CMakeLists.txt](mujoco/CMakeLists.txt) | 构建 MuJoCo 可执行程序并链接共用控制库 |
| [mujoco/build.sh](mujoco/build.sh) | 从独立构建目录编译 MuJoCo |
| [mujoco/run.sh](mujoco/run.sh) | 启动 MuJoCo 窗口或无界面回放 |
| [mujoco/environment.sh](mujoco/environment.sh) | 选择 MuJoCo 本地环境和构建目录 |
| [mujoco/main.cpp](mujoco/main.cpp) | 处理仿真命令行和无界面步进 |
| [mujoco/simulation.hpp](mujoco/simulation.hpp) | 声明 MuJoCo 仿真状态和控制接口 |
| [mujoco/simulation.cpp](mujoco/simulation.cpp) | 适配 MJCF、反馈、仿真控制及 CSV 采样 |
| [mujoco/viewer.cpp](mujoco/viewer.cpp) | 处理键盘速度、相机、渲染和仿真时间推进 |
