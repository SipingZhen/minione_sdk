# Minione 部署 SDK

面向 Minione 21 轴机器人的 C++ 部署仓库。负责五路 CAN 的反馈和力矩控制，提供 Bumi 行走策略的 C++ 接口、Gazebo 仿真、ROS 2、RViz、零位维护和台架示例。

[**项目全面使用指南**](doc/项目全面使用指南.md)汇总了整个项目的分层架构、单 USB 通信拓扑、各模块位置与用法（含 [Joint Studio 3D 交互标零工具](joint_studio/README.md)）及全仓分模块文档链接。[整机 SDK 使用手册](minione_sdk/README.md)包含完整的配置、接口、部署流程和 [SDK 逐文件说明](minione_sdk/README.md#sdk-目录和文件说明)。本页给出上手顺序和整个仓库的文件索引。

## 部署入口

实机可按启动参数选择 IMU 和五路电机串口。参见 [串口映射](minione_sdk/deploy/README.md#串口映射) 和 [Jetson Orin ARM64 环境配置](doc/Jetson-Orin-ARM64环境配置.md)。

在仓库根目录执行。

```bash
./build.sh
./simulation.sh
./run.sh
```

| 脚本 | 作用 |
| --- | --- |
| [build.sh](build.sh) | 编译 C++ SDK、Gazebo 插件、ONNX 和 ROS 2 实机程序。可选 `core`、`sim` 或 `real` 分别编译 |
| [simulation.sh](simulation.sh) | 同时打开 Gazebo 和 RViz 2，机器人仰卧在地面，输出停用。聚焦 Gazebo 窗口并按住 `Ctrl+Shift+R` 提起，用手柄 `7 → 4+6 → 4+2` 依次归零、站立和进入策略，松开快捷键后自然落下 |
| [run.sh](run.sh) | 默认打开 RViz 2 显示真实关节反馈，加载 Minione 步态策略并等待显式使能。用 `--feedback-only` 只读取反馈 |
| [replay.sh](replay.sh) | 离线复算最近一次记录的观测、动作和力矩。`./replay.sh sim --rviz` 显示仿真反馈 |
| [run.sh --imu-only](run.sh) | 仅启动 IMU，显示姿态、角速度、加速度和通信质量，不打开 CAN。见 [IMU 检查与安装方向](minione_sdk/deploy/README.md#单独检查-imu) |

两个入口共用 [RViz 配置](minione_sdk/rviz/minione.rviz)。临时不显示 RViz 时，执行 `./simulation.sh --no-rviz` 或 `./run.sh --no-rviz`。`./simulation.sh --headless` 和 `./run.sh --check` 默认不打开窗口。仿真反馈使用独立的本机 ROS 域 107，真机沿用当前 ROS 环境。

本机已准备 `build/minione-gazebo-env` 和 `build/minione-deploy-env`，脚本会分别加载。使用其他已安装环境时，可设置 `MINIONE_GAZEBO_ENV`、`MINIONE_ROS_ENV` 指向相应 Conda 前缀，也可从已加载对应依赖的 Shell 执行。自定义 CMake 包前缀可用 `MINIONE_CMAKE_PREFIX_PATH`。 [Gazebo 依赖准备](minione_sdk/sim/README.md#构建)

在新的 Ubuntu 22.04 主机上可用下面的命令准备 ROS 2 和 ONNX 环境。

```bash
conda create --prefix "$PWD/build/minione-deploy-env" --override-channels \
  --strict-channel-priority -c conda-forge -c https://prefix.dev/robostack-humble \
  ros-humble-ros-base ros-humble-rviz2 ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher ros-humble-control-msgs onnxruntime-cpp \
  compilers cmake ninja colcon-common-extensions 'libsystemd0<258'
```

实机策略启动时保持禁用，当前默认配置可查 21 轴反馈。仿真和实机从 [Minione ONNX](minione_sdk/policy/policy.onnx) 读取名义角、action_scale、Kp 和 Kd，用 [策略 YAML](minione_sdk/policy/locomotion.yaml) 校验关节顺序。当前策略使用基座观测，整机默认腰部 IMU。见[坐标系与调试说明](minione_sdk/deploy/README.md#策略参数与-imu-坐标系)。实际使能、IMU 接入和踝传动标定流程见 [实机部署说明](minione_sdk/deploy/README.md)。

两个入口默认读取 `/dev/input/js0`。左摇杆上下控制前后，右摇杆左右控制转向。使用 `--joystick /dev/input/js1` 可选择其他设备，使用 `--no-joystick` 可切换到对应的命令话题。 [Gazebo 遥控操作](minione_sdk/sim/README.md#遥控操作)

## 三阶段控制与回放

共享的操作流程为 INIT 自检 → 按 Start（7） 确认归零 → 到位后按 LB + Back（4+6） 进入 STAND → 站稳后按 LB + X（4+2） 进入 POLICY。LB + Back（4+6）在 INIT 和 STAND 之间切换，在 POLICY 中按则返回 STAND。运行中按 Start（7）或 Home（8） 停用。组合键先按住 LB（4）。归零只移动到关节 0 rad，保留编码器标定。默认配置尚未确认脚踝和力矩上限，真机不会自动运动。

真机默认记录在 `logs/real`，Gazebo 和 MuJoCo 在 `logs/sim`，可用 `--no-record` 关闭。运行 `./replay.sh` 离线检查最新记录，或用 `./replay.sh sim --rviz --speed 0.5` 半速查看仿真。详见 [三阶段操作、日志字段与回放](doc/Minione三阶段控制与回放.md)。

## 功能和使用入口

| 任务 | 入口 | 运行内容 |
| --- | --- | --- |
| 核对关节映射 | `minione_state --check-config` | 离线校验 21 轴配置，打印每个关节的 CAN 通道与 ID |
| 查看整机反馈 | `minione_state` 或 C++ `Robot::read()` | 读取 21 轴的位置、速度、加速度、力矩、电机故障和各路 CAN 错误计数 |
| 下发整组力矩 | C++ `command_efforts()` 或 ROS 2 `/minione/effort_command` | 接收关节侧力矩，换算为电机侧输出，按 CAN 通道发送 |
| 使用位置 PD | C++ `set_joint()` | 每轮根据目标角度、速度、前馈力矩和增益计算各轴力矩，并按实机配置限幅 |
| 部署行走策略 | `./run.sh`、C++ `LocomotionRunner` | 读取实时关节和 IMU，使用 Minione 权重和 `355 → 21` 推理接口，可显式选择其他兼容模型 |
| 上机前仿真 | `minione_sdk/sim/run_gazebo.py` | 加载带 IMU 与脚底接触的 21 轴物理模型，共用策略和 PD 力矩计算，支持平地、坡道、固定基座和日志 |
| MuJoCo 仿真 | `minione_sdk/mujoco/run.sh` | 独立的 MuJoCo 窗口和键盘输入，支持无界面速度回放、固定基座和 CSV，使用同一份 Minione 步态模型 |
| 查看机器人模型 | ROS 2 `view_minione.launch.py` | 选择离线模型或实机反馈源，由 URDF 和 TF 在 RViz 中可视化 |
| 查询和标定软件零位 | `minione_sdk/scripts/recalibrate_zero.sh` | 按全部/CAN 通道/单关节读取静止原始位置，将 `zero_rad` 写入 YAML 并复验（不修改电机硬件零位） |
| 单轴、多轴和简谐调试 | `example/cpp/` | 直接指定 CAN 和电机 ID，或按 YAML 组织多台电机，运行反馈、位置、零位和五路简谐示例 |
| 任意关节正弦波测试 | [joint_sine/run.sh](joint_sine/run.sh) | 修改 [sine_config.yaml](joint_sine/config/sine_config.yaml) 对 21 轴中任意关节发送任意频率和振幅的正弦波，支持离线校验、内置仿真与热更新 |

当前地址分配为 CAN 1 腰、CAN 2 右腿、CAN 7 左腿、CAN 4 左臂、CAN 5 右臂。整机部署使用 [minione.yaml](minione_sdk/config/minione.yaml)，台架示例使用 [robot_param/](robot_param/) 下的调试配置。按关节名称对照 [CAN 与关节配置](minione_sdk/README.md#can-拓扑与关节配置)。

## 从构建到验证

### 纯 C++ 和离线验证

在仓库根目录执行。需要 CMake 3.16 及以上和 C++17 编译器，串口库与 YAML 解析库随仓库构建。

```bash
cmake -S . -B build -DMINIONE_BUILD_ROS2=OFF -DHIGHTORQUE_BUILD_DEMO=ON
cmake --build build --parallel

./build/minione-deploy/minione_state --check-config minione_sdk/config/minione.yaml
./build/minione-deploy/example_policy minione_sdk/config/minione.yaml
./build/motors_sine_5can --dry-run robot_param/motors_sine_5can.yaml
```

三个检查分别验证关节映射、策略输入与 PD 算法、简谐中心和摆动范围。整机工具从 `build/minione-deploy/` 运行，旧版台架工具从 `build/` 运行。闭环应用可以通过 CMake 引入 `minione_sdk/` 子目录并链接 `minione_robot`。 [构建和 API 说明](minione_sdk/README.md#构建和快速验证)

### Gazebo 上机前仿真

Gazebo 独立构建，仿真和实机共用策略观测、推理调度和 PD。构建完成后可用 `./simulation.sh --terrain ramps` 打开坡道场景，用 `--mode hold` 检查站姿，或通过 `--headless` 运行批量验证。 [Gazebo 构建与使用](minione_sdk/sim/README.md)

### MuJoCo 仿真

```bash
./minione_sdk/mujoco/build.sh
./minione_sdk/mujoco/run.sh
```

在窗口用 `Enter` 切换步态、`W/S A/D Q/E` 输入速度。MuJoCo 也提供独立的无界面回放命令。 [MuJoCo 构建与使用](minione_sdk/mujoco/README.md)

两套仿真的 21 轴限制来自 `minione.py` 中的 `MINIONE_21DOF_CFG`，动力上限使用 `effort_limit_sim` 和 `velocity_limit_sim`，位置硬限位来自该配置引用的 URDF。 [Minione 模型配置](assets/robot/Minione/minione.py)

### 实机反馈与 RViz

通信板固件要求 v6.0.0 或以上。先用 `minione_state` 查询整机反馈，核对驱动日志中的通道、ID 和故障信息。每块通信板的串口由一个控制或查询进程持有。

```bash
./build/minione-deploy/minione_state minione_sdk/config/minione.yaml
```

需要 RViz 时，加载 ROS 2 环境并用 `colcon` 构建 `minione_sdk` 包。启动参数 `hardware:=false` 用于离线模型，`hardware:=true allow_effort:=false` 用于实机反馈预览。具体构建、启动参数和话题说明见 [ROS 2 接口与 RViz](minione_sdk/README.md#ros-2-接口与-rviz)。

控制部署前，核对各轴的方向、零位、传动比和允许输出力矩。仓库中各轴的 `max_effort_nm` 默认为 `0`，反馈读取和离线验证可直接使用该配置。 [控制条件与停止行为](minione_sdk/README.md#命令生效与停止)

## 仓库目录和文件

### 根目录

| 路径 | 作用 |
| --- | --- |
| [README.md](README.md) | 仓库入口，给出功能、构建快捷命令和目录索引 |
| [CMakeLists.txt](CMakeLists.txt) | 构建底层 `hightorque_robot`、原有 C++ 台架程序和 Minione 整机 SDK |
| [build.sh](build.sh) | 根目录编译入口 |
| [simulation.sh](simulation.sh) | 根目录 Gazebo 启动入口 |
| [run.sh](run.sh) | 根目录实机部署入口 |
| [.gitignore](.gitignore) | 排除 CMake、ROS 2 生成文件和本地编辑器缓存 |
| [.gitattributes](.gitattributes) | 指定 Shell 脚本统一使用 LF 换行 |
| [minione_sdk/](minione_sdk/) | 整机部署 SDK、策略、Gazebo、ROS 2、RViz 与零位维护。包内每个目录和文件见 [SDK 目录和文件说明](minione_sdk/README.md#sdk-目录和文件说明) |
| [example/](example/) | 调试程序目录，当前收录 C++ 示例 |
| [robot_param/](robot_param/) | 底层单电机与五路简谐调试配置 |
| [include/](include/) | HighTorque 底层 C++ 公共头文件 |
| [src/](src/) | HighTorque 底层驱动源码 |
| [lib/](lib/) | 随仓库构建的第三方串口库和 YAML 库 |
| [assets/](assets/) | 机器人 URDF、网格和仿真资源 |
| [doc/](doc/) | 底层电机接口、控制量纲、反馈与调试文档 |
| `build/` | 本机构建输出和验证文件，含 C++ 可执行文件及其构建缓存 |
| `install/`、`log/` | 采用默认路径时，由 `colcon` 生成的安装目录与构建日志 |
| `.git/` | Git 提交历史、索引和本地版本控制数据 |

### C++ 台架示例和配置

| 路径 | 作用 |
| --- | --- |
| [example/cpp/](example/cpp/) | 全部 C++ 调试示例 |
| [example/cpp/README.md](example/cpp/README.md) | 说明如何构建、选择配置与启动示例 |
| [example/cpp/example_policy.cpp](example/cpp/example_policy.cpp) | 使用合成反馈和动作离线走通 355 维观测、SDK 顺序映射和 PD 计算 |
| [example/cpp/canport/](example/cpp/canport/) | 直接操作单个 CAN 通道的示例 |
| [example/cpp/canport/README.md](example/cpp/canport/README.md) | 说明各单通道示例的通道号和电机 ID |
| [canport_feedback.cpp](example/cpp/canport/canport_feedback.cpp) | 查询指定通道上单电机的反馈 |
| [canport_run.cpp](example/cpp/canport/canport_run.cpp) | 令同一通道内已配置电机执行往复位置运动 |
| [canport_move_zero.cpp](example/cpp/canport/canport_move_zero.cpp) | 将同一通道的指定电机移动到已有零位 |
| [canport_set_zero.cpp](example/cpp/canport/canport_set_zero.cpp) | 将指定电机的当前位置写为参考零位并读取反馈 |
| [example/cpp/motors/](example/cpp/motors/) | 使用 `Robot` 和 `Motor` 批量调试的示例，以及五路简谐示例 |
| [example/cpp/motors/README.md](example/cpp/motors/README.md) | 说明 YAML 入口、程序参数和简谐运动流程 |
| [motors_feedback.cpp](example/cpp/motors/motors_feedback.cpp) | 从入口 YAML 加载拓扑并持续查询已配置电机 |
| [motors_run.cpp](example/cpp/motors/motors_run.cpp) | 给已配置电机下发固定位置目标，或以默认参数进行往复运动 |
| [motors_move_zero.cpp](example/cpp/motors/motors_move_zero.cpp) | 向已配置的电机发送已有零位的位置目标 |
| [motors_set_zero.cpp](example/cpp/motors/motors_set_zero.cpp) | 重标已配置电机的参考零位，随后持续打印反馈 |
| [motors_sine_5can.cpp](example/cpp/motors/motors_sine_5can.cpp) | 组织五路 21 电机的行程中心过渡和同相简谐运动，也提供反馈和离线检查模式 |
| [robot_config.yaml](robot_param/robot_config.yaml) | 台架 `motors_*` 程序的入口，`param_file` 指向硬件拓扑文件 |
| [1dof_params.yaml](robot_param/1dof_params.yaml) | 入口默认引用的单电机拓扑，给出通道编号、电机 ID 和名称 |
| [motors_sine_5can.yaml](robot_param/motors_sine_5can.yaml) | 五路简谐专用配置，给出通道分组、腰电机 ID 和各轴范围 |

### 底层驱动和文档

| 路径 | 作用 |
| --- | --- |
| [include/canport.h](include/canport.h) | 单 CAN 通道的收发、控制、状态查询和零位接口 |
| [include/motor.h](include/motor.h) | 绑定到通道和 ID 的单电机句柄 |
| [include/robot.h](include/robot.h) | 原版多通道 `Robot` 接口，按 YAML 调试多台电机 |
| [include/parse_robot_params.h](include/parse_robot_params.h) | 原版入口和硬件拓扑的类型及解析接口 |
| [include/serial_struct.h](include/serial_struct.h) | 通信板帧格式、协议命令、反馈字段和 FDCAN 状态 |
| [include/convert.h](include/convert.h) | 上层物理量与协议整数之间的转换接口 |
| [include/crc.h](include/crc.h) | 串口帧 CRC 计算接口 |
| [include/common_macros.h](include/common_macros.h) | 底层日志输出宏 |
| [include/version.h](include/version.h) | 底层 SDK 版本定义 |
| [src/README.md](src/README.md) | 底层源码导航 |
| [src/canport.cpp](src/canport.cpp) | 枚举串口、初始化通信板、收发协议帧、维护反馈缓存和执行零位命令 |
| [src/motor.cpp](src/motor.cpp) | 实现单电机句柄，将操作委托给所属 CAN 通道 |
| [src/robot.cpp](src/robot.cpp) | 实现原版 YAML 多通道构造和批量控制 |
| [src/parse_robot_params.cpp](src/parse_robot_params.cpp) | 解析台架配置入口和通道、电机拓扑 |
| [src/convert.cpp](src/convert.cpp) | 实现位置、速度、加速度、力矩及增益的协议量化和还原 |
| [src/crc.cpp](src/crc.cpp) | 实现帧的 CRC 校验算法 |
| [lib/serial/](lib/serial/) | 底层驱动使用的串口库，含公共头文件、平台实现和构建规则 |
| [lib/yaml-cpp/](lib/yaml-cpp/) | SDK 与台架工具共用的 YAML 解析库，含上游源码、构建配置和测试资源 |
| [doc/Jetson-Orin操作记录.md](doc/Jetson-Orin操作记录.md) | 现有 Orin NX 的原厂自启变更、虚拟串口清理、ROS 隔离、板上构建验证、备份与恢复 |
| [doc/Jetson-Orin网线直连与SSH登录.md](doc/Jetson-Orin网线直连与SSH登录.md) | 开发电脑静态 IP、网线直连、SSH 登录、网络切换与 SCP 传输 |
| [doc/Jetson-Orin-ARM64环境配置.md](doc/Jetson-Orin-ARM64环境配置.md) | 从 JetPack 系统检查到 ROS 2、ONNX Runtime、实机编译、离线验收和串口联测 |
| [doc/使用文档.md](doc/使用文档.md) | 底层 SDK 环境、参数格式、控制量纲、反馈、零位与故障排查 |
| [doc/Minione三阶段控制与回放.md](doc/Minione三阶段控制与回放.md) | 关节与电机分层、状态切换、记录与复算、虚拟设备测试 |
| [doc/Minione并联脚踝解算与调试.md](doc/Minione并联脚踝解算与调试.md) | 踝部几何、左右电机槽位、正逆解、力矩映射和只读排查 |
| [doc/电机SDK函数接口.md](doc/电机SDK函数接口.md) | `CanPort`、`Motor` 和原版 `Robot` 的函数接口表 |
| [doc/注意事项.md](doc/注意事项.md) | 通信板固件要求、底层对象退出和停机说明 |

### 机器人模型

| 路径 | 作用 |
| --- | --- |
| [assets/robot/](assets/robot/) | 各机器人型号资源的上层目录 |
| [assets/robot/Minione/](assets/robot/Minione/) | Minione 的 URDF、网格、参数与仿真资源 |
| [assets/robot/Minione/README.md](assets/robot/Minione/README.md) | Minione 模型资源入口 |
| [config/](assets/robot/Minione/config/) | 模型侧的关节名称配置 |
| [config/joint_names_Minione.yaml](assets/robot/Minione/config/joint_names_Minione.yaml) | 25 轴模型的关节名称列表 |
| [urdf/](assets/robot/Minione/urdf/) | 机器人描述模型和导出数据 |
| [urdf/Minione_21dof.urdf](assets/robot/Minione/urdf/Minione_21dof.urdf) | 部署与 RViz 使用的 21 轴模型，头部两轴和手腕两轴为固定关节 |
| [urdf/Minione.urdf](assets/robot/Minione/urdf/Minione.urdf) | 完整的 25 轴机器人描述 |
| [urdf/Minione_default_pose.urdf](assets/robot/Minione/urdf/Minione_default_pose.urdf) | 带默认姿态的 25 轴描述变体 |
| [urdf/Minione.csv](assets/robot/Minione/urdf/Minione.csv) | CAD 导出的 link 名称、几何、质量和惯性数据表 |
| [meshes/](assets/robot/Minione/meshes/) | 26 个与 URDF link 同名的 STL 网格，供机器人模型显示 |
| [minione.py](assets/robot/Minione/minione.py) | Isaac Lab 的 Minione 21 轴及 25 轴配置，也为两套仿真导出 21 轴的位置、速度和力矩限值 |
| [mini_hi_pro_25dof_joint_pd.xlsx](assets/robot/Minione/mini_hi_pro_25dof_joint_pd.xlsx) | 25 轴模型的关节 PD 参数参考表 |
| [mujoco/](assets/robot/Minione/mujoco/) | MuJoCo 模型和专用网格目录 |
| [mujoco/Minione.xml](assets/robot/Minione/mujoco/Minione.xml) | MuJoCo 使用的机器人模型，定义结构、碰撞和执行器 |
| [mujoco/assets/](assets/robot/Minione/mujoco/assets/) | MuJoCo 专用网格子目录 |
| [mujoco/assets/waist_yaw_link.STL](assets/robot/Minione/mujoco/assets/waist_yaw_link.STL) | MuJoCo 模型引用的简化腰部网格 |
