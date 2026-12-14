# Minione Gazebo 仿真

使用 Gazebo Sim Harmonic 加载 Minione 自带的 21 轴 URDF。机器人默认以自由基座出现在地面上，从 Minione 的名义站姿开始。可选固定基座、坡道与平台、无界面运行、关节正弦测试、ONNX 步态回放和 CSV 诊断。

## 仿真与实机共用控制

参考工程用同一个 `AcController` 驱动 Gazebo 和实机。`LeggedHWSim` 提供模拟关节、IMU 和接触反馈，再按延迟后的混合命令计算力矩。Minione 使用相同的分工。Gazebo 插件通过模型关节写入力矩，实机驱动通过 CAN 写入电机侧力矩。

| 层 | 实机 | Gazebo |
| --- | --- | --- |
| 关节反馈 | `Robot::read_hardware_status()` | 从 Gazebo 模型按 Minione 关节名提取，封装为相同的 `RobotHardwareStatus` |
| IMU | 部署程序提供机体系角速度和 `xyzw` 四元数 | 通过基座位姿、角速度和线加速度生成，含重力修正后的加速度观测 |
| 遥控速度 | 读取 Linux joydev 的轴 1 和轴 3 | 共用同一个 `Joystick`，速度缩放和死区在共用策略中处理 |
| 策略与推理时序 | `LocomotionRunner` | 同一个 `LocomotionRunner`，通过仿真时钟驱动 |
| 观测与动作 | `make_locomotion_input()`、`LocomotionPolicy` | 相同函数。五帧历史、裁剪、上一轮动作、关节顺序及动作缩放共用 |
| 关节控制 | `compute_joint_torques()`，按硬件配置周期运行，输出转换至电机坐标 | 相同 PD 和前馈力矩函数，按 0.5 ms（2000 Hz）物理步更新。目标默认经过 9 ms 的仿真延迟 |
| 输出上限 | 实机 YAML 的各轴 `max_effort_nm` | 默认使用 `minione.py` 的 `effort_limit_sim`。`--match-effort-limits` 再应用实机 YAML 的较低上限 |

默认策略推理周期为 20 ms。两次推理之间复用上一组位置目标，底层仍用最新反馈计算力矩。相同的姿态转换和倾倒判断位于 C++ SDK。Gazebo 在策略或计算异常时清空目标与延迟队列，等待世界重置。

默认使用 `minione.py` 导出的 21 轴位置、速度和力矩限制，并将这些值写入 Gazebo 的关节约束。速度约束由 DART 与接触、关节限位一起求解。反馈记录实际求解速度，碰撞瞬间可能短暂超出名义值。读取反馈时不再逐轴改写物理速度，以免在卸力倒地过程中引入额外动量。位置硬限位使用训练配置引用的 URDF，`0.9` 的软位置因子用于训练软范围。修改配置后重新编译即可更新导出文件。 [Minione 模型配置](../../assets/robot/Minione/minione.py)

生成 Gazebo 模型时，用训练配置的 `armature` 增加各驱动关节子连杆的对角惯量，近似反映电机转子惯量。该近似用于改善 DART 下的力矩控制和落脚稳定性。 [世界生成器](run_gazebo.py)

当前 Minione 步态输入为 float `[1, 355]`，输出为 float `[1, 21]`。参考工程的 YAML 将单帧写为 103 维，`AcController` 会根据启用的参考动作重算维度。其启动文件指定的 `policy-0717-2-4500.onnx` 实际输入为 `[1, 505]`，包含条件动作相关观测。使用 Minione 的步态权重和与其相配的策略 YAML。适配器会检查张量大小和数据类型，从 ONNX 读取名义角、缩放与增益，并核对模型与 YAML 的关节顺序。策略输入坐标系按 [ONNX 的 imu_frame](../deploy/README.md#策略参数与-imu-坐标系) 选择，仿真基座和 RViz 仍使用 base_link。 [Minione 观测与策略配置](../README.md#locomotion-策略部署)

## 构建

安装 Gazebo Harmonic 的应用和开发库。启用 ONNX 时同时准备 ONNX Runtime 的 C++ CMake 包。Gazebo 使用独立的 CMake 构建目录，可和纯 C++、ROS 2 构建并存。 [Gazebo Harmonic 安装](https://gazebosim.org/docs/harmonic/install/) · [Gazebo Conda 软件包](https://discourse.openrobotics.org/t/gazebo-harmonic-packages-available-on-conda-forge/48199)

本机通过 Conda 在仓库的 `build/minione-gazebo-env` 建立了环境。在本机从仓库根目录加载它。

```bash
source /home/zsp/miniconda3/etc/profile.d/conda.sh
conda activate "$PWD/build/minione-gazebo-env"
```

另一台 Ubuntu 22.04 x86_64 主机可用下列命令创建同类环境。这里限制 `libsystemd0<258`，对应本机验证过的系统库兼容组合。

```bash
conda create --prefix "$PWD/build/minione-gazebo-env" --override-channels \
  --strict-channel-priority -c conda-forge gz-sim8 libgz-sim8 libgz-tools2 \
  onnxruntime-cpp compilers cmake ninja python=3.12 'libsystemd0<258'
```

在已加载 Gazebo 开发环境的终端构建。

```bash
cmake -S . -B build/minione-gazebo -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMINIONE_BUILD_GAZEBO=ON -DMINIONE_BUILD_ONNX=ON \
  -DMINIONE_BUILD_ROS2=OFF -DHIGHTORQUE_BUILD_DEMO=OFF \
  -DCMAKE_PREFIX_PATH="$CONDA_PREFIX"
cmake --build build/minione-gazebo --parallel 4
```

只做站立和关节调试时可设 `MINIONE_BUILD_ONNX=OFF`。已安装的 Gazebo 或 ONNX 库位于自定义目录时，可将该前缀传给 CMake 的 `CMAKE_PREFIX_PATH`。

## 启动和调试

首次从仓库根目录运行 `./build.sh`，同时构建 Gazebo 插件和 ROS 2 可视化所需的包。如果只编译过 `./build.sh sim`，再运行一次 `./build.sh real`。只安装了 Gazebo 时可以用 `./simulation.sh --no-rviz`。

```bash
# 同时打开 Gazebo 和 RViz 2，机器人在地面仰卧，等待 Ctrl+Shift+R
./simulation.sh

# 坡道场景，固定基座，腰轴正弦测试
./simulation.sh --fixed-base --mode sine --terrain ramps

# 无界面跑 5 秒仿真时间，保存一份新日志
./simulation.sh --headless --mode hold --iterations 10000 \
  --log build/minione-gazebo/standing.csv
```

| 参数 | 用途 |
| --- | --- |
| `--no-rviz` / `--rviz` | 关闭或显式启用 RViz。默认随 Gazebo 窗口打开。`--headless --rviz` 仅打开 RViz 窗口 |
| `--mode hold` | 保持名义站姿。可通过 `--policy-config` 使用训练时的默认角度和增益 |
| `--mode sine` | 给 `--sine-joint` 指定的关节叠加幅值 `0.12 rad`、周期 `5 s` 的位置和速度目标，并保持其他关节。默认测试腰轴 |
| `--mode policy` | 从启动起执行项目自带的 Minione 步态模型，适合回放或无界面测试。同传 `--model` 和 `--policy-config` 可替换模型和参数 |
| `--joystick` / `--no-joystick` | 选择 Linux 遥控器路径，默认 `/dev/input/js0`。禁用遥控器时可用 Gazebo 话题控制 |
| `--fixed-base` | 将基座固定于仿真地面参考系，各关节可运动，适合检查模型和关节映射 |
| `--terrain flat\|ramps` | 选择平地或增加坡道、平台的场景 |
| `--delay-ms` / `--policy-period-ms` | 调整目标传递延迟和推理周期，默认 9 ms 与 20 ms |
| `--spawn-height` | 直立生成的基座参考高度，默认 `0.565 m`。悬吊时增加 `0.15 m`，松键后的高度由物理仿真决定 |
| `--match-effort-limits` | 用硬件 YAML 与 `minione.py` 上限的较小值限制仿真力矩。仓库默认的硬件配置上限为零 |
| `--headless`、`--paused`、`--iterations` | 无界面、暂停启动、按物理步数停止。每步 `0.0005 s` |
| `--log` | 保存仿真时间、基座高度和 IMU 数据，以及各轴位置、速度、加速度、目标和输出力矩。指定尚不存在的新文件 |
| `--build-dir`、`--plugin` | 选择自定义构建目录，或直接指定 Gazebo 动态库 |
| `--robot-config`、`--topic-prefix` | 选择关节配置 YAML 和插件话题前缀。默认使用 Minione 的整机 YAML 和 `/minione` |

### RViz 实时显示

仿真和真机使用相同的 [启动文件](../launch/view_minione.launch.py) 和 [显示配置](../rviz/minione.rviz)。Gazebo 插件在同一帧 `/minione/joint_states` 中提供关节反馈和基座位姿。[单向转发程序](rviz_bridge.py) 读取 Gazebo Transport 的 JSON 输出，发布 ROS 2 的 `/joint_states`、`/clock` 和 `world → base_link`。相机跟随基座，暂停时保持姿态。该路径不打开电机或 IMU 串口。

仿真默认使用 `ROS_LOCALHOST_ONLY=1` 和 `ROS_DOMAIN_ID=107`。要从另一个 ROS 2 终端查看，可执行 `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=107 ros2 topic echo /joint_states --once`。启动前可用 `MINIONE_SIM_ROS_DOMAIN_ID` 换到其他独立域。

单独关闭 RViz 会结束可视化和反馈转发，Gazebo 继续运行。退出 Gazebo 或在启动终端按 `Ctrl+C` 会同时结束本次预览。

### 遥控操作

连接 Xbox 手柄后运行 `./simulation.sh`。默认启动时 Minione 仰卧在地面，关节力矩输出停用。此时按手柄不会提起或启动策略。聚焦 Gazebo 窗口后，按住 `Ctrl+Shift+R` 或用鼠标按住 `Hold to lift` 提起机器人。松开组合键中任意一键、松开按钮或窗口失焦时撤掉支撑。键盘和鼠标同时按住时，要两者都松开。运行中提起或释放只改变基座支撑，保留关节控制状态、策略历史和速度输入。切换顺序与真机共用，使用 Xbox 手柄按钮编号。

| 遥控器 | Gazebo 动作 |
| --- | --- |
| Start（7） | 在提起状态确认 INIT 归零，再按一次停用 |
| 按住 LB（4）再按 Back（6） | INIT 与 STAND 双向插值切换，两次姿态切换至少间隔 0.8 秒 |
| 按住 LB（4）再按 X（2） | STAND 就绪后进入 POLICY，保持当前悬吊状态 |
| LB + Back（4+6） | 进入 POLICY 至少 0.2 秒后可平滑返回 STAND |
| Home（8）或断开手柄 | 停用，需重新确认 |
| 左摇杆上下、右摇杆左右 | 分别控制前后和偏航，侧向速度为零 |

**推荐操作顺序**

1. 聚焦 Gazebo，持续按住 `Ctrl+Shift+R`。看到 `Minione lift held` 后按一次手柄 7，开始 INIT 归零。
2. 看到 `INIT ready for 4+6` 后，按住 4 再按 6，然后松开手柄两键。键盘继续按住。
3. 看到 `STAND ready for 4+2` 后按住 4 再按 2。出现 `POLICY running` 后松开键盘，机器人在重力作用下落地。也可以在 STAND 先松键，落地后等站姿重新稳定再按 4+2。
4. 运行中按 7 立即清空延迟队列和保持目标，21 轴主动输出归零。键盘仍按住时基座仍有支撑。停用并落地后，重新按住快捷键提起，再按 7 开始下一轮。

若看到 `ignored`，等对应的 `ready` 出现后重新按键。过早的请求不会排队。若没有按键打印，检查终端是否出现 `joystick connected`，以及 `ls /dev/input/js*` 对应的设备。默认自由基座无界面运行也从地面开始。显式指定 `--mode hold`、`--mode sine`、`--mode policy` 或 `--fixed-base` 保留独立测试入口。

默认记录到 `logs/sim/`，可传 `--no-record` 关闭。用 `./replay.sh sim --rviz` 查看反馈。可用 `--stand-config` 覆盖站姿文件。详见 [三阶段控制与回放](../../doc/Minione三阶段控制与回放.md)。

### 话题控制

用话题控制时可关闭遥控器输入。启动时加载项目自带的权重和配置，等待切换。

```bash
./simulation.sh --no-joystick
```

在另一个同样加载了 Gazebo 环境的终端发送命令。提起话题的 `true` 表示持续支撑，`false` 表示松开。下面的快捷测试依次提起、直接进入策略、松开、发送速度和保持站姿。按完整流程测试时，依次给 `/minione/control_mode` 发送 `init`、`stand`、`walk`，每步等待控制台显示到位，再用 `back` 返回站姿。`switch` 等效于手柄 4+6，重复发送 `stand` 不会切回 INIT。速度输入仍经过策略自己的缩放和死区。

```bash
gz topic -t /minione/lift -m gz.msgs.Boolean -p 'data: true'
gz topic -t /minione/control_mode -m gz.msgs.StringMsg -p 'data: "policy"'
gz topic -t /minione/lift -m gz.msgs.Boolean -p 'data: false'
./build/minione-gazebo/minione-deploy/sim/minione_sim_cmd 0.8 0.0 0.0 3
gz topic -t /minione/control_mode -m gz.msgs.StringMsg -p 'data: "hold"'
```

发给 `control_mode` 的 `disabled` 会清除目标并取消仿真输出，重置世界可回到初始运行模式。速度指令的时效沿用整机 YAML 的 `command_timeout_ms`，超时后以零速度输入策略。运行多组仿真时，可为仿真、命令和查看数据的终端设置相同的独立 `GZ_PARTITION`。

### 查看关节、IMU 与接触

```bash
gz topic -e -n 1 -t /minione/joint_states
gz topic -e -n 1 -t /minione/joint_targets
gz topic -e -n 1 -t /minione/imu
gz topic -e -n 1 -t /world/minione/model/minione/link/l_ankle_roll_link/sensor/left_foot_contact/contact
```

关节状态和目标使用 `gz.msgs.Model`，包含名称、位置、速度和力矩。状态里的力矩是上一物理步施加的关节力矩，目标里的力矩是当前计算输出。IMU 使用 `gz.msgs.IMU`。脚底接触由 Gazebo Contact 系统发布，右脚对应 `r_ankle_roll_link/sensor/right_foot_contact/contact`。

## 文件说明

| 文件 | 作用 |
| --- | --- |
| [CMakeLists.txt](CMakeLists.txt) | 构建 Gazebo 原生插件和模拟速度指令工具 |
| [gazebo_system.cpp](gazebo_system.cpp) | 转换仿真反馈、执行共用 PD 和策略、实现时延与模式切换，并发布诊断 |
| [minione_shortcuts.cpp](minione_shortcuts.cpp) | 监听快捷键和窗口失焦，合并键盘与鼠标的提起和释放请求 |
| [MinioneShortcuts.qml](MinioneShortcuts.qml) | 提供按住提起、松开释放的按钮 |
| [minione_shortcuts.qrc](minione_shortcuts.qrc) | 将 QML 面板打包到窗口插件 |
| [sim_command.cpp](sim_command.cpp) | 以固定频率发送仿真速度指令，可用于没有手柄时的回放 |
| [run_gazebo.py](run_gazebo.py) | 用 21 轴 URDF 生成可运行的 SDF，挂载插件和脚底传感器，管理 Gazebo 和 RViz 进程 |
| [rviz_bridge.py](rviz_bridge.py) | 在 ROS 2 环境中转发仿真时钟、21 轴反馈和基座位姿 |
| [minione_world.sdf](minione_world.sdf) | 定义地面、重力、物理步长、灯光、相机和视图控制 |
| [standing.yaml](standing.yaml) | 使用 Minione 模型资源的名义角度和仿真站立增益 |
| [README.md](README.md) | 仿真构建、操作和数据接口说明 |
