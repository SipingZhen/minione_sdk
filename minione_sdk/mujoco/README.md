# Minione MuJoCo 仿真

本目录提供独立的 C++ MuJoCo 仿真。窗口使用本地键盘，无界面模式从命令行取速度。仿真使用同一份 Minione ONNX 和策略参数，复用 SDK 的关节顺序、IMU 姿态转换、步态观测、20 ms 推理调度与 PD 力矩计算。

保留独立键盘输入，运行时自动记录到 `logs/sim/`，可用 `--no-record` 关闭。在根目录运行 `./replay.sh sim` 复算，附加 `--rviz` 可查看反馈。见 [记录与回放手册](../../doc/Minione三阶段控制与回放.md)。

## 编译和启动

在仓库根目录执行。本机已准备 `build/minione-mujoco-env`，脚本会自动加载。

```bash
./minione_sdk/mujoco/build.sh
./minione_sdk/mujoco/run.sh
```

在新主机上可用 Conda 准备同样的环境。 [MuJoCo Conda 包](https://anaconda.org/conda-forge/libmujoco)

```bash
conda create --prefix "$PWD/build/minione-mujoco-env" --override-channels \
  --strict-channel-priority -c conda-forge 'libmujoco=3.4.*' \
  glfw onnxruntime-cpp compilers cmake ninja 'libsystemd0<258'
```

已有 Conda 环境可通过 `MINIONE_MUJOCO_ENV` 指定。自带安装的 MuJoCo、GLFW 和 ONNX Runtime 可从已经激活的环境运行，或在编译时用 `MINIONE_MUJOCO_CMAKE_PREFIX` 指定这些库的 CMake 包前缀。编译产物位于 `build/minione-mujoco/`。

## 窗口操作

默认打开自由基座机器人并保持名义站姿。点选窗口后使用键盘。

| 按键 | 动作 |
| --- | --- |
| `Enter` | 在保持站姿和 ONNX 行走之间切换 |
| `W` / `S` | 前进 / 后退 |
| `A` / `D` | 向左 / 向右横移 |
| `Q` / `E` | 向左 / 向右转向 |
| `Space` | 暂停 / 继续仿真 |
| `R` | 重置姿态与策略历史，返回站姿 |
| `Esc` | 关闭窗口 |

速度键支持组合。松开按键或窗口失去焦点后对应速度清零。鼠标左键拖动相机视角，右键平移，滚轮缩放。

## 无界面测试

```bash
./minione_sdk/mujoco/run.sh --headless --duration 4
./minione_sdk/mujoco/run.sh --headless --mode policy --duration 6 \
  --command 0.8 0 0 --log build/minione-mujoco/walk.csv
./minione_sdk/mujoco/run.sh --fixed-base
```

| 参数 | 作用 |
| --- | --- |
| `--mode hold` / `--mode policy` | 默认保持站姿。`policy` 从仿真开始直接运行步态模型 |
| `--headless` / `--duration` | 关闭图形窗口，可指定运行的仿真秒数。无界面模式默认 10 秒 |
| `--command VX VY YAW` | 无界面策略模式下持续输入前向、横向、偏航指令，进入共用策略后应用其速度缩放和死区 |
| `--fixed-base` | 锁定基座，21 个关节仍可动，用于检查模型映射和策略输出 |
| `--log CSV` | 每 20 ms 记录输入速度、基座位置和姿态、角速度、21 轴位置、速度、目标与力矩指令。指定一个新文件 |
| `--mjcf XML` / `--robot-config YAML` | 指定兼容的 MJCF 和整机关节配置 |
| `--model ONNX --policy-config YAML` | 同时替换 Minione 步态模型和配套参数 |

## 模型和控制

启动时解析仓库自带的 25 轴 MJCF，在内存中固定头部和手腕的 4 个关节，保留相应结构的质量、惯量和网格。其余 21 轴按 SDK 的关节名连接到单位传动比力矩执行器。运行时应用 `minione.py` 导出的力矩上限与训练配置引用的 URDF 位置硬限位。每个物理步结束时校正超限的关节速度和该步角位移。 [Minione MJCF](../../assets/robot/Minione/mujoco/Minione.xml) · [Minione 模型配置](../../assets/robot/Minione/minione.py)

MuJoCo 的 `base_link` 四元数和机身坐标系角速度进入共用步态观测。脚踝 pitch 和 roll 从仿真关节直接读取。实机的 CAN、ROS 2 和踝传动解算均不参与 MuJoCo 进程。 [Minione 步态模型和观测](../README.md#locomotion-策略部署)

## 文件说明

| 文件 | 作用 |
| --- | --- |
| [build.sh](build.sh) | 配置和编译独立的 MuJoCo 可执行程序 |
| [run.sh](run.sh) | 加载 MuJoCo 环境，转发窗口或无界面运行参数 |
| [environment.sh](environment.sh) | 定位 MuJoCo 的 Conda 环境和构建目录 |
| [CMakeLists.txt](CMakeLists.txt) | 链接 MuJoCo、GLFW 和 SDK 的 ONNX 控制库 |
| [main.cpp](main.cpp) | 解析命令行、运行无界面回放或启动窗口 |
| [simulation.hpp](simulation.hpp) | 声明仿真选项、站立与策略模式、状态和步进入口 |
| [simulation.cpp](simulation.cpp) | 构建 21 轴模型，处理仿真反馈、步态推理、PD 力矩及 CSV 日志 |
| [viewer.cpp](viewer.cpp) | 处理本地键盘、相机、窗口和仿真时序 |
| [README.md](README.md) | 编译、操作、参数和模型说明 |
