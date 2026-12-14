# 在 Jetson Orin 上配置 Minione 实机部署环境

## 当前 Orin NX 的日常用法

这台板的宿主系统为 Ubuntu 20.04.6、Jetson Linux R35.6.0。已保留 ROS 1 Noetic，取消了它在 `~/.bashrc` 中的自动加载。**这台板已配置好 Humble，可跳过下方第 1～6 节。请勿在宿主机添加 Jammy 软件源。**

在开发电脑上执行以下命令，直接进入 Orin 上的 Humble 终端。

```bash
ssh -t nvidia@192.168.50.2 minione-ros2
```

如果已经通过 SSH 登录 Orin，直接输入 `minione-ros2`。看到 `(humble)` 提示符后执行以下命令。修改代码后才需要重新编译。

```bash
cd ~/deploy/minione_sdk
echo "$ROS_VERSION $ROS_DISTRO"
./build.sh real
./run.sh --check
```

普通 SSH 终端也可直接运行 `ros2 pkg prefix minione_sdk` 或 `minione-ros2 ./run.sh --check`。需要使用旧版 ROS 1 时，在宿主机终端运行 `minione-ros1` 进入单独的 Noetic 子 Shell，用 `exit` 退出。已打开的旧终端可能仍保留 ROS 1 变量，重新登录即可。

### 在 Orin 显示器上打开 Minione 模型

先让 `nvidia` 用户登录 Orin 的图形桌面。在开发电脑上选择一条命令，窗口会出现在 Orin 连接的显示器上。切换模式前先关闭已有预览。

```bash
# 真实关节反馈和上身 IMU，不加载策略或力矩接口
ssh nvidia@192.168.50.2 minione-rviz --live

# 仅 IMU 实时旋转，关节使用默认角度，不打开电机串口
ssh nvidia@192.168.50.2 minione-rviz --imu

# 完全离线，不打开任何硬件
ssh nvidia@192.168.50.2 minione-rviz --offline
```

已登录 Orin 宿主机时，直接输入 `minione-rviz --live`。无参数沿用离线预览。如果当前提示符为 `(humble)`，另开普通 SSH 终端执行。预览使用本机 ROS 域 106，关闭窗口即可结束，也可从开发电脑执行 `ssh nvidia@192.168.50.2 systemctl --user stop minione-rviz.service`。

`--live` 使用唯一的 HT_COMM_7CAN 通信板，按 USB 接口后缀 `00/02/06/08/0c` 选择 CAN 1、2、4、5、7。两个 IMU 模式都自动选择唯一的 CP2102N，可用 `--imu-port`、`--imu-baud`、`--imu-mount-deg` 覆盖。上身安装的腰角补偿和坐标约定见 [IMU 姿态显示](../minione_sdk/deploy/README.md#rviz-上身-imu-和关节反馈)。更新启动脚本后在宿主机执行 `install -m755 ~/deploy/minione_sdk/minione_sdk/scripts/minione-rviz ~/.local/bin/minione-rviz`。

需要交互式运行带图形界面的 ROS 2 工具时，在宿主机使用 `minione-ros2 --display`，再在该 Shell 中运行对应命令。普通 `minione-ros2` 保持无显示模式。可在宿主机用 `minione-ros2 --display glxinfo -B` 检查渲染器。

### 两套环境如何分开

- `/usr/local/bin/minione-ros2` 使用独立的挂载命名空间和 `chroot`，从 `/opt/minione-humble` 启动 Ubuntu 22.04 ARM64 用户空间。基础文件来自 [ROS 官方镜像](https://hub.docker.com/_/ros) 的 `humble-ros-base-jammy`，另安装了 `control_msgs` 和 `joint_state_publisher`。板上无需运行 Docker 服务。
- 入口通过已有的 sudo 权限准备挂载，随后以 `nvidia` 身份执行命令。Humble 使用自己的 Python、依赖、家目录和 ROS 日志。两套环境共享主机网络、设备、`~/deploy` 和 ARM64 ONNX Runtime 目录。请勿同时运行两套硬件控制程序。RViz 2 已安装在独立的 Humble 环境内。
- `~/.local/bin/ros2` 将命令交给 Humble。`~/.local/bin/minione-ros1` 仅在手动调用时从 `~/.config/minione/noetic.bash` 加载原有 Noetic 设置。宿主机默认不加载两套 ROS 的库路径。

### 原厂自启与设备核对

已禁用桌面自启项 `hi_robot_start.sh.desktop`，停止原厂脚本创建的 5 个模拟串口，并关闭仅用于初始化板载 `can0` 的 `/etc/rc.local`。原厂文件备份位于宿主机 `~/minione-factory-backup-20261213-WuEGxX/`。此前已禁用的两项 sim2real 入口保持禁用。没有添加新的运动控制自启动项。

原厂虚拟设备和真实通信板的标识都是 `CAF1:FFFF`。清理后，当前真实板卡的 7 个端口仍为 `ttyACM5` 至 `ttyACM11`，重新枚举后编号可能变化。在宿主机用 `ls -l /dev/serial/by-id/` 核对 `HT_COMM_7CAN`，按实际接线显式映射各个接口。不要直接照搬第 7 节示例的编号或假定自动枚举顺序正确。

## 在新的 Ubuntu 22.04 板上安装

适用于 Jetson Orin Nano、Orin NX 和 AGX Orin。本文以 **JetPack 6.2、Ubuntu 22.04 ARM64、ROS 2 Humble、ONNX Runtime 1.22.0 CPU** 为例，在 Jetson 本机编译。以下命令使用 Bash，除标注“开发电脑”的步骤外都在 Jetson 执行。

**先完成第 1～6 节。** 此时无需连接 IMU、电机或遥控器。看到 `Validated 21 joints ... without opening CAN` 即可确认实机程序能加载默认配置和策略。第 7 节用于接线后的反馈检查，全程无需使能策略。

| 目标 | 使用的入口 | 需要的环境 |
| --- | --- | --- |
| 21 轴实机部署、IMU、策略检查 | `./build.sh real` | 本文的 ROS 2 与 ONNX Runtime C++ |
| 只编译底层 C++ SDK 和台架示例 | `./build.sh core` | CMake ≥ 3.16、C++17 编译器，仓库自带 serial 与 yaml-cpp |
| 在图形桌面显示实机姿态 | `./run.sh --feedback-only --rviz` | 另装 RViz，沿用已核对的设备参数 |

无参数的 `./build.sh` 还会构建 Gazebo。仅部署实机请使用 `real`，可以跳过 Conda、Gazebo、MuJoCo、CUDA 和 TensorRT 的环境配置。

## 1. 确认系统版本

若板子还没有系统，按 [NVIDIA JetPack 6.2 安装说明](https://developer.nvidia.com/embedded/jetpack-sdk-62) 选择开发套件对应的镜像或 SDK Manager。第三方载板先核对厂商提供的系统镜像和驱动。已有可用的 Ubuntu 22.04 环境时，直接检查以下项目。

```bash
uname -m
dpkg --print-architecture
. /etc/os-release
echo "$PRETTY_NAME / $VERSION_CODENAME"
head -n 1 /etc/nv_tegra_release
locale charmap
df -h "$HOME"
```

前四项预期为 `aarch64`、`arm64`、`Ubuntu 22.04 / jammy` 和 Jetson Linux `R36` 系列。若系统是 `focal` 或 `noble`，请先调整系统方案，避免混入 Jammy 软件源。`locale charmap` 应显示 `UTF-8`，已有中文 UTF-8 环境也可以使用。仅当字符集不符合时，在当前终端运行 `export LANG=C.UTF-8 LC_ALL=C.UTF-8`。

## 2. 安装系统工具和 ROS 2 Humble

### 2.1 准备系统工具

```bash
sudo apt update
sudo apt install software-properties-common ca-certificates curl python3 \
  build-essential cmake file usbutils util-linux
sudo add-apt-repository universe
```

### 2.2 配置 ROS 2 软件源

如果 `apt-cache policy ros-humble-ros-base` 已显示可安装的候选版本，直接进入 2.3。以下步骤参考 [ROS 2 Humble 官方安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)，从 [ros-apt-source 官方发布页](https://github.com/ros-infrastructure/ros-apt-source/releases) 选择 Jammy 的 `ros2-apt-source` 包，以便 APT 管理签名密钥和源配置。

```bash
(
  set -eo pipefail
  . /etc/os-release
  [[ "$VERSION_CODENAME" == jammy ]] || exit 1
  tmpdir=$(mktemp -d)
  url=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
    python3 -c 'import json,sys
print(next(a["browser_download_url"] for a in json.load(sys.stdin)["assets"]
           if a["name"].startswith("ros2-apt-source_") and a["name"].endswith(".jammy_all.deb")))')
  curl -fL "$url" -o "$tmpdir/ros2-apt-source.deb"
  sudo dpkg -i "$tmpdir/ros2-apt-source.deb"
)
sudo apt update
apt-cache policy ros-humble-ros-base
```

如果 Jetson 访问 GitHub 受限，可以在开发电脑下载同一份 `ros2-apt-source_*.jammy_all.deb`，复制到 Jetson 上安装，再执行 `sudo apt update`。当候选版本为 `(none)` 时，先解决软件源问题。

### 2.3 安装实机依赖

安装前按 ROS 官方说明确认系统的 `systemd` 和 `udev` 已更新。检查 APT 的变更列表，若提示删除 Jetson 核心组件，请取消并检查版本与软件源。

```bash
sudo apt install ros-humble-ros-base python3-colcon-common-extensions \
  ros-humble-ament-cmake ros-humble-control-msgs ros-humble-geometry-msgs \
  ros-humble-sensor-msgs ros-humble-std-srvs ros-humble-tf2 \
  ros-humble-ros2launch ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"
command -v ros2 colcon cmake g++
ros2 pkg prefix control_msgs
ros2 pkg prefix robot_state_publisher
```

预期发行版为 `humble`，两个包的前缀均为 `/opt/ros/humble`。如需在 Jetson 桌面显示模型，另执行 `sudo apt install ros-humble-rviz2`。通过 SSH 无桌面部署时可以跳过 RViz。

## 3. 安装 ARM64 版 ONNX Runtime C++

本项目链接 C++ 头文件和动态库。仅安装 Python 的 `onnxruntime` 包无法满足这个构建步骤。使用 [Microsoft 官方 v1.22.0 压缩包](https://github.com/microsoft/onnxruntime/releases/tag/v1.22.0) 中的 `linux-aarch64` 版本。

```bash
mkdir -p "$HOME/opt"
ort=onnxruntime-linux-aarch64-1.22.0
curl -fL --retry 3 "https://github.com/microsoft/onnxruntime/releases/download/v1.22.0/$ort.tgz" \
  -o "$HOME/opt/$ort.tgz"
```

也可以从开发电脑将同名压缩包复制到 Jetson 的 `~/opt/`。下面使用本项目验证时下载的压缩包 SHA-256 检查文件一致性。校验失败时先核对来源和版本。

```bash
(
  set -e
  cd "$HOME/opt"
  echo 'bb76395092d150b52c7092dc6b8f2fe4d80f0f3bf0416d2f269193e347e24702  onnxruntime-linux-aarch64-1.22.0.tgz' | sha256sum -c -
  tar -xzf onnxruntime-linux-aarch64-1.22.0.tgz
)
export MINIONE_ONNXRUNTIME_ROOT="$HOME/opt/onnxruntime-linux-aarch64-1.22.0"
ls "$MINIONE_ONNXRUNTIME_ROOT/include/onnxruntime_cxx_api.h"
file -L "$MINIONE_ONNXRUNTIME_ROOT/lib/libonnxruntime.so"
```

最后一行应包含 `ARM aarch64`。环境变量指向同时包含 `include/` 和 `lib/` 的解压目录。构建脚本会将其交给 CMake。部署完成后保留该目录，运行时仍需加载其中的动态库。

## 4. 从开发电脑复制源码

**在开发电脑上**，从仓库根目录打包当前工作区。此方法会保留尚未提交的 SDK、脚本和模型，排除本机编译产物与 Conda 环境。传输前核对包内是否含有只属于开发电脑的配置。

```bash
cd /home/zsp/deploy/minione_sdk
tar --exclude='./.git' --exclude='./build' --exclude='./install' \
  --exclude='./log' --exclude='__pycache__' \
  -czf "$HOME/minione-src.tar.gz" .
```

将 `~/minione-src.tar.gz` 用 U 盘或 SCP 复制到 Jetson 用户的主目录。网线传输步骤见 [Orin 网线直连与 SSH 登录](Jetson-Orin网线直连与SSH登录.md#5-通过网线传输-minione-项目)。**回到 Jetson**，首次部署解压到空目录。若目标目录已有标定文件，先单独保存并使用新目录，避免覆盖。

```bash
mkdir -p "$HOME/deploy/minione_sdk"
cd "$HOME/deploy/minione_sdk"
tar -xzf "$HOME/minione-src.tar.gz"
ls -lh build.sh run.sh minione_sdk/policy/{policy.onnx,locomotion.yaml} \
  minione_sdk/config/minione.yaml assets/robot/Minione/urdf/Minione_21dof.urdf
```

仓库根目录和其中的 `minione_sdk/` 子目录都要保留。底层驱动依赖根目录的 `include/`、`src/` 和 `lib/`，ROS 2 安装阶段还会复制 `assets/` 中的 URDF 和网格。

## 5. 编译实机程序

每次打开新的编译终端，先执行以下三行。建议用未激活 Conda 的 Bash，避免混用系统 ROS 2 和其他 Python 环境。

```bash
cd "$HOME/deploy/minione_sdk"
source /opt/ros/humble/setup.bash
export MINIONE_ONNXRUNTIME_ROOT="$HOME/opt/onnxruntime-linux-aarch64-1.22.0"
```

在项目根目录用普通用户构建。默认并行度为 4，首次在内存较小的 Orin 上编译可先用 2。

```bash
MINIONE_BUILD_JOBS=2 ./build.sh real
```

看到 `1 package finished` 后进入下一步。构建目录是 `build/deployment/build/`，安装目录是 `build/deployment/install/`，日志在 `build/deployment/log/`。后续修改代码后，在已加载上述环境的终端运行 `./build.sh real` 即可。

## 6. 离线验收

保持 IMU 和通信板断开，在仓库根目录执行。

```bash
(
  set +u
  source build/deployment/install/setup.bash
  ros2 pkg executables minione_sdk
  node=build/deployment/install/minione_sdk/lib/minione_sdk/minione_node
  file "$node"
  ldd "$node" | grep -E 'onnxruntime|not found'
)
./run.sh --check
```

| 检查项 | 通过条件 |
| --- | --- |
| ROS 2 可执行文件 | 能看到 `minione_node`、`yesense_imu_node`、`minione_state` 和 `minione_zero` |
| 架构和动态库 | 节点为 `ARM aarch64`，`libonnxruntime.so.1` 有实际路径，所有依赖均无 `not found` |
| 配置与策略 | 打印 CAN 1、2、4、5、7 和 `Validated 21 joints and any supplied policy files without opening CAN`，程序正常退出 |

`--check` 默认加载 `minione_sdk/policy/policy.onnx` 和 `locomotion.yaml`，校验 21 轴配置及策略兼容性。它不会打开 CAN 或串口 IMU，也无法确认实际设备顺序、推理耗时和控制周期。

## 7. 可选，连接设备后检查反馈

先固定机身，确认现场可以急停，退出占用相同串口的调试工具。先单测 IMU，再做联合反馈检查。本节保留默认的 `ankle_mode: unconfigured` 和零力矩上限。实机使能前仍需核对踝机构、安装方向、关节零偏、方向与力矩上限，详见 [实机部署说明](../minione_sdk/deploy/README.md#步态策略)。

### 7.1 枚举设备与检查权限

**IMU 和电机通信共占用 Orin 的两个物理 USB 口。** IMU 单独接一个口，五路 CAN 共用另一根 USB 线连接电机通信板。两者都走 USB，无需预留板载 UART。若遥控器另有 USB 接收器，单独计算其接口。

之前在开发电脑上，电机通信板通过一根 USB 线枚举出了七个虚拟串口（`/dev/ttyACM0` 至 `/dev/ttyACM6`）。项目使用其中五个，每路 CAN 独占一个虚拟串口。换到 Orin 后先核对设备列表，无需预先指定 USB 插孔编号。

```bash
lsusb
lsusb -t
ls -l /dev/serial/by-id/ /dev/serial/by-path/
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/input/js* /dev/input/by-id/
id -nG
```

部分路径在未连接相应设备时会缺失。若实际串口由 `dialout` 组管理且当前用户不在该组，执行 `sudo usermod -aG dialout "$USER"`，完全注销并重新登录，再用 `id -nG` 确认。遥控器单独检查 `/dev/input/js0` 的读取权限，可用 `--joystick` 指定其他设备。不要用 `sudo ./run.sh` 解决权限问题。

### 7.2 单独检查 Yesense IMU

```bash
cd "$HOME/deploy/minione_sdk"
./run.sh --imu-only --imu-port auto --imu-baud 460800
```

`auto` 通过 `/dev/serial/by-id/` 寻找唯一的 CP2102N。无法唯一识别时，换成核对过的绝对路径。观察频率、RPY、角速度和加速度是否持续更新，确认 `seq_breaks` 和 `checksum_errors` 没有持续增加。用 Ctrl+C 退出后再启动下一项。

### 7.3 检查 21 轴和 IMU 联合反馈

默认电机串口按照 USB 标识 `CAF1:FFFF` 的枚举顺序选择，波特率为 4,000,000。CAN 7 使用第七个匹配的串口。若只有五个匹配端口，可显式映射全部五路，保持逻辑编号不变。优先使用唯一的 `/dev/serial/by-id/` 路径，固定 USB 插口时也可选 `/dev/serial/by-path/`。

以下示例沿用开发电脑上七个虚拟串口的枚举顺序，跳过 CAN 3 和 CAN 6。六个设备路径依次对应 IMU、腰、右腿、左臂、右臂、左腿。请按 Orin 实际枚举结果替换，避免将五路 CAN 都指向同一设备文件。参数只对本次命令有效，长期配置见 [串口映射](../minione_sdk/deploy/README.md#串口映射)。

```bash
ports=(
  --imu-port /dev/ttyUSB0
  --can-port 1=/dev/ttyACM0
  --can-port 2=/dev/ttyACM1
  --can-port 4=/dev/ttyACM3
  --can-port 5=/dev/ttyACM4
  --can-port 7=/dev/ttyACM6
)
./run.sh --check "${ports[@]}"
```

确认路径与肢体一一对应、离线校验通过后，在**同一个 Bash 终端**使用刚才的数组。整机内置 IMU 驱动默认按传感器与基座对齐处理，安装方向不同请核对 [IMU 安装角](../minione_sdk/deploy/README.md#单独检查-imu)。已有外部 ROS 2 节点发布 `/imu/data` 时，移除数组中的 `--imu-port` 一行。

```bash
./run.sh --feedback-only "${ports[@]}"
```

另开终端，查看两个话题。监测频率的命令用 Ctrl+C 结束。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /joint_states --once
ros2 topic echo /dynamic_joint_states --once
ros2 topic hz /imu/data
```

核对 21 个关节都有有效反馈、`fault` 值为零。左右腿以及左右臂分别共用相同的 ID 范围，关节数量正确仍需核对实际肢体。检查完毕后回到第一个终端按 Ctrl+C 结束。

## 8. 常见问题

| 现象 | 排查方法 |
| --- | --- |
| `ros2` 或 `colcon` 找不到 | 检查第 2 节的安装结果和 `source /opt/ros/humble/setup.bash`。若设置过 `MINIONE_ROS_ENV`，确认它没有指向其他机器的环境。 |
| 提示找不到 `gz` | 改用 `./build.sh real`，省略构建目标会进入 Gazebo 的构建步骤。 |
| CMake 找不到 ONNX Runtime | 重新执行第 5 节三行命令。确认 `MINIONE_ONNXRUNTIME_ROOT` 指向解压目录，头文件和库都存在。 |
| `Exec format error`、`file in wrong format` 或加载到了 x86 库 | 检查第 3、6 节的 `file` 结果。使用只包含源码的干净目录，在板上重新编译。 |
| `cc1plus` 被系统终止 | 先查看 `free -h` 和内核日志。若内存不足，使用 `MINIONE_BUILD_JOBS=1 ./build.sh real`。 |
| USB 已显示但无串口 | 通过 `lsusb -t` 和 `sudo dmesg --follow` 检查插拔日志、驱动绑定和断连情况。核对载板内核是否支持对应的 CP210x 或 CDC ACM 设备。 |
| `CAN 7 unavailable in auto mode` | 检查匹配到的通信端口数量，按 7.3 显式指定路径。不要为了适配 USB 顺序更改关节逻辑编号。 |
| 反馈频率约 50 Hz | 默认 `period_ms: 20` 控制状态发布。`pd_period_ms: 2` 对应有控制命令时的 500 Hz PD，策略周期为 20 ms。话题频率无法证明 PD 或策略线程的实际执行频率。 |

**验证范围**　当前 Orin NX 已完成 ARM64 原生构建、Humble 本机话题收发、启动文件解析和 21 轴默认策略离线检查。实际 USB 通信质量、关节映射以及负载下的实时性仍需在目标板验证。
