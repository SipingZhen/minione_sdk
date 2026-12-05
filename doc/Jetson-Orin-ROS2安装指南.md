# Jetson Orin 安装与配置 ROS2

本指南适用于已经能进入 Ubuntu 的 Jetson Orin。安装命令、项目编译和电机节点都在 **Orin 板上**执行，可以直接用板上的终端，也可以从电脑 SSH 登录后操作。本项目的通信链路是 **Orin → USB 串口 → 高擎通信板 → FDCAN → 电机**。

## 1. 在 Orin 上确认系统版本

```bash
cat /etc/os-release
uname -m
dpkg --print-architecture
cat /etc/nv_tegra_release
```

Orin 的 `uname -m` 应显示 `aarch64`，APT 架构应显示 `arm64`。安装哪个 ROS2 发行版，按 `/etc/os-release` 中显示的 Ubuntu 版本决定。

| Orin 上的 Ubuntu | 常见 Jetson 系统 | 本指南使用的 ROS2 |
| --- | --- | --- |
| Ubuntu 22.04，`jammy` | JetPack 6，Jetson Linux R36 | **Humble** |
| Ubuntu 24.04，`noble` | 支持该 Orin 型号的 JetPack 7.2，Jetson Linux R39.2 | **Jazzy** |
| Ubuntu 20.04，`focal` | JetPack 5，Jetson Linux R35 | 先按模块和载板确认可用的 Jetson 系统镜像，本指南的 APT 步骤适用于前两行 |

如果板厂提供了定制系统，以实测版本和板厂的 BSP 支持为准。装 ROS2 可以直接使用已经正常运行的、受支持的 Ubuntu 系统。 [NVIDIA JetPack 版本与硬件列表](https://developer.nvidia.com/embedded/jetpack-archive) · [Jetson Linux R36](https://developer.nvidia.com/embedded/jetson-linux-r365) · [Jetson Linux R39.2](https://developer.nvidia.com/embedded/jetpack/downloads) · [ROS2 平台支持](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst)

## 2. 安装 ROS Base 和构建工具

用 Orin 的 Bash 终端执行。先运行 `locale charmap` 检查编码，预期为 `UTF-8`。若终端已激活 Conda 环境，先退出该环境，以便构建时使用 Ubuntu 自带的 Python。

### 2.1 启用 Ubuntu Universe

```bash
sudo apt update
sudo apt install software-properties-common ca-certificates curl
sudo add-apt-repository universe
```

### 2.2 添加官方 ROS2 软件源并安装

下面的命令根据 Ubuntu 代号自动选择 Humble 或 Jazzy。它先安装官方 `ros2-apt-source` 软件源包，再安装对应的 ROS Base 和 `colcon` 等开发工具。子 shell 遇到错误会停止执行。

```bash
(
  set -eo pipefail
  . /etc/os-release
  orin_ubuntu_codename="${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}"

  case "$orin_ubuntu_codename" in
    jammy) orin_ros_distro=humble ;;
    noble) orin_ros_distro=jazzy ;;
    *)
      printf '本教程的安装命令适用于 jammy 或 noble，检测到 %s\n' "$orin_ubuntu_codename" >&2
      exit 1
      ;;
  esac

  orin_ros_source_version="$(
    curl -fsSL --retry 3 \
      https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | /usr/bin/python3 -c 'import json, sys; print(json.load(sys.stdin)["tag_name"])'
  )"
  test -n "$orin_ros_source_version"

  orin_ros_download_dir="$(mktemp -d)"
  orin_ros_deb="$orin_ros_download_dir/ros2-apt-source.deb"
  curl -fL --retry 3 -o "$orin_ros_deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${orin_ros_source_version}/ros2-apt-source_${orin_ros_source_version}.${orin_ubuntu_codename}_all.deb"
  sudo dpkg -i "$orin_ros_deb"

  sudo apt update
  sudo apt install "ros-${orin_ros_distro}-ros-base" ros-dev-tools build-essential cmake usbutils
)
```

如果 GitHub API 无法访问，可以从官方 Release 的 Assets 手动下载对应代号的 `ros2-apt-source` 文件，复制到 Orin 后用 `sudo dpkg -i ./实际文件名.deb` 安装。然后执行 `sudo apt update`，按系统安装 `ros-humble-ros-base` 或 `ros-jazzy-ros-base`，以及 `ros-dev-tools build-essential cmake usbutils`。 [Humble 官方 APT 指南](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst) · [Jazzy 官方 APT 指南](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst) · [官方软件源包下载](https://github.com/ros-infrastructure/ros-apt-source/releases/latest)

### 2.3 加载 ROS2 环境

Ubuntu 22.04 使用下列命令加载 Humble。

```bash
source /opt/ros/humble/setup.bash
```

Ubuntu 24.04 使用下列命令加载 Jazzy。

```bash
source /opt/ros/jazzy/setup.bash
```

加载对应环境后检查命令是否可用。

```bash
echo "$ROS_DISTRO"
command -v ros2
command -v colcon
ros2 --help
```

新开终端或 SSH 会话时，先重新执行与系统对应的 `source` 命令。

## 3. 验证 ROS2 的发布和订阅

在 Orin 上打开两个终端，也可以开两个 SSH 会话。两边先加载同一个 ROS2 环境，在终端 A 等待一条字符串消息。

```bash
ros2 topic echo /orin_install_check std_msgs/msg/String --once
```

在终端 B 发送一条消息。

```bash
ros2 topic pub --once /orin_install_check std_msgs/msg/String '{data: "orin ros2 ok"}'
```

终端 A 应输出 `data: orin ros2 ok` 后退出。这一步可以在通信板和电机都未连接的情况下完成。 [ROS2 Humble 话题教程](https://github.com/ros2/ros2_documentation/blob/humble/source/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.rst)

## 4. 在 Orin 上编译本项目

把完整仓库复制到 Orin，例如 `~/deploy/hightorque_robot`。随源码一并复制当前 Minione 的资产和配置 YAML。ROS2 包的 CMake 会回到仓库根目录编译 SDK，因此目录层级要保留。Orin 的可执行文件和安装空间在 Orin 上生成。

在已经加载 ROS2 环境的终端执行以下构建命令。

```bash
cd "$HOME/deploy/hightorque_robot/example/ros2"
colcon build --packages-select hightorque_robot_ros2_example
source install/setup.bash
ros2 pkg executables hightorque_robot_ros2_example
```

看到 `canport_feedback`、`motors_feedback` 等程序，说明工作空间已编译并加载。构建时可以先让通信板保持断开。实际仓库路径不同时，将 `cd` 和下文里的工作空间路径换成对应目录。 [项目 ROS2 工作空间](../example/ros2/README.md) · [ROS2 包构建文件](../example/ros2/src/hightorque_robot_ros2_example/CMakeLists.txt)

## 5. 配置 USB 串口并验证单电机反馈

### 5.1 检查通信板和串口访问权限

将高擎通信板的 USB 数据线接到 Orin 的 USB 主机接口。电机沿用经确认的动力供电与 FDCAN 接线。当前 SDK 通过串口识别 USB 标识 `CAF1:FFFF` 的通信板，并要求板端固件至少为 v6.0.0。 [SDK 串口识别和固件检查](../src/canport.cpp) · [实机接线与上机顺序](21自由度机器人部署建议.md)

```bash
lsusb -d caf1:ffff
ls -l /dev/ttyACM*
id -nG
```

如果实际串口属于 `dialout` 组，而且当前账号尚未加入，可以用以下命令将账号加入该组。

```bash
sudo usermod -aG dialout "$(id -un)"
```

退出并重新登录 Orin 后，用 `id -nG` 确认权限生效。SDK 启动时会打印 `[CanPortN] serial -> /dev/ttyACMx`。从电脑切到 Orin 后，按新日志重新核对物理 CAN 口与 SDK 通道号的对应关系。

### 5.2 启动单电机反馈

固定机构并确认通信板已识别。台架电机位于 **SDK 通道 1、ID 1** 时，可在已加载工作空间的终端启动反馈节点。

```bash
ros2 run hightorque_robot_ros2_example canport_feedback
```

在第二个终端先加载对应的 ROS2 环境，再用下列命令订阅反馈。

```bash
source "$HOME/deploy/hightorque_robot/example/ros2/install/setup.bash"
ros2 topic echo /motor_states
```

核对 `can_port_id`、`id`、`fault` 及位置反馈。当前 SDK 用位置 `999.0` 表示尚未收到有效位置或反馈超时。示例正常退出时会发送停止帧，测试期间由该节点独占串口。 [单轴反馈源码](../example/ros2/src/hightorque_robot_ros2_example/src/canport_feedback.cpp) · [反馈说明](使用文档.md)

### 5.3 切换到 Minione 拓扑

补齐实机的通道号、电机 ID 和关节映射，确认拓扑中的 `robot.canport` 已填写后，停止上面的单轴节点，再通过入口 YAML 启动整机反馈。

```bash
ros2 run hightorque_robot_ros2_example motors_feedback --ros-args \
  -p robot_config:="$HOME/deploy/hightorque_robot/robot_param/minione_21dof_config.yaml"
```

仓库里的 Minione 模板目前是零个启用通道。填表时将核对过的地址按通道整理进 `robot.canport`，并在 Orin 上核查每轴反馈。实机控制周期和反馈时延应在目标主控负载下测量。 [Minione 拓扑模板](../robot_param/minione_21dof_params.yaml) · [整机部署建议](21自由度机器人部署建议.md)

## 6. 常见问题

| 现象 | 排查方法 |
| --- | --- |
| `Unable to locate package ros-...-ros-base` | 核对 Ubuntu 代号、软件源包和 `sudo apt update` 的结果。Jammy 对应 Humble，Noble 对应 Jazzy |
| `ros2` 或 `colcon` 找不到 | 检查是否加载对应的 `/opt/ros/...` 环境，以及 `ros-dev-tools` 是否安装成功 |
| 编译找不到 `hightorque_robot` 源码 | 确认保留了完整仓库目录结构。已有电脑上的构建产物时，进入 Orin 上干净的源码目录重新编译 |
| 找不到 `hightorque_robot_ros2_example` 包 | 在当前终端依次加载 ROS2 基础环境和项目的 `install/setup.bash` |
| `no comm board serial ports found` | 查 `lsusb -d caf1:ffff` 和 `/dev/ttyACM*`，核对 USB 数据线、Orin 主机端口和通信板状态 |
| `serial open err` 或 `Permission denied` | 查串口所属组、当前用户组和串口占用，处理后在新的登录会话中复测 |
| `/motor_states` 有消息但位置持续为 `999.0` | 检查逻辑通道、电机 ID、动力供电和 CAN 布线 |
