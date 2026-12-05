# Ubuntu 24.04 安装 ROS2 Jazzy

本指南面向当前这台 **Ubuntu 24.04 LTS、x86_64** 电脑。安装 **ROS Base** 和 C++ 构建工具即可编译、运行本仓库的 ROS2 电机示例。需要 RViz 时再安装桌面组件。以下命令使用 Bash。 [ROS2 Jazzy 官方安装说明](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

## 1. 确认系统和终端

```bash
uname -m
. /etc/os-release
printf '%s (%s)\n' "$PRETTY_NAME" "$VERSION_CODENAME"
locale charmap
```

这台电脑应显示 `x86_64`、`noble` 和 `UTF-8`。系统已经使用 UTF-8 时，直接进行安装。APT 安装的 ROS2 使用 Ubuntu 自带的 Python。若终端提示符显示已激活 Conda 环境，先运行 `conda deactivate`，直到退出该环境，再构建工作空间。

## 2. 添加 ROS2 软件源

启用 Ubuntu 的 Universe 软件源，并准备下载工具。

```bash
sudo apt update
sudo apt install software-properties-common ca-certificates curl
sudo add-apt-repository universe
```

安装官方 `ros2-apt-source` 软件包。下面会读取官方最新发布的版本号，下载适用于 Ubuntu 24.04（Noble）的软件源包，再用 `dpkg` 安装。这个包负责配置 ROS2 软件源和签名密钥。 [官方 ros-apt-source 仓库](https://github.com/ros-infrastructure/ros-apt-source)

```bash
(
  set -euo pipefail

  ros_apt_source_version="$(
    curl -fsSL --retry 3 \
      https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | /usr/bin/python3 -c 'import json, sys; print(json.load(sys.stdin)["tag_name"])'
  )"
  test -n "$ros_apt_source_version"

  ros_apt_download_dir="$(mktemp -d)"
  ros_apt_deb="$ros_apt_download_dir/ros2-apt-source.deb"
  curl -fL --retry 3 -o "$ros_apt_deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_source_version}/ros2-apt-source_${ros_apt_source_version}.noble_all.deb"
  sudo dpkg -i "$ros_apt_deb"
)
```

如果 GitHub API 无法访问，可以打开官方 Release 页面，手动下载 Assets 中名为 `ros2-apt-source_<版本>.noble_all.deb` 的文件，再执行 `sudo dpkg -i ./下载的文件名.deb`。 [官方下载页面](https://github.com/ros-infrastructure/ros-apt-source/releases/latest)

## 3. 安装 ROS Base 和构建工具

```bash
sudo apt update
sudo apt install ros-jazzy-ros-base ros-dev-tools build-essential cmake
```

`ros-jazzy-ros-base` 提供 ROS2 运行库和命令行工具，`ros-dev-tools` 提供 `colcon` 等开发工具。需要 RViz 等桌面组件时，可以再执行 `sudo apt install ros-jazzy-desktop`。 [ROS2 安装包说明](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst) · [开发工具包定义](https://github.com/ros-infrastructure/rep/blob/master/rep-2001.rst)

安装后加载环境并检查命令。

```bash
source /opt/ros/jazzy/setup.bash
echo "$ROS_DISTRO"
command -v ros2
command -v colcon
ros2 --help
```

预期发行版为 `jazzy`，且能看到两个命令的路径。新开 Bash 终端时先执行 `source /opt/ros/jazzy/setup.bash`。

## 4. 验证 ROS2 话题通信

这一步只发布字符串消息，可以在未接机器人的情况下完成。先打开终端 A 等待接收。

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /jazzy_install_check std_msgs/msg/String --once
```

再打开终端 B 发布一条消息。

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /jazzy_install_check std_msgs/msg/String '{data: "jazzy ok"}'
```

终端 A 显示 `data: jazzy ok` 后退出，说明本机 ROS2 的发布和订阅已经正常工作。 [Jazzy 话题命令示例](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.rst)

## 5. 编译本仓库的 ROS2 示例

在已加载 Jazzy 环境的终端编译工作空间。以下路径对应当前仓库位置。

```bash
source /opt/ros/jazzy/setup.bash
cd /home/zsp/deploy/hightorque_robot/example/ros2
colcon build --packages-select hightorque_robot_ros2_example
source install/setup.bash
ros2 pkg executables hightorque_robot_ros2_example
```

最后一条命令应列出 `canport_feedback`、`motors_feedback` 等示例。编译及列出程序都可在无硬件环境下完成。包需要使用仓库上层的 SDK 源码，请在完整仓库里构建。 [项目 ROS2 工作空间](../example/ros2/README.md) · [ROS2 包构建文件](../example/ros2/src/hightorque_robot_ros2_example/CMakeLists.txt)

确认通信板已识别，并且台架电机确实位于 SDK 逻辑通道 1、ID 为 1 后，可以在该终端启动单电机反馈示例。

```bash
ros2 run hightorque_robot_ros2_example canport_feedback
```

在第二个终端加载同一个工作空间并订阅反馈。

```bash
source /opt/ros/jazzy/setup.bash
source /home/zsp/deploy/hightorque_robot/example/ros2/install/setup.bash
ros2 topic echo /motor_states
```

反馈节点正常退出时会发送停止帧。在已固定的台架上测试，并让该节点独占串口。Minione 的 21 轴拓扑模板要补齐实机通道和电机 ID 后，才能用于整机反馈。 [单轴反馈源码](../example/ros2/src/hightorque_robot_ros2_example/src/canport_feedback.cpp) · [Minione 拓扑模板](../robot_param/minione_21dof_params.yaml)

## 6. 常见问题

| 现象 | 排查方法 |
| --- | --- |
| `Unable to locate package ros-jazzy-ros-base` | 核对系统代号为 `noble`，确认 `ros2-apt-source` 安装成功且 `sudo apt update` 无相关错误。可用 `apt-cache policy ros-jazzy-ros-base` 查看候选版本 |
| 安装开发工具时提示系统依赖版本冲突 | 检查 `/etc/apt/sources.list.d/ubuntu.sources` 是否包含 `noble-updates`、`noble-backports`，并按官方文档处理 Ubuntu 更新 |
| `ros2: command not found` | 在当前终端加载 `/opt/ros/jazzy/setup.bash`，并检查该文件是否存在 |
| `colcon: command not found` | 检查 `ros-dev-tools` 是否安装成功 |
| 导入 `rclpy` 或生成消息时报 Python 版本错误 | 用 `command -v python3` 检查。如果仍指向 Conda，退出该环境后开一个系统终端，重新加载 Jazzy 并构建 |
| `Package 'hightorque_robot_ros2_example' not found` | 确认构建成功，在运行节点的终端依次加载 Jazzy 和工作空间的 `install/setup.bash` |
| 节点提示 `no comm board serial ports found` 或 `serial open err` | ROS2 已经启动到节点层。检查通信板 USB 枚举、设备节点权限及串口占用，再核对 SDK 启动打印的通道映射 |

## 7. 以后迁移到 Orin

ROS2 发行版按 Orin 实际系统选。在 Orin 上用 `cat /etc/os-release` 确认 Ubuntu 版本。Ubuntu 24.04 对应 Jazzy。JetPack 6 的常见 Ubuntu 22.04 环境对应 Humble。将源码和 YAML 带到 Orin，在该板上重新编译，并重新核对 USB 通信板的串口映射。 [ROS 平台支持 REP-2000](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst) · [NVIDIA JetPack 6 系统说明](https://developer.nvidia.com/embedded/jetpack-sdk-621)
