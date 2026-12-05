# ROS2 单电机从零上手

用 Ubuntu 电脑或已装好 Ubuntu 的 Jetson Orin，完成 **安装 ROS2 → 编译项目 → 接一台电机 → 读取反馈 → 让电机转动并停机**。第一次先在无负载台架上，用一个 CAN FD 通道和一台电机验证整条链路。电脑上通过后，能在 Orin 上用同一套源码、配置和测试步骤复验。

## 1. 确认系统并安装 ROS2

在实际连接通信板的主机上打开 Bash。电脑接通信板时在电脑上执行，通信板接 Orin 时在 Orin 的终端或 SSH 会话里执行。

```bash
cat /etc/os-release
uname -m
locale charmap
```

| 系统代号 | 使用的 ROS2 | 环境脚本 |
| --- | --- | --- |
| `noble`，Ubuntu 24.04 | Jazzy | `/opt/ros/jazzy/setup.bash` |
| `jammy`，Ubuntu 22.04 | Humble | `/opt/ros/humble/setup.bash` |

电脑常见架构为 `x86_64`，Orin 为 `aarch64`。按主机实际系统代号选发行版。终端编码应为 `UTF-8`。如果提示符显示已激活 Conda，先 `conda deactivate` 退出，使用 Ubuntu 自带的 Python 加载和构建 ROS2。系统安装细节见对应指南。 [电脑 Jazzy 安装](ROS2-Jazzy安装指南.md) · [Jetson Orin 安装](Jetson-Orin-ROS2安装指南.md)

在尚未安装 ROS2 的主机，先安装基础工具、启用 Universe，再添加官方 ROS2 软件源。已经配置好官方软件源时，可直接执行下一段的 ROS2 安装命令。首次配置 Ubuntu 22.04 时，先按官方说明确认 `systemd` 和 `udev` 已更新。Orin 的系统更新使用对应载板和 JetPack 的更新流程。 [Humble 官方安装说明](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst) · [Jazzy 官方安装说明](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

```bash
sudo apt update
sudo apt install software-properties-common ca-certificates curl
sudo add-apt-repository universe

(
  set -euo pipefail
  . /etc/os-release
  case "$VERSION_CODENAME" in
    jammy|noble) ;;
    *) printf '本安装步骤适用于 jammy 或 noble\n' >&2; exit 1 ;;
  esac
  HT_APT_VERSION="$(curl -fsSL --retry 2 --connect-timeout 10 --max-time 20 \
    https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | /usr/bin/python3 -c 'import json, sys; print(json.load(sys.stdin)["tag_name"])')"
  HT_APT_DIR="$(mktemp -d)"
  curl -fsSL --retry 2 --connect-timeout 10 --max-time 30 -o "$HT_APT_DIR/ros2-apt-source.deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${HT_APT_VERSION}/ros2-apt-source_${HT_APT_VERSION}.${VERSION_CODENAME}_all.deb"
  sudo dpkg -i "$HT_APT_DIR/ros2-apt-source.deb"
)
```

如果 GitHub API 请求失败，在官方 Release 的 Assets 中手动下载 `ros2-apt-source_<版本>.noble_all.deb` 或 `ros2-apt-source_<版本>.jammy_all.deb`，用 `sudo dpkg -i ./实际文件名.deb` 安装后继续。 [官方软件源包下载](https://github.com/ros-infrastructure/ros-apt-source/releases/latest)

下面以 Ubuntu 24.04 为例。Ubuntu 22.04 把 `jazzy` 换成 `humble`。已有 ROS2 时可用同一命令补齐编译和 USB 检查工具。

```bash
HT_ROS=jazzy
sudo apt update
sudo apt install "ros-${HT_ROS}-ros-base" ros-dev-tools build-essential cmake usbutils
source "/opt/ros/$HT_ROS/setup.bash"
echo "$ROS_DISTRO"
command -v ros2
command -v colcon
```

**通过条件**：`ROS_DISTRO` 是所选发行版，`ros2` 和 `colcon` 都能找到。下面使用两个终端，**A 运行电机节点，B 查看话题**。两个终端使用同一 ROS2 发行版。

## 2. 编译并加载电机工作区

使用完整的 `hightorque_robot` 仓库。当前电脑的目录是 `/home/zsp/deploy/hightorque_robot`。在 Orin 上操作时，将完整源码复制到板上，例如 `~/deploy/hightorque_robot`，在板上重新编译。CMake 要从 ROS2 包目录向上找到仓库里的 SDK 和串口库。 [电机包的构建方式](../example/ros2/src/hightorque_robot_ros2_example/CMakeLists.txt)

在终端 A 编译。若仓库放在别处，修改 `HT_REPO`。在 Ubuntu 22.04 对应修改 `HT_ROS`。

```bash
HT_REPO="$HOME/deploy/hightorque_robot"
HT_ROS=jazzy
source "/opt/ros/$HT_ROS/setup.bash"
cd "$HT_REPO/example/ros2"
colcon build --packages-select hightorque_robot_ros2_example \
  --cmake-args -DBUILD_SHARED_LIBS=ON
```

**终端 A 和 B 各执行一次**下面的环境加载命令。每次新开终端或 SSH 会话，用相同的 `HT_REPO` 和 `HT_ROS` 重做这一步。当前电机包需要额外加载它自己的 `local_setup.bash`。共享串口库位于构建目录，因此把该目录加入当前终端的库搜索路径。 [构建方式说明](ROS2电机与CAN联调指南.md#编译电机示例和创建配置入口)

```bash
HT_REPO="$HOME/deploy/hightorque_robot"
HT_ROS=jazzy
source "/opt/ros/$HT_ROS/setup.bash"
cd "$HT_REPO/example/ros2"
source install/setup.bash
source install/hightorque_robot_ros2_example/share/hightorque_robot_ros2_example/local_setup.bash
HT_SERIAL_LIB="$PWD/build/hightorque_robot_ros2_example/hightorque_robot/lib/serial"
export LD_LIBRARY_PATH="$HT_SERIAL_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ros2 pkg executables hightorque_robot_ros2_example
```

**通过条件**：能看到 `motors_feedback` 和 `motors_run`。也可以在接硬件前先测 ROS2 通信。在终端 B 运行 `ros2 topic echo /motor_bench_check std_msgs/msg/String --once`，在终端 A 运行 `ros2 topic pub --once /motor_bench_check std_msgs/msg/String '{data: "ok"}'`。终端 B 显示 `data: ok` 即通过。

## 3. 接一台电机并识别通信板

需要一台与当前 SDK 兼容的电机、一块高擎 USB 通信板、对应 CAN FD 和动力线束、电机规格匹配的电源，以及能独立停止驱动的台架急停。通信板固件要求 `v6.0.0` 或以上。先按实物型号的手册确认连接器针脚、电源极性及额定范围。 [高擎硬件资料和调试工具](https://www.hightorque.cn/category/service) · [SDK 固件检查](../src/canport.cpp)

```text
电脑或 Orin ── USB 数据线 ── 高擎通信板 ── CAN FD ── 电机
电机动力电源 ── 保护及急停回路 ── 按手册接电机动力端
```

1. 固定电机外壳，给输出端留出行程空间。首次用空载台架，动力断开时完成接线。按手册将 CAN_H 对 CAN_H、CAN_L 对 CAN_L。普通线性总线的两个物理末端各需要一处 120 Ω 终端，设备已启用的内置终端也计入。带电源与 CAN 的组合接头按同型号针脚定义接。 [总线终端设计](https://www.ti.com/lit/an/slla270/slla270.pdf#page=7) · [台架供电与急停](21自由度机器人部署建议.md#动力供电与急停)
2. 用 USB 数据线连接主机和通信板。板卡支持逻辑电源与电机动力分离时，可先仅给板卡上电检查 USB。`lsusb` 应识别 `caf1:ffff`，并出现通信板对应的 `/dev/ttyACM*`。如果有多个设备，可比较插拔前后的设备列表。之后按手册给电机动力侧上电，保持运动节点关闭。
3. 记录电机实际 ID 和插接的物理 CAN 口。ID 不确定时，按型号手册或官方调试助手单独查询。测试配置将使用 SDK 逻辑通道 1。启动时对照 `[CanPort1] serial -> ...` 与板卡物理口映射确认连接。SDK 按匹配串口枚举顺序编号，迁到 Orin 或重新插拔后重新核对。 [SDK 串口映射](../src/canport.cpp) · [CAN 通道映射操作](ROS2电机与CAN联调指南.md#理清物理口串口和-sdk-通道的关系)

```bash
lsusb -d caf1:ffff
ls -l /dev/ttyACM*
id -nG
```

如果通信板的串口设备归属 `dialout` 且账号缺少该组权限，执行 `sudo usermod -aG dialout "$(id -un)"`。退出登录后重新登录，用 `id -nG` 确认，再加载第 2 步的环境。测试前退出占用同一串口的调试助手或其它程序。

## 4. 创建单电机 YAML

在终端 A 执行。先把 `HT_MOTOR_ID=1` 改成刚确认的实际电机 ID，当前 SDK 接受 `1` 到 `30`。两份文件放在 `~/hightorque_single_motor`，后续的 `robot_config` 指向入口文件 `robot_config.yaml`。测试只给此处列出的轴下发目标。 [配置读取逻辑](../src/parse_robot_params.cpp) · [通道和轴的创建方式](../src/robot.cpp)

```bash
HT_TEST_DIR="$HOME/hightorque_single_motor"
HT_MOTOR_ID=1
mkdir -p "$HT_TEST_DIR"

cat > "$HT_TEST_DIR/robot_config.yaml" <<'YAML'
param_file: "./single_motor_params.yaml"
YAML

cat > "$HT_TEST_DIR/single_motor_params.yaml" <<YAML
robot:
  robot_name: "single_motor_bench"
  canport_num: 1
  canport:
    canport_1:
      canport_id: 1
      motor_num: 1
      motor:
        motor_1:
          id: ${HT_MOTOR_ID}
          name: "bench_motor"
YAML
```

`id` 填电机驱动里已有的地址。`name` 是测试标签。`param_file` 的相对路径从入口 YAML 所在目录计算。更新后重新启动节点便会读取新配置。

## 5. 先读反馈并确认零位

终端 A 启动反馈节点。它请求状态和发布反馈，正常退出时发送停机命令。 [反馈节点源码](../example/ros2/src/hightorque_robot_ros2_example/src/motors_feedback.cpp)

```bash
ros2 run hightorque_robot_ros2_example motors_feedback --ros-args \
  -p robot_config:="$HOME/hightorque_single_motor/robot_config.yaml"
```

终端 B 看 `/motor_states`。按 `Ctrl+C` 可以停止观察，终端 A 的节点继续运行。

```bash
ros2 topic echo /motor_states
```

**通过条件**：持续收到 `can_port_id: 1`、`id` 等于实际电机 ID、`fault: 0` 且 `position` 合理的反馈。`position` 是当前电机坐标系的角度，单位 rad，`velocity` 和 `torque` 的单位分别是 rad/s 和 N·m。记录当前角度以及电机零位对应的机械姿态。`position: 999.0` 表示位置无效，持续出现时排查电机供电、ID、通道和总线接线。`init ok`、话题存在或 `fault: 0` 单独出现都不足以证明电机反馈正常。 [反馈状态说明](使用文档.md#电机状态字段)

## 6. 执行第一次位置测试并停机

**`motors_run` 启动后立即给所配电机发送位置命令**。仓库默认第一个目标是绝对位置 `+0.314 rad`（约 +18°），之后每秒在 `+0.314 rad` 和 `-0.314 rad` 间切换。速度参数为 `0.314 rad/s`，加速度参数为 `3.14 rad/s²`。启用前确认从刚读到的角度到第一个目标，以及两个目标之间的整段路径都在台架的安全行程内。 [位置示例源码](../example/ros2/src/hightorque_robot_ros2_example/src/motors_run.cpp)

如果默认行程不合适，在自己的台架副本中先缩小目标范围。可用刚确认的当前角度作为中心，把源码中的 `float position = 0.314f` 改为按台架允许范围选定的偏移幅值。保留每秒翻转偏移的逻辑，把 `motor.pos_vel_acc` 的第一个参数改为 `中心角度 + position`，按台架选定速度和加速度参数，然后按第 2 步重新构建。这两个目标仍是电机坐标系下的绝对角度，测得的当前角度和实际机械行程都要核对。 [位置、速度和加速度接口](使用文档.md#控制方式和单位)

1. 在终端 A 按 `Ctrl+C` 结束 `motors_feedback`，等进程退出后再启动 `motors_run`。同一时间只让一个电机节点访问通信板串口。

   ```bash
   ros2 run hightorque_robot_ros2_example motors_run --ros-args \
     -p robot_config:="$HOME/hightorque_single_motor/robot_config.yaml"
   ```

2. 观察电机是否开始转动，用终端 B 确认实际 `position` 朝目标变化、`fault` 保持为 `0`。一秒内电机可能尚未到目标就发生切换，是否通过以运动方向、实际行程和反馈为准。
3. 确认已出现预期动作后，在终端 A 按 `Ctrl+C` 退出。示例会尝试发送停机帧，观察电机确实停止后再断电。出现反向、异常噪声、卡滞或意外动作时用硬件急停。 [停止与制动说明](使用文档.md#停止制动和程序退出)

## 7. 用失败现象定位问题

| 现象 | 先检查什么 |
| --- | --- |
| `ros2` 或 `colcon` 命令找不到 | 第 1 步的 ROS2、开发工具安装和当前终端 `source` |
| `Package 'hightorque_robot_ros2_example' not found` 或 `libserial.so` 找不到 | 第 2 步完整构建和环境加载命令，尤其是包自己的 `local_setup.bash` 与串口库路径 |
| `no comm board serial ports found` | USB 数据线、板卡供电、`lsusb -d caf1:ffff` 和实际串口设备 |
| 串口无访问权限或打开失败 | `dialout`、重新登录、是否仍有旧节点或调试助手使用该串口 |
| 有话题但位置是 `999.0` | 电机动力供电、驱动 ID、物理口与逻辑通道映射、CAN 极性和终端 |
| 有有效反馈但运动失败 | 确认终端 A 已运行 `motors_run`，再确认故障状态、当前角度与目标距离以及机械行程 |

单电机通过后，记录主机、板卡版本、物理 CAN 口、SDK 通道号、电机 ID 和实测转向。下一步按同一通道多电机，再按多通道的顺序扩展。 [ROS2 电机与 CAN 联调指南](ROS2电机与CAN联调指南.md)
