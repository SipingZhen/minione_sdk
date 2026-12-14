# Jetson Orin NX 操作记录

记录日期为 2026-12-13，时间采用北京时间。对象为 Minione 当前使用的 NVIDIA Orin NX Developer Kit，主机名为 `ubuntu`，登录用户为 `nvidia`。本文记录这台板实际发生的变更及验证结果。只读查询按目的归并，历史变更命令仅供审计，**无需在已配置的机器上重放**。文档不保存登录口令。

## 变更总览

**截至 2026-12-13 13:52，Orin 已能在本机 RViz 2 中显示 21 轴真实反馈和上身 IMU 姿态。** 复查时实时预览仍在运行。此次 Orin 部署只验证到反馈显示，未启动行走策略、下发力矩、回零或重新标零。

| 范围 | 已保存的修改 | 当次运行状态和复查结果 |
| --- | --- | --- |
| 网线直连（第 1 节） | Orin 的 `PC` 连接绑定 `eth0`，地址为 `192.168.50.2/30`。开发电脑单独保存 `192.168.50.1/30` | 两端直连 SSH 可用，原有网络和默认路由保留 |
| 原厂启动与串口（第 2～3 节） | 禁用原厂 GNOME 启动项，取消 `/etc/rc.local` 执行权限。原厂工程和 Noetic 仍在 | 已关闭板载 `can0`，卸载模拟 USB 模块，移除 5 个模拟口。保留 Jetson 的 `ttyGS0` 和真实通信板的 7 个接口 |
| ROS 与推理环境（第 4、6 节） | 宿主机保留 Ubuntu 20.04。新增独立的 Ubuntu 22.04 ARM64 用户空间、ROS 2 Humble、ONNX Runtime 1.22.0 CPU 版和命令入口。取消 Noetic 自动加载 | 用 `minione-ros2` 和 `minione-ros1` 分别进入两套环境。临时挂载仅对相应会话及其子进程生效 |
| 项目部署（第 5、7 节） | 工程复制到 `/home/nvidia/deploy/minione_sdk`，在板上原生构建。两台机器之间没有自动同步 | 通过模型、21 轴配置、依赖和 ROS 2 话题收发检查 |
| 桌面预览（第 10～11 节） | 在 Humble 内安装 RViz 2，在宿主机安装 `minione-rviz` 入口 | 临时用户服务运行在本机 ROS 域 106。未设置 RViz 或电机控制开机自启 |

第 8 节列出重启后的复查命令，第 9、11 节记录各阶段备份及恢复范围。**尚未重启验证**。本次手动关闭接口和卸载模块只改变当次运行状态，后续启动行为取决于已保存的配置。

## 日常使用

在开发电脑上运行以下命令，直接进入 Orin 的 Humble 环境。

```bash
ssh -t nvidia@192.168.50.2 minione-ros2
```

看到 `(humble)` 提示符后，在项目目录检查当前环境。只有改动代码或构建配置后才需要重新运行 `./build.sh real`。

```bash
cd ~/deploy/minione_sdk
echo "$ROS_VERSION $ROS_DISTRO"
ros2 pkg prefix minione_sdk
./run.sh --check
```

| 当前位置 | 命令 | 结果 |
| --- | --- | --- |
| Orin 宿主机 | `minione-ros2` | 进入 Humble 交互终端。从主目录进入时默认切到项目根目录 |
| Orin 宿主机 | `minione-ros2 ./build.sh real` | 在独立环境内编译实机程序 |
| Orin 宿主机 | `minione-ros2 ./run.sh --check` | 校验配置和模型，不打开 CAN 和串口 IMU |
| Orin 宿主机 | `ros2 pkg prefix minione_sdk` | 将单条 ROS 2 命令交给 Humble 执行 |
| Orin 宿主机 | `minione-ros1` | 手动进入旧版 Noetic 环境，不启动原厂程序 |
| 任一子 Shell | `exit` | 退出该环境。通过 SSH 直接进入时会结束这次 SSH 会话 |

在宿主机普通终端中，`ROS_DISTRO` 可为空。使用 SDK、`colcon`、`ros2 run` 或多条连续命令时，建议先执行 `minione-ros2`。不要在同一终端混合加载两套 ROS 的 `setup.bash`。

### 在 Orin 显示器上查看机器人

先让 `nvidia` 登录 Orin 图形桌面。在开发电脑上选用下表命令。已登录 Orin 普通终端时，去掉开头的 `ssh nvidia@192.168.50.2` 即可。切换模式前先关闭已有窗口或停止服务。

| 模式 | 在开发电脑执行 | 显示内容 |
| --- | --- | --- |
| 实时反馈 | `ssh nvidia@192.168.50.2 minione-rviz --live` | 使用真实 21 轴和 IMU，按实测腰角补偿上身转动 |
| 仅 IMU | `ssh nvidia@192.168.50.2 minione-rviz --imu` | 不打开电机串口。腰角按 0 处理，上身姿态代表整机姿态 |
| 离线 | `ssh nvidia@192.168.50.2 minione-rviz --offline` | 不读电机和 IMU，显示默认关节角。省略参数时也使用此模式，画面不能说明真实电机是否在零位 |
| 查看状态 | `ssh nvidia@192.168.50.2 systemctl --user is-active minione-rviz.service` | 仅检查服务是否运行，传感器数据有效性需另行核对 |
| 停止预览 | `ssh nvidia@192.168.50.2 systemctl --user stop minione-rviz.service` | 关闭窗口及配套节点，释放本次预览占用的串口 |

## 1. 网线直连和 SSH

最初电脑的有线网卡一直等待 DHCP，发往 Orin 的流量走了 Mihomo。先在**开发电脑**建立临时连接 `Orin-Direct-Temp`，验证直连、ping 和 SSH 后改为永久连接 `Orin-Direct`。后来再次连接时，电脑路由正确，但邻居表显示 `FAILED`。从 Orin 屏幕确认 `eth0` 没有 IPv4，原有 `static` 连接在 `usb1` 上。

我给出了 Orin 本机创建 `PC` 连接的命令，随后通过 SSH 核实该连接已保存、已启用自动连接。该命令由现场终端执行，未通过 SSH 重复添加。

| 所在端 | 网卡与连接 | 地址和持久化设置 |
| --- | --- | --- |
| 开发电脑 | `enp43s0`，`Orin-Direct` | `192.168.50.1/30`，自动连接优先级 10，不接管默认路由 |
| Orin | `eth0`，`PC` | `192.168.50.2/30`，IPv4 手动、自动连接、`ipv4.never-default=yes` |
| Orin 其他接口 | `usb1` 和原有网络 | 保留。未将网线直连改成网关或开启网络共享 |

检查时 SSH 服务处于运行状态，使用已记录的主机密钥进行校验。通过临时 SSH 复用连接完成检查、文件传输和构建，结束后关闭连接。没有改动 SSH 服务配置、口令、防火墙或 sudo 授权规则。网络排查见 [网线直连与 SSH 登录](Jetson-Orin网线直连与SSH登录.md)。

## 2. 变更前调查

| 检查对象 | 结果 |
| --- | --- |
| 系统、架构和资源 | Ubuntu 20.04.6 LTS，ARM64，Jetson Linux R35.6.0，内核 `5.10.216-rt108-tegra`。检查时可见 8 个 CPU、约 15 GiB 内存和 91 GiB 可用磁盘 |
| 开机服务与计划任务 | 查询 systemd 系统和用户服务、失败项、定时器、cron、传统 init、`rc.local`、udev 规则、Shell 配置及桌面自启目录 |
| 桌面登录 | GDM 自动登录 `nvidia`。GNOME 自启项 `hi_robot_start.sh.desktop` 触发原厂脚本 |
| 运行状态 | 查阅本次启动日志、`~/.ros/log/`、进程、ROS Master 端口和设备占用。变更前原厂控制节点已经退出，仍有模拟串口及板载 CAN 初始化留下的状态 |
| 原厂 ROS | 已安装 `/opt/ros/noetic`。原 `~/.bashrc` 自动加载 Noetic 和原厂变量 |
| 安装条件 | 检查磁盘、网络、DNS、镜像和软件源可达性、sudo、挂载命名空间及构建工具。未发现已配置的 Docker 服务，最终使用独立 Linux 用户空间 |

### 原厂机器人程序的启动链

桌面文件 `~/.config/autostart/hi_robot_start.sh.desktop` 指向 `/home/nvidia/hi_footstep_multi_motion/hi_robot_start.sh`。读取了启动脚本、虚拟 USB 初始化程序、Python 转发程序及 ROS launch 文件。下表描述原厂脚本尝试执行的操作。检查时没有再次运行该脚本。

| 启动环节 | 原厂程序和作用 |
| --- | --- |
| 网络 | 打开回环接口组播并添加 `224.0.0.0/4` 的回环路由。此次没有手动删除现有路由 |
| 虚拟通信板 | `quickstart-dummy_hcd/init-dummy_hcd.sh` 会重新绑定 USB 主控，并用 `dummy_hcd` 和 `g_serial` 模拟多串口设备 |
| 腿部 | `lively_fake_communication.py 2` 指定两个虚拟端点 `ttyGS1`、`ttyGS2`。脚本查找的目标标识是 `FAE1:FFFF`，本次没有验证其转发效果 |
| 两臂 | `read_single_can3.py`、`read_single_can4.py` 分别在 `ttyGS3`、`ttyGS4` 处理协议应答。脚本会先启动、停止，再启动这些 Python 程序 |
| 其他关节 | `hand_voice_control_hi_dual_set.launch`、`head7.launch`、`waist_lock.launch` 分别用于双臂、头部和腰部 |
| 传感器和运动策略 | `pai_control/bringup.launch` 启动 Yesense IMU、手柄节点，`control.launch` 启动 `pai_control_node`。原脚本还包含批量更改串口设备权限的操作 |

原脚本创建 5 个模拟串口，已核实上述 4 个程序端点。没有在这条启动链中确认第 5 个端点的具体用途。没有把这些模拟口直接对应到 Minione 的五路真实 CAN。

## 3. 备份和关闭原厂自启

约 13:21，在 Orin 宿主机新建备份目录 `/home/nvidia/minione-factory-backup-20261213-WuEGxX/`。这是配置备份，范围限于下表，原厂工程仍保留在原位置。

| 备份文件 | 来源及实际处理 |
| --- | --- |
| `hi_robot_start.sh.desktop` | 保存原 GNOME 配置。现用文件的 `Hidden` 从 `false` 改为 `true`，`X-GNOME-Autostart-enabled` 从 `true` 改为 `false` |
| `sim2real.sh.desktop` | 原本已禁用，指向的 `~/hi_pkg_pai/sim2real.sh` 当时不存在。未修改 |
| `sim2real_master.state` | 记录原 `sim2real_master.service` 状态为 `disabled`。该服务指向 `/opt/hightorque_pi_rl/sim2real.sh`，一直未启用。此文件只记录状态，不含服务定义 |
| `rc.local` | 备份 `/etc/rc.local`。确认内容仅初始化板载 CAN 后将权限从 `0755` 改为 `0644`，保留原内容 |
| `.bashrc` | 备份 `/home/nvidia/.bashrc`，随后调整 ROS 加载方式，详见第 6 节 |

**板载 CAN 和 USB 通信板分开处理。** 原 `rc.local` 会加载 `can`、`can_raw`、`mttcan` 并将 `can0` 设为 1 Mbit/s。取消执行权限后执行了 `sudo systemctl daemon-reload`。检查当时 `can0` 收发计数均为零，随后用 `sudo ip link set can0 down` 关闭该接口。未卸载板载 CAN 驱动。

本次开机时 `rc.local` 已运行过，因此 `rc-local.service` 仍可能显示 `active (exited)`。复查时它的单元状态为 `static`，文件不可执行，`can0` 为 `DOWN`。没有重启整机验证下次启动。

### 清除本次已创建的模拟串口

1. 用 `lsusb`、`/sys/class/tty`、`/sys/class/udc`、`lsmod`、`udevadm` 和 `fuser` 区分真实 USB、原厂模拟设备及 Jetson 自身的 USB 功能。
2. 确认 `dummy_udc.0` 绑定 `g_serial`，产品名为 `hightorque fake communication`。确认 `ttyGS0` 属于 Jetson 自带的 `l4t` 功能并由 `agetty` 使用，模拟端点 `ttyGS1`～`ttyGS5` 和 `ttyACM0`～`ttyACM4` 当时没有进程占用。
3. 在上述条件成立后，依次执行 `sudo rmmod g_serial` 和 `sudo rmmod dummy_hcd`。模块卸载仅影响当前运行状态。关闭原厂桌面自启项可阻止原启动链下次登录时再次加载它们。没有设置全局模块黑名单。
4. 再次检查设备，确认 Jetson 的 `3550000.xudc`、`l4t`、`ttyGS0`、真实 USB 通信板和 SSH 均保留。未解绑真实 USB 主控，未卸载 `cdc_acm`。原有 `/etc/udev/rules.d/99-livelybot.rules` 未修改，仍对部分串口设置 `0777` 权限。

### 清理后的真实串口快照

模拟设备和真实通信板的 USB 标识都是 `CAF1:FFFF`，只看 VID、PID 无法区分。清理前有 5 个模拟 ACM 口和 7 个真实 ACM 口，清理后只剩 `HT_COMM_7CAN` 的 7 个口。此次观察到的 `/dev/serial/by-id/` 名称前缀为 `usb-Livelybot_HT_COMM_7CAN_2024051701-`。

| 接口后缀 | 当时的设备路径 | 接口后缀 | 当时的设备路径 |
| --- | --- | --- | --- |
| `if00` | `/dev/ttyACM5` | `if02` | `/dev/ttyACM6` |
| `if04` | `/dev/ttyACM7` | `if06` | `/dev/ttyACM8` |
| `if08` | `/dev/ttyACM9` | `if0a` | `/dev/ttyACM10` |
| `if0c` | `/dev/ttyACM11` | | |

这份快照仅说明 USB 接口与 Linux 设备文件的关系。重新插拔或重启后编号可能改变。本次没有修改 `can_ports`、关节 ID、标定或力矩配置。实际运行前仍要核对各接口与肢体的对应关系，尤其不能把 `ttyACM10` 和 `ttyACM11` 的排序当作 CAN 编号。

## 4. 安装独立的 ROS 2 Humble 环境

约 13:21～13:25 完成传输、安装和入口配置。保留宿主机 Ubuntu 20.04 与 Noetic，在 `/opt/minione-humble` 建立 Ubuntu 22.04.5 ARM64 根文件系统。没有重刷 JetPack、替换内核、升级驱动、给宿主机添加 Jammy 软件源或安装 Docker 服务。

### 安装材料与校验

| 材料 | 实际操作 |
| --- | --- |
| ROS 基础镜像 | 在开发电脑获取 [ROS 官方镜像](https://hub.docker.com/_/ros) `ros:humble-ros-base-jammy` 的 Linux ARM64 清单，下载 10 层文件。逐层校验 SHA-256，检查删除标记并按清单顺序传输、解包 |
| 额外依赖 | 在开发电脑从 ROS 2 Ubuntu Jammy 镜像站获取 ARM64 软件索引，用 ROS 密钥验证 `InRelease` 签名，比对索引及两个软件包的 SHA-256。将软件包传到新根目录的 `tmp/`，在 `chroot` 里用 `dpkg -i` 安装，并执行 `dpkg --audit` |
| 基础包 | `ros-humble-ros-base` 版本 `0.10.0-1jammy.20261107.004845`，包含项目所需的 ROS 2 基础库。环境已有 GCC、CMake、colcon、tf2 和 robot_state_publisher |
| 补装包 | `ros-humble-control-msgs` 版本 `4.9.0-1jammy.20261106.144630`，`ros-humble-joint-state-publisher` 版本 `2.4.0-1jammy.20261106.161356` |
| ONNX Runtime | 将已校验的 Linux ARM64 1.22.0 CPU 版解压至宿主机 `~/opt/onnxruntime-linux-aarch64-1.22.0`，提供 `include/` 和 `lib/`。没有配置 TensorRT 或 CUDA 推理。RViz 后续安装见第 10 节 |
| 清理 | Orin 的 `~/opt/minione-setup/` 中保留 `manifest.json`、`checksums`、入口脚本副本和 `build.log`。校验后删除 10 个镜像层压缩包。两个额外的 `.deb` 在复查时仍位于 `/opt/minione-humble/tmp/`，该位置不作长期备份 |

以下为当时使用的标识。镜像仓库的清单摘要与保存到本机后重新序列化的 JSON 文件哈希分别列出。

```text
ARM64 镜像清单 digest
sha256:fe235b3680bd63d264d3ddb3db1b23f7022b42a9039859d95c56ec52ed79c822
~/opt/minione-setup/manifest.json
1991b2fcebe080e6d0d4a56de547c5a15320e4d0f9b235d7fbcd9c49e45779ad
onnxruntime-linux-aarch64-1.22.0.tgz
bb76395092d150b52c7092dc6b8f2fe4d80f0f3bf0416d2f269193e347e24702
ros-humble-control-msgs.deb
b11fb40d7f05a454dd419fdca5b9a6e947a2314e65476bd09bfb460dc1c21286
ros-humble-joint-state-publisher.deb
98227c2ff0b607f76e805a7e3d8e74ae2e24c131f7e4d7c49dc581b8044b72e9
```

### 文件系统、用户和权限

- 在新根目录内创建 `nvidia` 用户和组，UID、GID 均为 `1000`，匹配宿主机。创建部署目录、ONNX Runtime 挂载点及 `/run/udev`。补齐容器内缺失的 `render`、`i2c` 和 `gpio` 组名，限制传入的附加组。没有把宿主机的全部管理员组传入。
- 将新环境的 `/etc/localtime` 原链接保留为 `localtime.image`，设置常规挂载点，并将新环境的 `/etc/timezone` 设为 `Asia/Shanghai`。宿主机时区未改。
- 入口以已有的 `sudo -n` 权限执行 `unshare --mount --propagation private`，临时绑定设备、系统信息、项目和推理库。再以 `env -i` 清空继承的环境变量，由 `chroot --userspec=1000:1000` 切换到普通用户执行命令。
- 每次进入时递归绑定 `/dev`、`/sys`、`/proc`、`/run/udev`、`/home/nvidia/deploy`、`/home/nvidia/opt/onnxruntime-linux-aarch64-1.22.0`，并绑定宿主机的 `/etc/hosts`、`/etc/resolv.conf`、`/etc/hostname` 和 `/etc/localtime`。未写入 `/etc/fstab`。
- 两套环境有不同的用户空间、Python、依赖库、Shell 初始化文件和 ROS 日志目录。ROS 2 内的 `~/.ros` 对应宿主机的 `/opt/minione-humble/home/nvidia/.ros`。两边共用内核、网络、硬件设备和绑定的目录，不能同时用两套程序控制同一硬件。

## 5. 迁移 Minione 项目

开发电脑源目录为 `/home/zsp/deploy/minione_sdk`。在 Orin 确认目标不存在后，新建 `/home/nvidia/deploy/minione_sdk`，通过 tar 和 SSH 管道复制实际工作区。传输了 `README.md`、`CMakeLists.txt`、`build.sh`、`run.sh`、`simulation.sh`，以及 `assets/`、`lib/`、`include/`、`minione_sdk/`、`src/`、`example/`、`robot_param/` 和 `doc/`。包含当时尚未提交的源文件，排除了 Python 缓存，没有复制开发电脑的 `.git`、`build/` 或 Conda 环境。

| 路径 | 用途 |
| --- | --- |
| `~/deploy/minione_sdk/minione_sdk/config/minione.yaml` | 实机默认配置，CAN 1、2、4、5、7 均为 `auto` |
| `~/deploy/minione_sdk/minione_sdk/policy/` | 默认 `policy.onnx` 和 `locomotion.yaml` |
| `~/deploy/minione_sdk/build/deployment/build/` | Orin 本机编译的中间产物 |
| `~/deploy/minione_sdk/build/deployment/install/` | ROS 2 安装目录和环境设置 |
| `~/deploy/minione_sdk/build/deployment/log/` | colcon 构建日志 |

两台机器的项目是独立副本，没有创建自动同步任务。Orin 的宿主机和 Humble 环境通过绑定目录共享同一份板上代码。环境使用方法见 [ARM64 环境配置](Jetson-Orin-ARM64环境配置.md)，程序参数见 [实机部署说明](../minione_sdk/deploy/README.md)。

## 6. 将 Noetic 改为手动加载

编辑宿主机 `/home/nvidia/.bashrc` 前，与原备份逐字节比较。将 `~/.local/bin` 加入命令搜索路径，放在非交互式 Shell 提前返回之前，使 SSH 单条命令也可以使用入口。移除末尾的 FishROS Noetic 自动初始化、原厂 ROS 变量以及同一段中的旧地址注释。原配置仍收录于备份。

| 宿主机上的文件 | 功能 |
| --- | --- |
| `/usr/local/bin/minione-ros2` | 进入独立挂载空间，限制运行用户与附加组，选择工作目录 |
| `/opt/minione-humble/etc/minione-entry` | 处理交互式终端与单条命令两种启动方式 |
| `/opt/minione-humble/etc/minione-humble.bash` | 加载 Humble，设置 `MINIONE_ONNXRUNTIME_ROOT`，在项目编译后加载 `local_setup.bash` |
| `~/.local/bin/ros2` | 将普通终端的 `ros2` 命令交给 Humble |
| `~/.local/bin/minione-ros1` | 用干净环境开启 Noetic 子 Shell |
| `~/.config/minione/noetic.bash` | 在该子 Shell 内加载 `/opt/ros/noetic/setup.bash`，恢复 `ROS_MASTER_URI=http://127.0.0.1:11311`、`ROS_IP=127.0.0.1` 和 `ROBOT_NAME=hi` |

四个安装脚本的同名副本保存在 `~/opt/minione-setup/`。附录收录了这些文件及后续新增的 RViz 入口。`minione-ros2` 依赖当前用户已有的非交互 sudo 权限。若以后收紧 sudo 策略，需一并检查这个入口。

## 7. 首次部署的离线测试

| 测试 | 观察结果 |
| --- | --- |
| 新 SSH 会话 | 普通 Shell 未自动加载 Noetic，可找到 `ros2`、`minione-ros1` 和 `minione-ros2`。指定 `ssh -t nvidia@192.168.50.2 minione-ros2` 后进入 `(humble)`，工作目录为 `/home/nvidia/deploy/minione_sdk` |
| ROS 版本隔离 | Humble 中 `ROS_VERSION=2`、`ROS_DISTRO=humble`，没有 `roscore` 或原厂 ROS 1 环境变量。Noetic 中为 `1`、`noetic`，可找到 `roscore`，未加载 ROS 2 |
| ARM64 原生构建 | 执行 `minione-ros2 ./build.sh real`。首次构建一个包成功，约 60 秒。随后再次增量编译成功 |
| 二进制检查 | `file` 显示 `minione_node` 为 ARM aarch64，独立环境内 `ldd` 找到 `libonnxruntime.so.1`，无缺失依赖 |
| ROS 2 接口 | `ros2 pkg executables minione_sdk` 列出 `minione_node`、`minione_state`、`minione_zero`、`yesense_imu_node` 和 `recalibrate_zero.sh`。用 `--show-args` 解析启动文件，未启动硬件节点 |
| 话题收发 | 在 Orin 上用两个 rclpy 节点收发 `std_msgs/String`，收到 `ROS 2 Humble OK`。测试临时使用 `ROS_LOCALHOST_ONLY=1` 和 `ROS_DOMAIN_ID=106`，未将它们写入默认环境 |
| 离线配置 | 多次运行 `./run.sh --check`，校验默认模型和 21 轴配置通过，打印 `Validated 21 joints and any supplied policy files without opening CAN` |
| 清理后的复查 | 原厂桌面入口已隐藏并禁用，`sim2real_master` 保持 `disabled/inactive`，`g_serial` 和 `dummy_hcd` 未加载，只剩 1 个 `CAF1:FFFF` 物理设备。检查时没有进程占用 7 个真实 ACM 口 |

本节记录连接硬件前的检查。后续安装 RViz 2、接入真实电机和 IMU 的结果见第 10～11 节。

## 8. 以后重启后的只读复查

以下步骤供以后重启或更换通信板时使用。先在开发电脑通过普通 SSH 登录，在 **Orin 宿主机**运行。无需启动机器人控制程序。

```bash
uptime -s
nmcli -g connection.id,connection.interface-name,connection.autoconnect,ipv4.addresses connection show PC
ip -br -4 address show eth0
systemctl is-active ssh
grep -E '^(Hidden|X-GNOME-Autostart-enabled)=' ~/.config/autostart/hi_robot_start.sh.desktop
systemctl show -p UnitFileState,ActiveState sim2real_master.service
stat -c '%a %n' /etc/rc.local
ip -br link show can0
lsmod | grep -E '^(dummy_hcd|g_serial) ' || true
lsusb -d caf1:ffff
ls -l /dev/serial/by-id/
ros2 pkg prefix minione_sdk
minione-ros2 ./run.sh --check
```

期望 `PC` 仍在 `eth0` 上使用 `192.168.50.2/30`，桌面自启配置为 `Hidden=true` 和 `X-GNOME-Autostart-enabled=false`，`rc.local` 权限为 `644`，无原厂模拟模块。连接真实通信板时，检查 `HT_COMM_7CAN` 是否提供 7 个接口，以及是否再次出现 `hightorque_fake_communication`。若编号变化，先核对端口映射。`--check` 不会核实物理接线。

## 9. 备份核对与按需恢复

**以下恢复建议未执行。** 仅需使用 Noetic 时，直接运行 `minione-ros1`，无需恢复原厂自启。若准备恢复出厂运行方式，应先保留后续修改，退出 Minione 和原厂控制进程，确认机构已支撑、现场可急停。恢复原厂桌面自启会在下次图形登录时尝试启动运动策略，并可能重新枚举 USB 设备。

在 Orin 宿主机核对备份，以下命令只显示差异。`diff` 返回 1 表示两份文件存在差异。

```bash
backup="$HOME/minione-factory-backup-20261213-WuEGxX"
ls -la "$backup"
diff -u "$backup/.bashrc" "$HOME/.bashrc"
diff -u "$backup/hi_robot_start.sh.desktop" "$HOME/.config/autostart/hi_robot_start.sh.desktop"
cmp "$backup/rc.local" /etc/rc.local
stat -c '%a %n' "$backup/rc.local" /etc/rc.local
```

| 需要恢复的部分 | 处理方法和影响 |
| --- | --- |
| 旧 Shell 自动加载 | 比较备份与当前 `.bashrc`，按需合并原 Noetic 段。整份覆盖会丢失之后的自定义内容，也会改变单条 SSH 命令的入口搜索路径 |
| 板载 CAN 开机初始化 | 在 `cmp` 确认内容一致后，按备份权限用 `sudo chmod 0755 /etc/rc.local` 恢复执行位，再运行 `sudo systemctl daemon-reload`。这不会立即启动 CAN |
| 原厂机器人桌面自启 | 先核对原厂工程、旧 ROS 环境和现场条件，再从备份恢复同名桌面文件。下次图形登录可能自动控制电机。不要在只想恢复串口时直接运行原厂整套启动脚本 |
| 两个旧 sim2real 入口 | 保持原来的禁用状态，不需要启用 |
| 停用 Humble | 退出 Humble 会话并结束其子进程。普通宿主机和 Noetic 仍可使用。无需删除 `~/deploy`、`~/opt` 或原厂工程 |

原厂脚本、`/opt/ros/noetic`、桌面自动登录、网络管理和 Jetson 系统服务均保留。没有制作整盘镜像。重装系统或更换板卡时，需另行备份项目、模型和机器专属标定。

## 10. 在 Orin 本机桌面启用 RViz 2

2026-12-13 约 13:38，在独立 Humble 环境补装 RViz 2。开发电脑执行 `ssh nvidia@192.168.50.2 minione-rviz` 即可在 Orin 的显示器打开默认姿态预览。详细用法见 [Orin 环境配置](Jetson-Orin-ARM64环境配置.md#在-orin-显示器上打开-minione-模型)。

- 使用独立 APT 状态目录和 Orin 上的 Jammy 包清单解析依赖，校验 144 个 ARM64 或通用包的 SHA-256，传到板上后再次校验。仅在 `/opt/minione-humble` 内安装。新增 143 个包，包括 Humble RViz 2、默认插件、Qt、Mesa 工具等，升级 `libxrender1`，没有删除包。宿主机的 GPU 驱动和 Noetic 保持原样。
- 入口原件备份在 `~/opt/minione-setup/minione-ros2.before-rviz`，同目录保存 `rviz-SHA256SUMS` 和 `rviz-install.log`。为 `minione-ros2` 增加 `--display`，按需只读绑定 X11 套接字目录、当前 GDM 会话的授权文件和 Tegra 图形库。新增 `~/.local/bin/minione-rviz` 与 `/opt/minione-humble/etc/minione-preview.launch.py`。
- 启动器使用临时用户服务 `minione-rviz.service`，不设置开机自启。预览限定本机通信，使用域 106。此阶段的离线入口显式指定 `hardware=false`。退出预览时一并关闭状态发布节点。
- 验证了本机 X11 显示器 `:0`、NVIDIA Tegra Orin 硬件渲染和 OpenGL 4.6。窗口内模型可见，RViz 全局状态正常。连续收到 3 帧各 21 轴的默认关节消息。没有启动 `minione_node`、IMU 或电机控制。

## 11. 在 Orin 上部署并验证实时预览

约 13:48，在 Orin 上备份旧入口和将被覆盖的文件，接收开发电脑传来的更新。在 Humble 环境重新执行 `./build.sh real`，板上增量构建耗时约 35.5 秒，`./run.sh --check` 通过。随后更新宿主机的 `~/.local/bin/minione-rviz`，关闭原离线窗口，启动实时预览。

### 板上入口和备份

| Orin 宿主机路径 | 用途 |
| --- | --- |
| `~/.local/bin/minione-rviz` | 当前生效的入口。已与本次部署的版本逐字节核对 |
| `~/opt/minione-setup/minione-rviz` | 安装 RViz 时留下的早期离线版。用它覆盖现用入口会失去实时预览选项 |
| `~/opt/minione-setup/before-imu-view.ZcVtIg/minione-rviz` | 更新前单独保存的旧入口，与上面的早期离线版一致 |
| `~/opt/minione-setup/before-imu-view.ZcVtIg/source.tar.gz` | 仅包含此次覆盖前的 4 个文件。未备份完整工作区、构建产物或系统镜像 |
| `/run/user/1000/systemd/transient/minione-rviz.service` | 本次会话临时生成的用户服务，13:48:53 启动。退出预览后由 systemd 回收 |

若只想查看默认姿态，使用现有入口的 `--offline` 即可，无需恢复文件。本次未执行回滚。

### 两个物理 USB 口与实测设备

一个 USB 口连接 Yesense IMU，另一个连接 `HT_COMM_7CAN` 通信板。实时预览按 `/dev/serial/by-id/` 下的设备标识选口。下表是本次接线和枚举结果，未把 `ttyUSB0` 或 `ttyACM*` 编号写成永久配置，也未新增 udev 规则。

| 设备 | USB 标识或接口后缀 | 当时的设备文件 | 用途 |
| --- | --- | --- | --- |
| IMU | Silicon Labs CP2102N | `/dev/ttyUSB0` | 460800 波特，上身 `waist_yaw_link` |
| CAN 1 | `if00` | `/dev/ttyACM5` | 腰部，ID 1 |
| CAN 2 | `if02` | `/dev/ttyACM6` | 右腿，ID 1～6 |
| CAN 4 | `if06` | `/dev/ttyACM8` | 左臂，ID 1～4 |
| CAN 5 | `if08` | `/dev/ttyACM9` | 右臂，ID 1～4 |
| CAN 7 | `if0c` | `/dev/ttyACM11` | 左腿，ID 1～6 |

CAN 3 和 CAN 6 对应的 USB 接口仍保留，本次预览未使用。表中肢体名称来自部署配置。收到对应 ID 的反馈不能单独证明物理关节的方向、零偏和接线都正确。

### 现场验证与剩余事项

- 反馈检查时，5 路 CAN 的故障状态和收发错误计数均为零。IMU 静态采样约 200 Hz，4 秒检查期间未发现校验错误。
- 实时窗口的 RViz 全局状态正常。约 3 秒内抽样得到 105 帧来自 `minione` 的 `/joint_states`，每帧均有 21 轴，另收到 602 帧 IMU 数据和 422 条 `world → base_link` 变换。419 组可配对样本中，按基座和腰角重建的上身姿态与 IMU 一致。这些是当时的观测值。
- 13:52 通过 SSH 复查，`minione-rviz.service` 仍以 `--feedback-only` 方式运行，RViz 固定坐标系为 `world`。原厂自启项仍禁用，`can0` 为 `DOWN`，未加载 `g_serial` 或 `dummy_hcd`。附录 8 个文件与板上生效版本一致。整理记录时未重启服务，也未重新打开硬件端口。
- IMU 安装角暂按与上身坐标轴对齐处理，尚未进行实物标定。预览显示倾斜和旋转，未测量整机平移。尚未验证上身 IMU 用于行走策略、脚踝解算、遥控器、实际 PD 与策略周期或带载运动。

## 附录　板上实际入口脚本

以下内容从 2026-12-13 复查时的 Orin 读取，用于审计和比对。每段对应一个文件，依赖本文列出的目录、安装包和挂载方式，不能按顺序粘贴到终端运行。

### `/usr/local/bin/minione-ros2`

```bash
#!/bin/bash
# Run Humble in private mounts. Only mounting needs root. The SDK runs as nvidia.
set -eu
if (( EUID != 0 )); then
    [[ $(id -un) == nvidia ]] || { echo "Run as nvidia" >&2; exit 1; }
    exec sudo -n /usr/bin/unshare --mount --propagation private /usr/local/bin/minione-ros2 --mounted "$PWD" "$@"
fi
[[ ${1:-} == --mounted && $(readlink /proc/self/ns/mnt) != "$(readlink /proc/1/ns/mnt)" ]] || exit 1
shift
work=$1
shift
case "$work" in
    /home/nvidia/deploy|/home/nvidia/deploy/*) ;;
    *) work=/home/nvidia/deploy/minione_sdk ;;
esac
root=/opt/minione-humble
for d in /dev /sys /proc /run/udev /home/nvidia/deploy /home/nvidia/opt/onnxruntime-linux-aarch64-1.22.0; do
    mount --rbind "$d" "$root$d"
done
for f in /etc/hosts /etc/resolv.conf /etc/hostname /etc/localtime; do
    mount --bind "$f" "$root$f"
done
gui=()
if [[ ${1:-} == --display ]]; then
    shift
    auth=/run/user/1000/gdm/Xauthority
    if [[ ! -S /tmp/.X11-unix/X0 || ! -f "$auth" || -L "$auth" || $(stat -c %u "$auth") != 1000 ]]; then
        echo "Log in to the nvidia X11 desktop on the Orin (:0) first." >&2
        exit 1
    fi
    mount -o bind,ro /tmp/.X11-unix "$root/tmp/.X11-unix"
    mount -o bind,ro "$auth" "$root/run/minione-x11/Xauthority"
    mount -o bind,ro /usr/lib/aarch64-linux-gnu/tegra "$root/opt/tegra-gl"
    gui=(DISPLAY=:0 XAUTHORITY=/run/minione-x11/Xauthority XDG_RUNTIME_DIR=/run/minione-x11/runtime
         QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1 LD_LIBRARY_PATH=/opt/tegra-gl)
fi
groups=$(id -G nvidia | tr ' ' '\n' | grep -E '^(1000|20|29|44|46|103|113|999)$' | paste -sd, -)
exec /usr/bin/env -i HOME=/home/nvidia USER=nvidia LOGNAME=nvidia SHELL=/bin/bash \
    LANG=C.UTF-8 TERM="${TERM:-xterm}" PATH=/usr/local/bin:/usr/bin:/bin \
    "${gui[@]}" /usr/sbin/chroot --userspec=1000:1000 --groups="$groups" "$root" /bin/bash /etc/minione-entry "$work" "$@"
```

### `/opt/minione-humble/etc/minione-entry`

```bash
cd "$1" || exit 1
shift
if (( $# == 0 )); then
    exec /bin/bash --noprofile --rcfile /etc/minione-humble.bash -i
fi
source /etc/minione-humble.bash || exit 1
exec "$@"
```

### `/opt/minione-humble/etc/minione-humble.bash`

```bash
source /opt/ros/humble/setup.bash || return 1
export MINIONE_ONNXRUNTIME_ROOT=$HOME/opt/onnxruntime-linux-aarch64-1.22.0
if [[ -r "$HOME/deploy/minione_sdk/build/deployment/install/local_setup.bash" ]]; then
    source "$HOME/deploy/minione_sdk/build/deployment/install/local_setup.bash"
fi
PS1='(humble) \u@\h:\w\$ '
```

### `~/.local/bin/ros2`

```bash
#!/bin/bash
exec /usr/local/bin/minione-ros2 ros2 "$@"
```

### `~/.local/bin/minione-ros1`

```bash
#!/bin/bash
# Opt-in ROS 1 session with the original factory settings. Do not source it in the parent.
exec env -i PATH=/usr/bin:/bin:/usr/sbin:/sbin:/usr/local/bin HOME="$HOME" USER="$USER" \
    LOGNAME="$USER" LANG=C.UTF-8 TERM="${TERM:-xterm}" SHELL=/bin/bash \
    DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" \
    /bin/bash --noprofile --rcfile "$HOME/.config/minione/noetic.bash" -i
```

### `~/.config/minione/noetic.bash`

```bash
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
export ROBOT_NAME=hi
PS1='(noetic) \u@\h:\w\$ '
```

### `~/.local/bin/minione-rviz`

```bash
#!/usr/bin/env bash
# Orin host entry point. Never start the policy or accept effort commands.
set -euo pipefail
mode=${1:---offline}
if (( $# )); then shift; fi
root="$HOME/deploy/minione_sdk"
command=(ros2 launch /etc/minione-preview.launch.py)
case "$mode" in
    --offline) [[ $# == 0 ]] || exit 2 ;;
    --imu|--live)
        command=("$root/run.sh" --rviz --imu-frame waist_yaw_link)
        port=auto
        while (( $# )); do
            case "$1" in
                --imu-port) port=${2:?missing IMU port}; shift 2 ;;
                --imu-baud|--imu-mount-deg) command+=("$1" "${2:?missing value}"); shift 2 ;;
                *) echo "Unknown preview option: $1" >&2; exit 2 ;;
            esac
        done
        if [[ "$port" == auto ]]; then
            devices=(/dev/serial/by-id/usb-Silicon_Labs_CP2102N_*-if*-port*)
            [[ ${#devices[@]} -eq 1 && -c ${devices[0]} ]] ||
                { echo "Specify the Yesense device with --imu-port PATH" >&2; exit 1; }
            port=${devices[0]}
        fi
        [[ -c "$port" ]] || { echo "Missing IMU: $port" >&2; exit 1; }
        command+=(--imu-port "$port")
        if [[ "$mode" == --imu ]]; then
            command+=(--imu-only)
        else
            command+=(--feedback-only)
            # The seven interfaces on HT_COMM_7CAN are numbered 00,02,...,0c.
            # Use the USB interface, never the order of ttyACM* device names.
            boards=(/dev/serial/by-id/usb-Livelybot_HT_COMM_7CAN_*-if00)
            [[ ${#boards[@]} -eq 1 && -c ${boards[0]} ]] ||
                { echo "Expected a single HT_COMM_7CAN" >&2; exit 1; }
            for bus in 1 2 4 5 7; do
                printf -v device '%s%02x' "${boards[0]%00}" "$((2*(bus-1)))"
                [[ -c "$device" ]] || { echo "Missing CAN $bus: $device" >&2; exit 1; }
                command+=(--can-port "$bus=$device")
            done
        fi ;;
    *) echo "Usage: minione-rviz [--offline | --imu | --live] [--imu-port PATH] [--imu-mount-deg R,P,Y]" >&2
       exit 2 ;;
esac
if systemctl --user is-active --quiet minione-rviz.service; then
    echo "Close the current RViz preview before switching modes." >&2
    exit 1
fi
exec systemd-run --user --collect --unit=minione-rviz --property=KillSignal=SIGINT \
    /usr/local/bin/minione-ros2 --display env ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=106 "${command[@]}"
```

### `/opt/minione-humble/etc/minione-preview.launch.py`

```python
"""Local-only preview. Tear down the state publishers when the window closes."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    path = Path(get_package_share_directory('minione_sdk')) / 'launch' / 'view_minione.launch.py'
    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=[Shutdown(reason='Minione preview closed')])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments={'hardware': 'false', 'rviz': 'true', 'imu_port': ''}.items(),
        ),
    ])
```
