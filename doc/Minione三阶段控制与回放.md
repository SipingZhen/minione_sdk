# Minione 三阶段控制与回放

## 先用仿真检查

在仓库根目录执行。第一组命令固定基座，自动运行约 1 秒仿真并检查计算结果，无需连接设备。

```bash
./build.sh
./simulation.sh --headless --fixed-base --no-joystick --mode policy --iterations 2000
./replay.sh sim
./replay.sh sim --rviz --speed 0.5
```

体验完整的操作流程时运行 `./simulation.sh`。Gazebo 和 RViz 会一起打开。初始机器人仰卧在地面。聚焦 Gazebo，按住 `Ctrl+Shift+R` 提起机器人，并按下表切换。松开快捷键会立即撤掉支撑，机器人自然落下。每一步等终端显示 `ready` 后再输入下一组按键，提前按键不会自动生效。固定基座、`--mode policy` 和直接给 Gazebo 发送 `policy` 是保留的仿真测试入口。验证状态机时请用手柄或表中的分阶段话题值。

## INIT、STAND 和 POLICY

图形桌面上 `./run.sh` 默认打开 RViz，启动时进入 INIT 自检并等待确认。运行 `./run.sh --check` 只验证文件和模型，无法验证电机、机械行程、IMU 朝向或遥控器。

| 操作 | Xbox 手柄按钮编号 | Gazebo 的 control_mode 值 | 真机 ROS 2 服务 |
| --- | --- | --- | --- |
| INIT 自检通过后确认归零 | 停用时按 Start（7） | `init` | `/minione/confirm_zero`，Trigger |
| 到达零位后进入 STAND | 按住 LB（4），再按 Back（6） | `stand` | `/minione/stand`，Trigger |
| STAND 插值返回 INIT | LB + Back（4+6） | `switch` | 使用手柄 |
| 站稳后进入 POLICY | 按住 LB（4），再按 X（2） | `walk` | `/minione/set_policy_enabled`，SetBool true |
| POLICY 返回 STAND | LB + Back（4+6） | `back` | `/minione/stand`，Trigger |
| 全身卸力，清除策略和位置目标 | 运行时按 Start（7），或按 Home（8） | `disabled` | `/minione/set_policy_enabled`，SetBool false |

按键以当前 Xbox 手柄的实测映射为准，Minione 按 Linux joydev 从 0 开始的按钮编号读取。不同手柄的键帽和驱动映射可能不同。先在仿真核实，组合键先按住 LB（4）。默认设备为 `/dev/input/js0`，可用 `--joystick` 指定。左摇杆上下控制前后，右摇杆左右控制转向。切换到策略后先回中。使用 `--no-joystick` 时，真机通过表中服务切换，速度来自 `/cmd_vel`。速度话题超时会使速度输入归零。

- **INIT** 检查 21 轴反馈、总线、力矩配置、脚踝模式、基座 IMU 和已配置的手柄。按 Start（7） 后从实测角度插值到各关节的 0 rad。目标在关节坐标系中，保留方向、减速比和零偏。整个流程不调用电机零位重标定。到位后保持零位，等待下一次确认。
- **STAND** 从实测姿态插值到 [locomotion.yaml](../minione_sdk/policy/locomotion.yaml) 的名义姿态，按关节名映射角度和增益。可用 `--stand-config 文件.yaml` 给真机或 Gazebo 单独指定同格式的站姿和增益。该文件会同时影响 INIT 的增益，POLICY 仍使用原策略参数。
- **POLICY** 清空历史，开始 50 Hz 推理。真机工作线程按 2 ms 周期重新计算 PD。Gazebo 默认每 0.5 ms 更新物理和 PD，目标延迟 9 ms。按住快捷键进入策略时仍然悬吊。看到 `POLICY running` 后松键即可自然落地，策略持续推理。
- 归零和站立都采用 [Bumi 的线性插值](../../noetix_sdk_bumi/examples/cpp/example_policy.cpp#L372)。进入阶段时保存全部关节实测角，按 `q_des = (1 − u) × q_start + u × q_goal` 计算，进度 `u` 为经过时间除以总时长并限制到 [0, 1]。真机和 Gazebo 默认每 2 ms 更新目标，过渡至少 2 秒，根据最慢轴的速度限制延长。策略仍为 50 Hz。到位判据为各轴误差不超过 0.03 rad、速度绝对值不超过 0.25 rad/s。连续满足 300 ms 后显示就绪，进入 POLICY 需要 STAND 就绪。手柄 4+6 对应 Bumi boxing 的姿态切换，进入 INIT 或 STAND 至少 0.8 秒后即可从当前实测位置向另一姿态插值。进入 POLICY 至少 0.2 秒后按 4+6 返回 STAND。定向的 `stand` 服务仍需 INIT 就绪才能从 INIT 进入 STAND。首次到位的期限为过渡结束后 3 秒。到位后短时偏差会撤销就绪状态，重新稳定后可再次请求，连续 3 秒无法恢复就绪则停用。上述数值是当前实现的初始参数，还需实机验证。
- 真机在 IMU 缺失、姿态超限、反馈过期、总线异常、推理超时、PD 输出中断或手柄断开后停止并回到 INIT。恢复数据后仍需显式确认。按钮停用依靠通信链路，关闭 RViz 也不会停机。实机运动前需支撑机身、核对整段行程并准备独立急停。

查看最新状态和阻止运动的原因可在已加载工作区的终端执行

```bash
ros2 topic echo /minione/control_state --qos-durability transient_local
```

**当前实机配置仍会阻止运动。** [minione.yaml](../minione_sdk/config/minione.yaml) 采用 `ankle_mode: unconfigured`，21 个 `max_effort_nm` 均为 0。按实际机构和已验证的关节侧力矩上限配置。并联脚踝需要左右两套真实解算器。当前 IMU 安装在 `waist_yaw_link`，部署程序按实际腰关节角和速度转换到当前模型需要的基座坐标系。请核对[模型帧、传感器帧与诊断话题](../minione_sdk/deploy/README.md#策略参数与-imu-坐标系)。普通 `./run.sh` 默认等待外部 `/imu/data`。

## 电机侧与关节侧

```cpp
const auto frame = robot.read_feedback();
const auto& motor = frame.motors[i];  // can_port, motor_id, stamp, state
const auto& joint = frame.joints[i];  // position_rad, velocity_rad_s, effort_nm...
```

一次读取在同一把锁内复制两层数据。下标采用整机 YAML 的 SDK 顺序，各路实际反馈时间可从电机侧 stamp 查看。使用前检查 valid 和 fault。ROS 2 的 `/minione/motor_states` 使用 `can_7_id_5` 这样的物理地址，`/joint_states` 使用 URDF 关节名。

1. 原始电机反馈经方向、零偏和传动比换算后进入 [MinioneTransmission::to_joints](../minione_sdk/include/minione_sdk/transmission.hpp)。现阶段按原值返回。策略、PD 和 RViz 使用关节量。保留 Bumi 兼容字段 `RobotHardwareStatus::motor_data` 的关节侧语义，新代码可调用 `joint_states()`。
2. PD 计算和限幅在关节侧完成。`to_actuator_efforts` 目前同样透传。硬件层随后换算方向与传动比，并按驱动协议量化。
3. 注入的左右 [AnkleTransmission](../minione_sdk/include/minione_sdk/ankle_transmission.hpp) 分别覆盖 pitch 和 roll 的反馈与力矩映射。Gazebo 和 MuJoCo 直接给出关节量。

## 记录与回放

`./run.sh` 在 `logs/real/` 下记录，`./simulation.sh` 和 `./minione_sdk/mujoco/run.sh` 在 `logs/sim/` 下记录。每次创建一个含时间、来源和进程号的独立目录。三个入口均接受 `--no-record`。单独检查、仅 IMU 模式不创建整机日志。原有仿真 `--log` 可独立使用。

| 文件 | 频率和内容 |
| --- | --- |
| session.txt、joints.csv | 来源、脚踝配置、SDK 顺序、CAN/ID、实际使用的限幅值和标定参数 |
| policy.onnx、policy.yaml | 加载策略时保存的模型和配置快照。新会话带 `parameters onnx_v1`，复算使用模型元数据。旧会话沿用所存 YAML 数值 |
| policy.csv | 每次成功推理一行。时间、推理编号、355 个实际输入、21 个原始动作及 21 个裁剪后动作，使用策略顺序 |
| control.csv | 每次有效仿真步或真机工作循环一行。时间、阶段、对应推理编号、输出有效标志、写入结果、基座位姿、逐轴反馈、目标、增益、前馈与力矩 |
| finished.txt | 正常结束时记录控制与推理队列各自的丢帧数，再记录两类已写入行数 |

`time_ns` 是单调时钟或仿真时间，跨进程不能直接比较。两张表按 `inference_id` 关联，同一动作通常对应多次 PD。编号 0 表示此帧未应用推理结果。复位时仿真时间可回退，推理编号继续递增。观测由 5 个 71 维帧按从旧到新堆叠。每帧依次为 3 维速度指令、3 维角速度、横滚和俯仰、21 维关节位置偏差、21 维关节速度、21 维上一动作。

`tau_joint` 是限幅后的关节命令，`tau_sent` 是发送给驱动的电机侧量化目标或提交给仿真器的力矩，`tau_motor_feedback` 是最新电机反馈，`tau_feedback` 是关节侧反馈。单位均为 N·m。仅在 active=1 且 write_ok=1 时分析完整命令。真机写成功只代表主机完成串口写入，反馈可能来自前一周期。Gazebo 反馈是关节传递力矩在铰链轴上的投影，MuJoCo 读取 actuator_force。两套仿真均用关节值填充对应电机列。

```bash
./replay.sh                         # 最近一次记录
./replay.sh real                    # 最近一次真机记录
./replay.sh sim --rviz --speed 0.5  # 最近一次仿真，半速显示
./replay.sh logs/sim/具体目录 --rviz --once
```

离线程序重新执行 ONNX、动作裁剪、关节目标映射和 PD 限幅。直接驱动还会复查电机换算和量化。并联机构缺少实际模型时跳过电机侧复算。只有反馈或站姿数据时跳过 ONNX。丢帧、行数异常、串口写入失败或计算偏差超限会返回非零。输出的 `peak_sent_feedback_delta_nm` 是下发和反馈的最大瞬时差，包含时延和物理响应，不作为复算误差。

RViz 使用本机 ROS 域 108，可用 `MINIONE_REPLAY_ROS_DOMAIN_ID` 覆盖。只发布回放时钟、关节反馈和模型 TF，不启动硬件节点。显示按约 50 Hz 抽样，结束后保留最后姿态，`--once` 会自动关闭。真机数据没有全局位置估计，按固定原点显示，策略控制期间的基座旋转取自 IMU。空闲及无 IMU 的帧使用单位姿态。回放不会重建接触动力学或驱动真实电机。

全频 CSV 数据量较大，2000 Hz 仿真每秒可产生约 9 MB 数据。后台线程异步写盘，队列满时记丢帧。启动前可用空间不足 1 GiB 会提示关闭记录，运行中低于该值会停止写入并报告异常。请正常退出使队列写完，保留完整会话目录。自动日志已加入 Git 忽略规则。

## 无硬件回归测试

```bash
./build.sh real
./minione_sdk/tests/run.sh
```

测试使用本机 ROS 域 109、五个伪终端、合成的 21 轴数据和模拟 IMU。检查原始与关节侧力矩、拒绝越级、归零、站立、策略、IMU 中断停用以及复算。测试文件写入临时目录，不修改实机配置。
