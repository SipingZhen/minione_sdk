# Minione Joint Sine（配置文件驱动的任意关节正弦波激励模块）

独立模块目录 `joint_sine/`，基于 `minione_robot` C++ 核心库实现（**无需 ROS 2 依赖**），通过修改 YAML 配置文件即可对 Minione 21 轴中的**任意一个或多个关节**发送**任意频率、任意振幅**的正弦波。

底层直接接入 `minione::Robot::set_joint()` 的 **500 Hz PD 控制循环**，完整复用 `direction / zero_rad / ratio` 标定、并联脚踝正逆解与雅可比力矩映射、`max_effort_nm` 力矩限幅、反馈超时保护和异常自动发 `STOP` 帧机制。

## 目录结构

```text
joint_sine/
├── CMakeLists.txt             # CMake 构建脚本（支持随根仓库构建，也支持独立构建）
├── config/
│   └── sine_config.yaml       # 核心配置文件（修改关节名、频率、振幅等参数）
├── include/joint_sine.hpp     # 配置解析、URDF 限位读取、C1 连续正弦轨迹生成器与仿真模型
├── src/
│   ├── joint_sine.cpp         # 核心算法实现
│   └── main.cpp               # 实机 / 仿真 / 离线校验主程序
├── run.sh                     # 一键启动脚本（未编译时自动编译，实机自动加串口互斥锁）
├── test_joint_sine.py         # 离线 + 仿真 + 虚拟 5 路 CAN 实机全链路自测
└── README.md
```

## 快速上手

### 1. 修改配置文件

直接编辑 [config/sine_config.yaml](config/sine_config.yaml)：

```yaml
robot_config: "../../joint_studio/minione_third_effort.yaml"

joint_name: "waist_yaw_joint"   # 改成任意 21 轴关节名
frequency_hz: 0.5               # 改成任意频率 (Hz)
amplitude_rad: 0.20             # 改成任意振幅 (rad)
center_rad: "auto"              # "auto" 表示以启动时实测角度为中心，也可填固定角度 (rad)
```

如需**同时激励多个关节**（各自不同频率和振幅），取消文件中 `targets:` 段落的注释并填写列表即可。

### 2. 离线检查配置（推荐上机前先执行）

```bash
./joint_sine/run.sh --check
```

会校验 YAML 语法、关节名称、并联脚踝参数以及 `Minione_21dof.urdf` 关节硬限位，并打印每个目标关节的 CAN 通道、电机 ID、峰值速度、峰值加速度与力矩上限。

### 3. 内置 21 轴 PD 仿真验证（无需硬件）

```bash
./joint_sine/run.sh --sim --duration 4
```

可选导出 CSV 轨迹日志用于绘图标定跟踪效果：

```bash
./joint_sine/run.sh --sim-fast --duration 5 --log-csv /tmp/sine_sim.csv
```

### 4. 上机运行

> **安全提醒**：运行前确认机器人已可靠悬空/固定、周围无碰撞风险、随时可硬件断电，且 `robot_config` 中目标关节的 `max_effort_nm > 0`（默认 `minione_sdk/config/minione.yaml` 全为 `0`，程序会拒绝运动；可用 `joint_studio/minione_third_effort.yaml` 或自行标定后的配置）。

```bash
# 按 config/sine_config.yaml 启动实机正弦波（按 Ctrl+C 立即发 STOP 帧停机）
./joint_sine/run.sh

# 也可通过命令行临时覆盖配置文件中的关节、频率、振幅或指定另一份 YAML
./joint_sine/run.sh --joint l_elbow_pitch_joint --freq 1.0 --amp 0.30
./joint_sine/run.sh --config /path/to/my_sine.yaml
```

### 5. 运行中热更新配置（可选）

在 `sine_config.yaml` 中将 `hot_reload: true`（或启动时传入 `--hot-reload`），运行期间修改并保存 `sine_config.yaml` 中的 `joint_name`、`frequency_hz`、`amplitude_rad` 后，程序会自动校验新配置并从当前实测位置平滑过渡（`ramp + fade-in`）到新的正弦波；若保存中的 YAML 存在语法或超限错误，会自动忽略并继续保持原配置运行。

## 平滑启振与安全保护

1. **零跳变中心定位**：`center_rad: "auto"` 自动以启动时实测角度作为振荡中心；若指定了固定数值 `center_rad`，程序先在 `ramp_duration_s` 内以三次平滑曲线（smoothstep）从当前位置过渡到中心位置（起止速度均为 0）。
2. **$C^1$ 连续幅值淡入**：正弦波叠加 `fade_in_s` 平滑包络 $e(t)$：
   $$q_{\text{ref}}(t) = c + e(t)\cdot A\sin(2\pi f t + \phi), \quad \dot{q}_{\text{ref}}(t) = \dot{e}(t)\cdot A\sin(2\pi f t + \phi) + e(t)\cdot 2\pi f A\cos(2\pi f t + \phi)$$
   保证启动瞬间位置与速度均连续无突变，即使高频大振幅也不会产生启振冲击。
3. **双控制模式**：
   - `control_mode: "position"`（默认）：位置 + 速度前馈 PD 跟踪。
   - `control_mode: "torque"`：直接前馈力矩正弦波（`kp=0, kd=0`，幅值单位 N·m，自动校验不超过 `max_effort_nm`）。
4. **未激励关节模式**：`other_joints_mode` 可选 `"hold"`（以 `hold_kp / hold_kd` 保持启动姿态，默认）或 `"zero_torque"`（零力矩放松）。
5. **URDF 限位与异常处理**：默认 `enforce_urdf_limits: true` 自动校验轨迹不超出 `Minione_21dof.urdf` 关节限位（台架裸电机测试时可手动改为 `false`）。收到 `SIGINT / SIGTERM`、到达 `duration_s`、或出现任意反馈超时/电机故障/CAN 错误时，立即调用 `robot.stop()` 向 5 路 CAN 发送 `STOP` 帧退出。

## 支持的 21 个关节名称

| CAN 通道 | 部位 | 关节名称 |
| --- | --- | --- |
| CAN 1 | 腰部 | `waist_yaw_joint` |
| CAN 2 | 右腿 | `r_leg_pitch_joint`, `r_leg_roll_joint`, `r_leg_yaw_joint`, `r_knee_pitch_joint`, `r_ankle_pitch_joint`, `r_ankle_roll_joint` |
| CAN 7 | 左腿 | `l_leg_pitch_joint`, `l_leg_roll_joint`, `l_leg_yaw_joint`, `l_knee_pitch_joint`, `l_ankle_pitch_joint`, `l_ankle_roll_joint` |
| CAN 4 | 左臂 | `l_arm_pitch_joint`, `l_arm_roll_joint`, `l_arm_yaw_joint`, `l_elbow_pitch_joint` |
| CAN 5 | 右臂 | `r_arm_pitch_joint`, `r_arm_roll_joint`, `r_arm_yaw_joint`, `r_elbow_pitch_joint` |

## 自动化测试

```bash
python3 joint_sine/test_joint_sine.py
```
