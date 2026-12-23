# Minione 并联脚踝解算与调试

两台电机共同决定一只脚的俯仰角（pitch）和侧倾角（roll）。SDK 先把同侧两台电机的反馈解算成关节状态，关节 PD 再根据实测姿态计算力矩，最后把力矩分配给两台电机。算法集中在 [parallel_ankle.cpp](../minione_sdk/src/parallel_ankle.cpp)。

**当前默认配置为 `ankle_mode: unconfigured`，整机力矩上限为零。** 文中的尺寸来自模型估算，尚未用实机标定。此模式下踝关节槽位显示的是归一化电机量，不能据此判断足部姿态。确认是独立驱动时使用 `direct`，符合下文双连杆模型时使用 `parallel`。

## 1. 先在电脑上复现

以下命令均从仓库根目录运行。第一组只需要核心库，不连接 CAN。

```bash
./build.sh core
cmake --build build --target minione_ankle_test
./build/minione-deploy/minione_ankle_test
```

[单元测试](../minione_sdk/tests/parallel_ankle.cpp) 采用固定示例尺寸，分别把上电机放在 pitch 和 roll 槽。每种顺序扫描 141 × 71 个关节姿态，跳过逆解不可达的点，再验证其余点能否从电机角还原。当前示例每种顺序左脚通过 9,741 个点，右脚通过 9,958 个点，合计 39,398 次往返。测试还检查速度与加速度差分、双向力矩、功率一致性、故障和超限处理。

**修改 YAML 不会改变单元测试尺寸。** 要验证自己的参数，可先用下一组命令检查配置，再把实测值填入测试中的 `ParallelAnkleConfig cfg`。几何改变后，可达点数也可能改变，应重新核对测试中的点数断言。

### 生成临时配置并检查

下面的命令从[硬件配置](../minione_sdk/config/minione.yaml)提取注释模板，在临时文件中启用解算，保留仓库默认的零力矩上限。后续示例在同一个终端使用 `$cfg`。

```bash
cfg=$(mktemp --suffix=.yaml)
sed -e '/^# parallel_ankle:/,/^ankle_mode:/s/^# //' \
    -e 's/^ankle_mode: unconfigured$/ankle_mode: parallel/' \
    minione_sdk/config/minione.yaml > "$cfg"
echo "$cfg"
./build/minione-deploy/minione_state --check-config "$cfg"
```

已安装 ROS 2 部署环境时，可继续运行下面的检查。最后一条命令通过五个虚拟串口测试 21 轴反馈、缺失一台踝电机时整对失效、恢复后的力矩方向和槽位。它使用测试程序自己的配置。

```bash
./build.sh real
./run.sh --check --config "$cfg"
./minione_sdk/tests/run.sh
```

## 2. 对照电机槽位与坐标

SDK 按关节名找到同侧两个槽，数组顺序始终为 `[pitch 槽, roll 槽]`。在电机侧，槽名只负责定位 CAN 和电机 ID。只有解算后的两个输出才分别表示 pitch 和 roll。

| 项目 | 左脚 | 右脚 |
|---|---|---|
| 默认 pitch 槽 | CAN 7，ID 5 | CAN 2，ID 5 |
| 默认 roll 槽 | CAN 7，ID 6 | CAN 2，ID 6 |
| [URDF](../assets/robot/Minione/urdf/Minione_21dof.urdf) 的 pitch 正轴 | −Y | +Y |
| URDF 的 roll 正轴 | −X | −X |
| 模型中上杆所在侧 | +Y | −Y |
| 模型中下杆所在侧 | −Y | +Y |

以踝两轴交点为原点，X 向前，Y 向左，Z 向上。归一化电机正角绕 +Y。若某侧 ID 6 驱动上曲柄，该侧应填 `upper_slot: roll`，保留原来的关节名和数组顺序。

[Robot::Impl::update](../minione_sdk/src/robot.cpp) 在进入解算器前已经应用每台电机的方向、零偏和传动比。角度用 rad，速度用 rad/s，力矩用 N·m。

```text
m  = direction × (raw_position − zero_rad) / ratio
dm = direction × raw_velocity / ratio
τm = direction × raw_torque × ratio
```

### 用零位和三个姿态核对符号

以下数值由 `ParallelAnkle::actuator_positions()` 按模板尺寸计算，两脚均设 `upper_slot: pitch`。输出是归一化角，不能直接与原始编码器读数比较。

| 输入 (pitch, roll)，rad | 左脚 (ID 5, ID 6)，rad | 右脚 (ID 5, ID 6)，rad |
|---|---|---|
| (0, 0) | (0, 0) | (0, 0) |
| (+0.1, 0) | (−0.100000, −0.100000) | (+0.100000, +0.100000) |
| (0, +0.1) | (−0.135044, +0.135003) | (+0.135014, −0.135055) |
| (+0.1, +0.1) | (−0.235979, +0.034094) | (+0.235948, −0.034146) |

纯 pitch 时两角相同，单靠这一姿态无法辨别上下电机接反。纯 roll 时两角异号，可用来确认槽位。最后一行用于检查两轴同时转动时的耦合。若上电机在 roll 槽，对调该脚表内两个输出值。

## 3. 核对机构参数

在 YAML 的 `parallel_ankle.left` 和 `parallel_ankle.right` 中分别填写。几何尺寸统一使用毫米，测量基准是旋转轴线和球铰中心。

| 字段 | 模板值 | 实机需要确认的量 |
|---|---:|---|
| `crank_mm` | 32 | 电机轴到曲柄球心的距离 a，模型也用它表示足端球心相对踝中心向后的距离 |
| `half_width_mm` | 43.15 | 单侧球心到纵向中心面的距离，按安装面与接头宽度推算，需重点复测 |
| `upper_height_mm` | 141 | 上电机轴相对踝中心的高度 |
| `lower_height_mm` | 78.5 | 下电机轴相对踝中心的高度 |
| `upper_slot` | `pitch` | 上电机接在哪个槽位，可选 `pitch` 或 `roll` |
| `max_actuator_effort_nm` | `[0, 0]` | 按 pitch 槽、roll 槽顺序填写归一化执行器力矩上限 |

曲柄长度和轴高根据[小腿与足部 STL](../assets/robot/Minione/meshes/) 的孔位估算。模型假定两踝轴相交，零位曲柄水平朝后、连杆竖直，每根杆的球心距等于对应轴高。**若实物杆长与轴高不同、球心前后错位或曲柄存在初始倾角，需要修改几何方程。** 单独调整编码器零偏无法修正这些差异。

关节侧 `max_effort_nm` 限制 PD 输出。执行器侧 `max_actuator_effort_nm` 限制分配后的力矩。若厂家给出的上限与 `raw_torque` 口径一致，乘该槽的 `ratio` 后填写。任一踝关节允许非零输出时，该脚两个执行器上限都必须为正。任一执行器超限会拒绝整组命令。

## 4. 对照源码理解解算

### 位置正逆解

令 `q = (pitch, roll)`，左脚取 `s = −1`，右脚取 `s = +1`。每条支链使用自己的轴高 h 和带符号的横向坐标 b。上杆取 `b = −s × half_width_mm`，下杆符号相反。曲柄球心 B、足端球心 C 和杆长约束为

```text
B(m) = (−a cos m, b, h + a sin m)
C(q) = Ry(s × pitch) Rx(−roll) (−a, b, 0)ᵀ
D    = B − C
D · D = h²
```

- **正解** `forward()` 固定两个电机角，从关节零位开始，用两条杆长约束进行牛顿迭代。最多迭代 16 次，最大角度修正量不超过 1e−11 rad 时检查关节范围、死点和装配分支。逆解回算与输入偏差超过 1e−8 rad 时拒绝该解。
- **逆解** `Link::inverse()` 固定关节角，令 `C = (x, y, z)`，把约束化为 `x cos m + (h − z) sin m = k`，其中 `k = [h² − a² − x² − (b − y)² − (h − z)²] / (2a)`。取与零位连续的解。公开的 `actuator_positions()` 可用于离线比对，当前实机 PD 输出力矩。
- **工作范围** pitch 为 [−0.5236, 0.87266] rad，roll 为 [−0.34907, 0.34907] rad。两轴分别落在 URDF 范围内时，组合姿态仍可能违反杆长约束。

### 速度、加速度与力矩

代码定义 `J = ∂m/∂q`，行对应电机槽，列对应关节。对杆长约束求导，可得每一行 `Jᵢⱼ = (Dᵢ · ∂Cᵢ/∂qⱼ) / (Dᵢ · ∂Bᵢ/∂mᵢ)`。分母接近零表示曲柄接近死点。

| 路径 | 计算关系 |
|---|---|
| 电机速度到关节速度 | 解 `J dq = dm` |
| 电机加速度到关节加速度 | 解 `J ddq = ddm − (dJ/dt) dq`，代码通过杆长约束二次求导计算速度项 |
| 电机反馈力矩到关节力矩 | `τq = Jᵀ τm` |
| 关节命令力矩到执行器力矩 | 解 `Jᵀ τm = τq` |
| 执行器力矩到驱动命令 | `raw_command = direction × τm / ratio` |

调试时可用同一时刻的 `τq · dq ≈ τm · dm` 检查映射方向和比例。只有两台电机的加速度都有效且结果有限时，关节加速度才有效。加速度缺失时仍可使用有效的位置、速度和力矩。

## 5. 只读联调与排查

核对串口映射和配置副本后，可用下面的命令打开硬件反馈。保持力矩上限为零，在已知足姿下比对左右脚。此步骤会访问设备，前面的离线检查不会。

```bash
./run.sh --feedback-only --no-rviz --config "$cfg"
```

在另一个已加载 ROS 2 环境的终端查看 `/minione/motor_states` 的原始电机量和 `/joint_states` 的关节量。按消息里的 `name` 匹配，部分反馈失效时数组下标会变化。

| 现象 | 优先检查 |
|---|---|
| 两台电机都有数据，踝关节缺了一对 | 查看原始故障、方向、零偏、归一化角是否落在 (−π, π)，再检查正解是否越界、接近死点或不收敛 |
| 纯 pitch 正常，roll 方向反了 | 用上表的纯 roll 样例核对 `upper_slot` 和实际 ID |
| 零位吻合，偏离零位后误差增大 | 核对 `ratio`、球心横距、实际杆长和曲柄初始姿态 |
| 反馈有效，力矩命令被拒绝 | 分别检查关节上限、执行器上限和最终协议范围 |
| 单侧一台电机反馈超时 | 该脚两个关节均失效，另一台仍可在原始电机话题中查看。恢复后重新确认反馈有效性 |

定位问题时，先看 [config.cpp](../minione_sdk/src/config.cpp) 的参数读取，再看 [robot.cpp](../minione_sdk/src/robot.cpp) 的 `update_joint_samples()` 和 `motor_torques()`。几何、迭代和雅可比都在 [parallel_ankle.cpp](../minione_sdk/src/parallel_ankle.cpp)。其他机构可通过 [AnkleTransmission](../minione_sdk/include/minione_sdk/ankle_transmission.hpp) 注入自定义左右解算器。Gazebo 和 MuJoCo 直接提供关节量，仿真站立无法验证实机连杆几何。
