# 高擎三套官方部署与 Minione 部署对比分析

2026-12-13 · 面向 Minione 21 轴、Jetson Orin NX、ROS 2 Humble 和现有行走策略

## 先看结论

**建议保留 Minione 当前的 21 轴 ONNX 推理、主机端 PD 和五路 CAN 架构。** 优先借鉴高擎的关节层与电机层分离、部署前参数核对、推理过程记录、分阶段切换和周期统计。现有三个参考项目中，没有一个能直接替代本机的 21 轴部署。

| 实际问题 | 判断 | 对 Minione 的意义 |
| --- | --- | --- |
| 想更快接入另一套策略，借鉴哪个项目？ | 高擎 ROS 2 推理示例把模型、观测和动作处理放在独立节点，原厂主控提供执行接口 | 可以让策略模块只面对标准关节状态和目标，继续由本地 SDK 独占 CAN。现阶段无需额外引入原厂主控 |
| 想知道机器人为什么迈错步，借鉴哪个项目？ | ROS 2 示例能直接发布观测与动作，Mini-Hi 能对照计划、估计和控制命令 | 优先把 Minione 的输入历史、原始输出、目标、实际力矩和反馈时间对齐，方便回放同一帧 |
| 想解决脚踝传动，哪个项目有代码？ | Mini-Hi 的 `BridgeHW` 包含两轴和差变换。两个推理示例没有提供外部主控的踝解算实现 | 可复用分层思路。Minione 的机构参数、方向、传动关系和工作范围仍需独立确认 |
| 原厂 100 Hz 是否优于当前 50 Hz？ | 三处频率分别对应在线优化、特定网络推理和本机步态更新，任务和模型不同 | 先保持现有 20 ms 策略间隔。优先测 500 Hz PD 的反馈年龄、抖动与跨路时差 |
| 现在离上机还差什么？ | 首先是上身 IMU 到基座的转换、踝传动、逐轴标定和输出限制，其次是时序与异常验证 | 21 轴反馈正常、RViz 能显示倾斜、ONNX 能加载，分别验证了不同环节。三者合起来仍不足以确认能带载行走 |

### 审查对象与证据范围

三个参考仓库位于 `/home/zsp/deploy/gaoqing/`，Git 远端均指向 `HighTorque-Robotics`。以下链接按本机相邻目录布局编写。只带走 Minione 仓库时，可按仓库名、提交号和文中路径定位原文件。

| 本文简称 | 本机代码快照 | 项目实际范围 |
| --- | --- | --- |
| Mini-Hi | [Mini-Hi_Dynamic_Control](../../gaoqing/Mini-Hi_Dynamic_Control/README.md) · `f94f23c` | ROS 1、ros_control、OCS2、Pinocchio、状态估计、Gazebo 和硬件桥。真实驱动还依赖外部 SDK |
| 官方 ROS 1 | [sim2real-inference_code](../../gaoqing/sim2real-inference_code/README.md) · `28a46b1` | 针对 Pi Plus 等机型开发者模式的 ROS 1 Noetic 推理示例 |
| 官方 ROS 2 | [sim2real-inference_code_ros2](../../gaoqing/sim2real-inference_code_ros2/README.md) · `0abd719` | ROS 2 Foxy 推理示例，含消息、服务定义和供主控读取的配置 |
| Minione | [本机工作区](../README.md) · Git 基线 `22e94fa` | 包含未提交的部署文件，按本次实际文件审查。只看 Git 基线无法重现当前工程 |

本次以本地 launch、C++ 调用路径、YAML、URDF 及模型文件为依据，未构建或运行参考工程，未连接 Orin、CAN、IMU，也未改动程序。文中频率默认指配置值或由代码计算的目标值。引用的本机历史测试另行标注。外部主控固件、训练脚本和机械标定资料缺失时，不推断其行为。

## 1. 四条部署链路的控制分工

| 对比项 | Mini-Hi | 官方 ROS 1 | 官方 ROS 2 | Minione |
| --- | --- | --- | --- | --- |
| 主要算法 | 在线非线性模型预测控制（MPC）和加权全身控制（WBC） | RKNN 强化学习推理 | RKNN 强化学习推理 | ONNX Runtime 行走策略和 C++ PD |
| 控制范围 | 规划双腿 12 轴，硬件桥写 23 个槽位 | 12 个动作，发 22 个位置 | 12 个动作，发 22 个位置 | 21 个动作，对应腰、双腿和双臂共 21 轴 |
| 状态来源 | 仿真或硬件混合关节接口、IMU、接触计划和估计器 | 外部主控的关节及电机状态、外部 IMU | 同左，另有配置服务 | 本地 SDK 采集五路 CAN，IMU 可用内置串口节点或外部 ROS 2 话题 |
| 最后可见的指令 | 目标位置、速度、前馈、Kp、Kd 送给外部电机 SDK | 发布位置数组给主控 | 发布位置数组给主控，另传控制配置路径 | 主机按最新反馈重算力矩，按物理通道发送 |
| 仿真 | Gazebo Classic，共用控制器插件 | 所查仓库未提供完整物理仿真 | 所查仓库未提供完整物理仿真 | Gazebo Harmonic 和独立 MuJoCo，共用步态与力矩计算 |
| 可视化 | 仿真、真机默认 RViz，支持 rqt 调参 | 默认 launch 只启动推理节点 | 默认 launch 启动推理节点，提供观测和动作话题 | Gazebo 与实机在图形环境共用 RViz 2，MuJoCo 使用自己的窗口 |
| 主要依赖 | 机器人动力学、求解器、硬件 SDK 和模型参数 | RKNN 运行库、原厂主控及开发者模式 | 同左，另需匹配服务类型、路径和 QoS | ONNX Runtime、USB 通信板、关节配置、基座 IMU 和实际传动模型 |

从实际部署流程看，四套工程的启动前提和“启动成功”的判据也不同。

| 工程 | 构建和入口 | 启动后要确认的结果 |
| --- | --- | --- |
| Mini-Hi | catkin 分别构建仿真或硬件包。入口为 `one_start_gazebo.launch` 和 `one_start_real.launch` | 默认延时 2 秒装载控制器。要确认硬件接口、估计器、控制器和 MPC 计划分别就绪。真机 launch 还引用 `/home/pi/biped_ws/…` 下的 23 轴参数绝对路径 |
| 官方 ROS 1 | catkin 构建 `src/hightorque_rl_inference`，由 `hightorque_rl_inference.launch` 启动 | 先有原厂开发者模式提供的话题，再检查实际进入观测的关节及 IMU 数据 |
| 官方 ROS 2 | colcon 构建消息包和推理包，由 `hightorque_rl_inference.launch.py` 启动 | 确认主控服务已接受对应配置、控制定时器已创建，再对照观测、动作和位置指令 |
| Minione | [build.sh](../build.sh) 可分开构建 `sim` 和 `real`，由 [simulation.sh](../simulation.sh) 或 [run.sh](../run.sh) 进入 | `--check` 检查配置及模型，`--feedback-only` 检查真实状态，正常部署启动后等待显式使能。三种结果应分别记录 |

### 1.1 Mini-Hi 从运动目标在线计算关节命令

`手柄或速度指令 → 参考轨迹与步态计划 → MPC 求解 → 控制器读取当前计划 → 混合关节命令 → 仿真或硬件桥`

反馈侧由关节状态、IMU 和计划接触信息更新状态估计。MPC 在单独线程运行，控制器周期内读取最近求解结果，并调用 WBC。两套 launch 都装载 `controllers/hi_controller`，真实和仿真分别使用 `task.info / reference.info`、`task_sim.info / reference_sim.info`。这让两侧可以分别标定，同时也产生了参数漂移的可能。

**优势**是能逐层查看计划落脚、接触力、机身估计和关节目标。模型、摩擦系数、质量分布或接触时序不准确时，求解结果也会受到影响。若把它迁移到 Minione，需重新建立动力学和接触模型，并重新验证 21 轴控制分配与实时预算。

依据见 [仿真控制器入口](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/launch/load_controller_sim.launch)、[真机控制器入口](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/launch/load_controller_real.launch) 和 [hiController.cpp](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/src/hiController.cpp#L499)。

### 1.2 两套官方 RL 示例把执行交给机器人已有主控

`外部主控的关节状态 + IMU + 速度 → 观测拼接 → RKNN → 逐轴裁剪 → 位置消息 → 外部主控 → 电机`

示例读取 `/sim2real_master_node/rbt_state` 和 `/sim2real_master_node/mtr_state`。两套默认机型都是 `pi_plus`，输出到 `/pi_plus_all`，预设动作发往 `/pi_plus_preset`。ROS 2 包还提供 [Common.srv](../../gaoqing/sim2real-inference_code_ros2/src/sim2real_msg_ros2/srv/Common.srv)。在这两个仓库里，未找到接收这些命令并完成硬件闭环的 `sim2real_master_node` 服务端实现。

**优势**是厂商已经为目标机型提供底层控制时，算法开发者可以替换网络、调观测和读取状态，不必每次重写电机通讯。代价是对外部主控的机型、数组顺序、PD 语义、超时行为、消息协议和部署路径形成依赖。仅复制推理包无法获得这些能力。

依据见 [ROS 1 推理入口](../../gaoqing/sim2real-inference_code/src/hightorque_rl_inference/launch/hightorque_rl_inference.launch)、[ROS 2 推理入口](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/launch/hightorque_rl_inference.launch.py) 和 [ROS 2 订阅与发布](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L254)。

### 1.3 Minione 在工程内同时掌握关节状态和输出力矩

`五路 CAN → 方向、零偏、传动比与踝转换 → 关节状态 → 观测历史 → ONNX → 关节目标 → PD 与前馈 → 踝及电机力矩映射 → 五路 CAN`

`RosPolicy` 负责使能、传感器检查、站姿过渡和步态更新。`Robot` 的独立工作线程持有最新命令，按活动状态切换反馈查询和力矩下发周期。ROS 的 `/joint_states` 用于对外发布，策略直接读 SDK 状态。RViz 退出不承担真机策略停机职责。

**优势**是每级输入输出可追踪，可直接检查五路 CAN 故障、力矩限制和 21 轴模型顺序。代价是主机调度、反馈对时、通信拥塞、运动学标定以及故障后如何退出都由本工程承担。

依据见 [实机入口](../run.sh)、[ROS 2 节点](../minione_sdk/src/ros_node.cpp#L24)、[策略适配](../minione_sdk/deploy/ros_policy.cpp) 和 [实机工作线程](../minione_sdk/src/robot.cpp#L409)。

## 2. 官方两个推理版本如何选择

| 项目 | ROS 1 版 | ROS 2 版 | 值得借鉴和注意的点 |
| --- | --- | --- | --- |
| 启动条件 | `init()` 以 100 Hz 最多等待 50 轮，要求状态与 IMU 标志已置位 | 先加载模型，等待 `/develop/rl_path` 服务，成功后创建控制定时器 | 首帧确认和主控配置确认都值得保留，建议再检查数据时间与实际关节集合 |
| 调度 | `ros::Rate` 和 `spinOnce()` 在同一循环处理回调及推理 | 3 线程执行器，传感器、控制、命令三个互斥回调组 | ROS 1 便于追踪顺序。ROS 2 可减少推理对采集的阻塞，三个回调组没有固定绑到三颗核 |
| 原厂参数 | 示例读取模型配置，执行端另行准备 | 装载 `config_example.yaml`，另将 `devel_control.yaml` 路径交给主控 | 分开管理推理参数和执行参数有利于排错。路径指向发起方包目录，跨主机或隔离根目录时需确认服务端可见 |
| IMU | `/imu/data` | `/yesense_imu/imu` | 迁移需要核对单位、坐标系、采样时间与发布 QoS |
| 速度 | `/cmd_vel`，回调调用 `std::clamp` 后没有接收返回值 | 从 YAML 读速度范围，回调和观测阶段均实际裁剪 | ROS 2 的处理更明确。两版对后退指令还有额外 0.5 倍系数 |
| 预设动作 | 用 `JointState.header.frame_id` 表示 `zero`，时间字段携带时长 | 用字符串 `zero:时长` | 协议不兼容。源码仅发预设请求，无法据此判断驱动器是否改写永久零位 |
| 控制状态 | `NOT_READY → STANDBY ↔ RUNNING` | 同样三态，切换使用手柄组合键 | 待机仍推理并用 0.05 的比例发位置。停用输出、保持站姿和运行应分开定义 |
| 观测诊断 | 未见等价的专门观测与动作发布 | `/rl_observation`、`/rl_action` | 最适合先移植。两者为数组，缺少同帧编号和采样时间，建议补齐 |
| 下发消息 | `JointState.position` 长 22，时间为零 | 22 个 `test1…test22` 占位名称，速度及力矩均填零，命令 QoS 为 best effort | 两版只让前 12 个槽位承载策略结果，后 10 个填零。接收端如何解释零值需单独核验 |

**容易误判的两处启动状态**

- ROS 1 的 `rbt_state` 和 `mtr_state` 任一回调都能设置 `stateReceived_`，但观测实际取 `robotJointPositions_` 和 `robotJointVelocities_`。仅收到电机状态时，不能据此证明用于策略的关节状态已就绪。两版都按数组索引读取 `rbt_state`，未按 `name` 逐项匹配。
- ROS 2 的 `run()` 最多等待服务出现 10 秒，发出请求后用 `spin_until_future_complete` 等待响应。失败分支可能在创建定时器前返回，随后 `main()` 仍进入执行器。进程存在不能证明推理正在运行。控制回调检查 `NOT_READY`，未看到以关节及 IMU 的持续新鲜度作为每轮必经条件。

另一个并发细节是 ROS 2 的 `currentState_` 在头文件中为普通枚举，手柄回调写入，控制回调读取，分属不同回调组。未见覆盖两端的统一同步，存在数据竞争风险。传感器分别上锁也不能保证关节和 IMU 属于同一采样时刻。建议学习回调分工，配合单一状态写入者和带时间戳的快照。

源码定位见 [ROS 1 初始化](../../gaoqing/sim2real-inference_code/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L291)、[ROS 1 速度和主循环](../../gaoqing/sim2real-inference_code/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L554)、[ROS 2 执行器](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/src/main.cpp#L72)、[ROS 2 成员定义](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/include/hightorque_rl_inference/hightorque_rl_inference.h#L134) 和 [ROS 2 控制及配置服务](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L692)。

## 3. 模型与观测逐项核对

### 3.1 官方默认配置与随包模型有一维差异

两套推理示例的 [ROS 1 配置](../../gaoqing/sim2real-inference_code/src/hightorque_rl_inference/config_example.yaml) 和 [ROS 2 配置](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/config_example.yaml) 均选择 `policy_0322_12dof_4000.rknn`，配置为 12 动作、36 维单帧、1 帧历史。对两个 `policy/` 目录逐文件比较，三对同名模型的二进制内容完全一致。

| 随包文件 | 二进制中 `attrs` 可读输入形状 | 输出形状 | SHA-256 前 16 位 |
| --- | --- | --- | --- |
| `policy_0322_12dof_4000.rknn`（默认） | `obs_history [1, 35]` | `[1, 12]` | `10f4841b2682a509` |
| `policy0905_torknn.rknn` | `obs [36]` | `[12]` | `58876c45a0447f8f` |
| `combined_model_dwaq_v1226.rknn` | `input [1, 288]` | `[1, 12]` | `c8fbceee213fcf39` |

两份 C++ 都将观测初始化为零，只填写索引 0～34。以默认配置计算，索引 35 保持零，向 RKNN 声明的输入缓冲区是 36 个 float，共 144 字节。默认文件的可读属性对应 35 个 float，共 140 字节。源码查询了输入、输出数量，未见逐张量核对形状，推理阶段也未逐步检查 `rknn_inputs_set / rknn_run / rknn_outputs_get` 的返回值。

**结论限于静态证据。** 这是配置、代码和模型之间需要复核的差异。未在 RK3588 上使用目标运行库查询张量属性，无法判断运行时是否接受额外数据。也不能因为另一份模型写着 36 维就直接替换，仍要核对训练时每一维的定义。

依据见 [ROS 1 拼接和推理](../../gaoqing/sim2real-inference_code/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L384)、[ROS 2 模型加载](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L328) 和 [ROS 2 拼接和推理](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L381)。

### 3.2 两类策略实际看到了什么

下表索引从 0 开始。Minione 的索引对应历史中的一帧。

| 内容 | 高擎两套 RL 示例 | Minione |
| --- | --- | --- |
| 步态相位 | 0～1，正弦和余弦。待机时固定为 `1, -1` | 无显式相位字段 |
| 指令速度 | 2～4，前后、横移、偏航 | 0～2，同三类输入，缩放、死区和限幅规则不同 |
| 角速度 | 29～31 | 3～5 |
| 姿态 | 32～34，roll、pitch、yaw | 6～7，roll、pitch |
| 关节位置 | 5～16，直接取 `rbt_state.position` 前 12 项 | 8～28，21 轴按模型关节名重排，减去名义站姿 |
| 关节速度 | 17～28，12 项 | 29～49，21 项 |
| 上次动作 | 拼接中未见这一项 | 50～70，上轮裁剪后的 21 个动作 |
| 历史 | 默认单帧，按默认 YAML 还有 1 个未赋值的槽位 | 71 × 5 = 355，首次将当前帧复制五次，后续按从旧到新滚动 |

高擎默认 `steps_period=60`，每次更新相位加 `1/60`。按目标 100 Hz 计算，一轮约 0.6 秒。Minione 在 50 Hz 下五帧首尾相隔四个间隔，即 80 ms。若直接改成 100 Hz，跨度缩短到 40 ms，速度指令保持时间、动作历史和网络看到的运动节奏都会改变。调快控制循环和修改策略采样周期需要分别验证。

官方示例虽然读取 `map_index`、`motor_direction` 等配置，电机数组映射后的结果存入 `motorJointPositions_` 等变量。默认观测使用的是另一组 `robotJointPositions_`。因此必须确认原厂主控发来的关节坐标定义，不能把两类消息互换。ROS 1 版还会在读取 YAML 后再次从参数服务器读取方向、零偏和映射，参数缺省时可能覆盖前面的设置。

依据见 [ROS 1 参数二次读取](../../gaoqing/sim2real-inference_code/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L260)、[ROS 2 两类状态回调](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/src/hightorque_rl_inference.cpp#L524)、[Minione 观测定义](../minione_sdk/include/minione_sdk/policy.hpp#L41) 和 [实际拼接次序](../minione_sdk/src/policy.cpp#L119)。

### 3.3 Minione 的模型、顺序和参数

本次静态读取 [policy.onnx](../minione_sdk/policy/policy.onnx) 的输入、输出及自定义元数据。输入 `obs` 为 float32 `[1,355]`，输出 `actions` 为 float32 `[1,21]`。`joint_names`、`default_joint_pos`、`action_scale`、`joint_stiffness`、`joint_damping` 五组各 21 项，与 [locomotion.yaml](../minione_sdk/policy/locomotion.yaml) 逐项一致。

[ONNX 加载器](../minione_sdk/src/onnx_policy.cpp#L50) 在运行时检查输入输出数量、类型、形状和可用的关节名元数据。其余四组数值的一致性是本次额外比对结果，换模型后仍需复核。当前 ONNX 的 SHA-256 为 `70880ed47a8cf05dd86daa0da4b739d25a8019ae6e10f1fa705ae622d6f9dbf8`。

| CAN | 机构 | 电机 ID 顺序 | 对应模型动作索引 |
| --- | --- | --- | --- |
| 1 | 腰 | 1 | 2 |
| 2 | 右腿 | 1～6 | 1、4、8、12、16、20 |
| 7 | 左腿 | 1～6 | 0、3、7、11、15、19 |
| 4 | 左臂 | 1～4 | 5、9、13、17 |
| 5 | 右臂 | 1～4 | 6、10、14、18 |

表格按 [Minione 硬件配置](../minione_sdk/config/minione.yaml) 与策略关节名连接得出，描述软件配置。举例来说，模型第 0 项对应左腿 CAN 7 ID 1，第 2 项才是腰。若按总线号或数组下标直接发动作，会错配肢体。官方 22 槽示例即使删掉一项，仍与这套 21 轴定义不兼容。

## 4. 指令执行、PD 和关节限制

### 4.1 三种执行方式

**Mini-Hi 的混合指令。** 控制器读取 MPC 的关节位置、速度和接触力计划，调用 `WeightedWbc::update()`。WBC 使用 qpOASES，约束中包含浮动基动力学、力矩和摩擦锥。它还提供求解失败时沿用已有解的逻辑。实际从输出反查，有三处细节容易遗漏。

1. `hiController.cpp` 取出了 `wbc_planned_torque`，但已加载控制器时，传给 `setCommand()` 的前馈变量是 `mpc_planned_joint_tau`，由两腿接触力经 `−JᵀF` 算出。位置和速度也来自 MPC 计划。不能把 WBC 的力矩约束直接视为最终电机限幅。
2. 初始化执行 `setStanceMode(true)`，该文件中切到 `false` 的调用已注释。加权任务存在摆腿分支，不足以证明所查默认路径已经启用了该分支。
3. 真机桥对腿部前馈另乘 `0.4`，腰和上肢槽位写固定目标。Gazebo 的 `writeSim()` 直接计算混合 PD 加前馈。两端共用控制器，执行细节仍有差别。

**官方 RL 的位置消息。** 两套节点均裁剪网络动作后乘比例，写入前 12 个位置。ROS 2 的 [devel_control.yaml](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/devel_control.yaml) 还列出 `lowerBody`、12 轴、`pd_ctrl_f=1000`、每轴 Kp/Kd、偏置及两层限幅。推理节点发送配置文件路径，未在本节点按这些参数进行电机 PD。推理 YAML 的前进/横移限幅是 ±0.60/±0.20，主控配置写的是 ±0.55/±0.30。两组参数的最终生效顺序需要主控证据。

**Minione 的主机端力矩。** [策略映射](../minione_sdk/src/policy.cpp#L83) 生成目标位置和每轴 Kp、Kd，步态默认目标速度与前馈为零。[共用控制函数](../minione_sdk/src/control.cpp#L9) 计算下式。

`q_des = q_default + action_scale × clip(action, −18, 18)`

`τ_joint = clip(τ_ff + Kp × (q_des − q) + Kd × (dq_des − dq), −τ_max, τ_max)`

随后 [Robot::motor_torques](../minione_sdk/src/robot.cpp#L316) 处理踝部转换、方向、传动比和协议范围，底层 [CanPort::torque](../src/canport.cpp#L443) 使用力矩模式。这样能直接记录每个环节的计算结果，也意味着主机等待反馈或发送阻塞会直接影响闭环。

Mini-Hi 代码依据见 [控制器输出分支](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/src/hiController.cpp#L198)、[WBC 约束与任务](../../gaoqing/Mini-Hi_Dynamic_Control/hi_wbc/src/WeightedWbc.cpp#L68)、[真实硬件写入](../../gaoqing/Mini-Hi_Dynamic_Control/hi_examples/hi_bridge/hi_bridge_hw/src/BridgeHW.cpp#L142) 和 [Gazebo 写入](../../gaoqing/Mini-Hi_Dynamic_Control/hi_gazebo/src/hiHWSim.cpp#L166)。

### 4.2 对当前 21 轴做一次目标范围核算

官方 RL 使用逐轴动作上下界。Minione 对动作统一裁剪到 ±18，再按每轴比例换成位置。仿真引擎有物理关节限制，实机 PD 也有限力矩，但这两种限制都无法单独保证位置目标始终位于 URDF 内。

用 `q_default ± 18 × action_scale` 对照 [21 轴 URDF](../assets/robot/Minione/urdf/Minione_21dof.urdf)，得到以下 8 个理论区间超过 URDF 的关节。单位均为 rad。

| 关节 | 理论位置目标范围 | URDF 范围 | 可能超出方向 |
| --- | --- | --- | --- |
| `l_leg_roll_joint` | [−1.026, 1.026] | [−1.5708, 0.7854] | 上限 |
| `r_leg_roll_joint` | [−1.026, 1.026] | [−0.7854, 1.5708] | 下限 |
| `l_arm_roll_joint` | [−0.790, 0.290] | [−3.1416, 0] | 上限 |
| `r_arm_roll_joint` | [−0.290, 0.790] | [0, 3.1416] | 下限 |
| `l_ankle_pitch_joint` | [−0.818, 1.018] | [−0.5236, 0.87266] | 两侧 |
| `r_ankle_pitch_joint` | [−1.018, 0.818] | [−0.5236, 0.87266] | 下限 |
| `l_ankle_roll_joint` | [−0.918, 0.918] | [−0.34907, 0.34907] | 两侧 |
| `r_ankle_roll_joint` | [−0.918, 0.918] | [−0.34907, 0.34907] | 两侧 |

**这是允许输入范围的静态推算，未观察到实际越界事件。** 网络本身可能只输出其中一部分。建议先统计正常站立、前进、转向和复位轨迹中每轴目标分布与饱和比例，再与训练时的处理方式核对。耦合踝还要验证二维可达范围。单轴 URDF 极值不能证明两个踝角的任意组合都可达到。

### 4.3 真机限制和权限还需一致化

当前 [minione.yaml](../minione_sdk/config/minione.yaml#L6) 的 21 个 `max_effort_nm` 均为 0，`ankle_mode` 为 `unconfigured`。按 [策略使能路径](../minione_sdk/deploy/ros_policy.cpp#L104)，这些默认值会阻止行走使能。`--check` 主要验证配置与模型，返回时尚未构造硬件对象。

[外部力矩模式](../minione_sdk/src/ros_node.cpp#L139) 与步态策略互斥，要求完整关节名和力矩数组，检查反馈、总线状态及是否至少有一个正力矩上限。它与行走策略的全轴上限、踝配置和 IMU 准入条件有差异。应单独定义台架调试和整机部署的许可范围，不能用其中一个入口的验证结果代替另一个。

## 5. IMU、状态估计与双踝

### 5.1 官方状态估计的实际优势

Mini-Hi 的 [线性卡尔曼滤波器](../../gaoqing/Mini-Hi_Dynamic_Control/hi_estimation/src/LinearKalmanFilter.cpp#L72) 使用关节运动学、IMU 姿态与加速度、足端信息和接触假设估计基座位置与速度。控制器还更新接触力估计。这样可以对照“计划支撑哪只脚、机身实际朝哪里运动、足端是否符合预期”，便于解释失稳和落脚异常。

这里要区分计划与测量。检查 [状态更新代码](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/src/hiController.cpp#L390) 可见，`cmdContactFlag` 来自步态调度，MPC 首次运行前按全部接触处理。即使 Gazebo 插件读取碰撞接触，也不能把估计器用到的每个接触标志都解释为真实足底传感器读数。

两套 RKNN 示例直接把 IMU 四元数转换成欧拉角，配合角速度参与推理。未见与 Mini-Hi 相同的独立基座里程计。Minione 当前策略输入只要求基座角速度、roll 和 pitch。增加估计器可以先服务于诊断、里程计和仿真对照，不宜直接向已训练的 355 维输入追加字段。

### 5.2 Minione 的 IMU 装在会随腰转动的上身

本机已知 IMU 固定在 `waist_yaw_link`。传感器相对上身的固定安装偏角、上身相对基座的动态腰角是两个不同量。

| 环节 | 已具备 | 仍需验证 |
| --- | --- | --- |
| 串口驱动 | [Yesense 节点](../minione_sdk/deploy/imu/yesense_imu_node.cpp#L31) 支持安装旋转，发布姿态、角速度和加速度 | 实物安装角、轴向和采样时刻。主机接收时间与传感器采样时间可能不同 |
| RViz | [姿态节点](../minione_sdk/deploy/imu/imu_orientation_tf.cpp#L59) 在上身模式用腰角消除重复旋转，发布 `world → base_link` | 只提供朝向，未估计机身平移。腰部与 IMU 时间戳最大差值为 150 ms，不能当作严格同步 |
| 步态 | [RosPolicy](../minione_sdk/deploy/ros_policy.cpp#L77) 校验 IMU 帧名、数据有效性及新鲜度，要求基座对齐 | 未将上身角速度扣除腰关节相对角速度后转换到基座。`run.sh` 对显式上身帧配合策略的用法做了拦截 |
| Gazebo | [仿真反馈](../minione_sdk/sim/gazebo_system.cpp) 默认直接读取 `base_link` 的世界姿态及机体系角速度 | 该路径没有自动重现上身安装、腰部转动、串口延迟和时钟误差 |

一个可区分两者的测试是固定仿真基座，仅让腰关节往复转动。上身陀螺仪应该能看到腰部转动，换算后的基座角速度应接近零。再让腰与基座同时旋转，比较还原结果和 Gazebo 真值。只改 `frame_id` 不会改变测量向量。对于当前模型，即便不输入 yaw 角，偏航角速度仍然进入观测。

### 5.3 官方脚踝代码可以借鉴到哪一步

Mini-Hi 的 README 将对象描述为串联踝机型。实际 [BridgeHW::read/write](../../gaoqing/Mini-Hi_Dynamic_Control/hi_examples/hi_bridge/hi_bridge_hw/src/BridgeHW.cpp#L49) 对腿部索引 4、5 和 10、11 做固定和差变换。仅从机型文字或代码中的两个轴，无法确定 Minione 实际机构满足同一传动关系。

以其中一对完成方向校正的电机角 `m₁、m₂` 为例，原代码的理想线性关系如下。

| 方向 | Mini-Hi 中可见的换算 |
| --- | --- |
| 电机反馈 → 关节角 | `q₁ = (m₁ + m₂)/2`，`q₂ = (m₁ − m₂)/2`，速度同理 |
| 关节目标 → 电机位置 | `m₁* = q₁* + q₂*`，`m₂* = q₁* − q₂*`，速度同理 |
| 关节前馈 → 电机前馈 | `τm₁ = (τq₁ + τq₂)/2`，`τm₂ = (τq₁ − τq₂)/2`。硬件桥后续还有方向和前馈比例处理 |

**值得借鉴的是双向接口和校验方法。** 对于一般机构，如果 `dq = J(m) dm`，理想无损条件下力矩反向映射应满足 `τm = J(m)ᵀ τq`。可以用同一时刻的 `τm·dm ≈ τq·dq` 核对符号和比例。若连杆几何使雅可比随姿态变化，常数和差矩阵就无法覆盖全行程。

**发现一处具体疑点。** [BridgeHW.cpp 第 79～94 行](../../gaoqing/Mini-Hi_Dynamic_Control/hi_examples/hi_bridge/hi_bridge_hw/src/BridgeHW.cpp#L79) 读出了 `t10、t11`，但赋给 `jointData_[10/11].tau_` 的表达式是 `q10 ± q11`。另一侧使用 `t4 ± t5`。右侧存在角度与力矩量纲混用的迹象，不应照搬。该发现只针对所查提交。

Minione 已定义 [AnkleTransmission](../minione_sdk/include/minione_sdk/ankle_transmission.hpp) 的 `joint_state()` 和 `actuator_efforts()`。前者把两轴电机反馈换成关节状态，后者把两轴关节力矩换回执行器。选择 `parallel` 时需要左右求解器，当前 [实机节点](../minione_sdk/src/ros_node.cpp#L65) 构造 `Robot` 时未注入它们。对现有策略而言，脚踝几何可放在硬件适配层，前提是提供给策略的角度、速度、力矩和训练关节定义一致。

## 6. 频率、延迟与仿真可信度

| 层级 | Mini-Hi | 官方 ROS 1 / ROS 2 推理 | Minione |
| --- | --- | --- | --- |
| 高层更新 | MPC 目标 100 Hz，预测时域 1.2 s | `1/(0.001 × 10) = 100 Hz` | 20 ms，目标 50 Hz |
| 真机执行 | 硬件循环 500 Hz，读状态、更新控制器、写命令 | ROS 1 示例未提供主控闭环证据。ROS 2 主控 YAML 写 1000 Hz，未见服务端执行代码 | 有效命令期间主机按 2 ms 重算 PD，目标 500 Hz |
| 状态采集与对外显示 | 控制器通过硬件接口读状态。单独的关节状态控制器配置不可代替实际启动检查 | 传感器更新由外部发布者决定，订阅队列长度不等于采样率 | 空闲查询和 ROS 状态发布默认 20 ms。输出阶段读最近缓存，反馈未必每 2 ms 更新一次 |
| Gazebo | 默认世界步长 1 ms，物理目标 1000 Hz，命令延迟配置 9 ms | 仓库未提供同等入口 | 步长 0.5 ms，2000 Hz 物理与逐步 PD，策略 50 Hz，目标默认延迟 9 ms |
| MuJoCo | 所查仓库未见 | 所查仓库未见 | MJCF 步长 1 ms，1000 Hz 物理与逐步 PD。默认策略周期 20 ms，未见同样的 9 ms 队列 |

来源见 [Mini-Hi 求解参数](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/config/hi/task.info#L145)、[硬件频率](../../gaoqing/Mini-Hi_Dynamic_Control/hi_examples/hi_bridge/hi_bridge_hw/config/hi.yaml)、[仿真世界](../../gaoqing/Mini-Hi_Dynamic_Control/hi_gazebo/worlds/empty_world.world#L9)、[仿真延迟](../../gaoqing/Mini-Hi_Dynamic_Control/hi_gazebo/config/default.yaml)、[Minione Gazebo](../minione_sdk/sim/minione_world.sdf#L5)、[MuJoCo 模型](../assets/robot/Minione/mujoco/Minione.xml#L24) 和 [MuJoCo 步进](../minione_sdk/mujoco/simulation.cpp#L216)。

### 6.1 官方调度方式的优势和代价

- Mini-Hi 的 [硬件循环](../../gaoqing/Mini-Hi_Dynamic_Control/hi_hw/src/hiHWLoop.cpp#L17) 尝试使用 `SCHED_FIFO`，配置优先级 95。硬件循环与 ROS 回调、MPC 求解分开，控制器还统计 MPC 和 WBC 的平均与最大耗时。优点是能定位慢环节。调度申请失败只发警告，周期超差分支为空。`task.info` 中另有标注为 `Useless` 的 `mrtDesiredFrequency=1000`，不能据此宣称真机已达到 1 kHz。
- 官方 ROS 2 将接收传感器、接收命令和推理分组，有机会减少互相等待。传感器队列深度 100、关节命令深度 1000，也要关注积压后取到旧数据的可能。需要测采样到执行的总延迟，不能用线程数判断实时性。
- Minione 的 [实机节点](../minione_sdk/src/ros_node.cpp#L223) 使用 `rclcpp::spin`。IMU 订阅、速度、使能服务、状态发布和推理可能互相等待，独立 PD 线程仍会用最近有效目标。工作线程跳过已错过的时间槽，防止积压后补发多份旧命令。各 CAN 口按顺序调用 `send()`，同一组目标无法保证五路在同一瞬间生效。

### 6.2 当前最值得复现的差异

按 20 ms 策略周期计算，Gazebo 约重算 40 次 PD，MuJoCo 约 20 次，真机目标约 10 次。复用同一段算法仍会因离散周期、目标延迟、通信抖动和反馈年龄产生不同的实际力矩。两套 Gazebo 的 9 ms 也只有参数相似，Mini-Hi 取缓冲区内较早的命令，Minione 按到期时间释放目标，启动初期和离散边界的行为存在差别。

建议保留 Gazebo 的细物理步长，另设对照实验，让模拟执行器只按实机 PD 周期更新，并在两次更新间保持上一力矩。用相同策略输入、姿态和地形，对照扭矩峰值、足端触地时间、基座倾角、跟踪误差和饱和持续时间。再分别加入实测反馈延迟与跨总线偏斜，才能判断差异来自哪里。

[已有本机复测](Minione部署检查报告.md#L5) 记录了修正调度后约 50 Hz 的推理和约 500 Hz 的虚拟腰轴发送。某轮发送间隔中位数 2.000 ms、P99 为 2.114 ms、最长 25.98 ms。此前约 32 Hz 属于旧调度测试。这些结果使用伪终端，不能代替 Orin 上真实 21 轴的带载统计。

## 7. 操作流程、诊断与平台适配

### 7.1 仿真与真机入口

| 场景 | 官方实现 | 对 Minione 的判断 |
| --- | --- | --- |
| 启动与退出 | Mini-Hi 的 [Gazebo launch](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/launch/one_start_gazebo.launch) 把 RViz 设为 required，[真机 launch](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/launch/one_start_real.launch) 设为非必需。两侧都启动 rqt | 当前 [Gazebo](../minione_sdk/sim/run_gazebo.py) 和 [真机](../run.sh) 已共用 [RViz 启动文件](../minione_sdk/launch/view_minione.launch.py)。仿真 ROS 域默认 107。单独关闭可视化不应被操作者理解为真机控制停止 |
| 手柄和状态 | Mini-Hi 用 [joy.yaml](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/config/joy.yaml) 映射速度、重置估计、加载控制器和停止请求。两套 RL 示例由 `/joy` 切状态，速度主要来自 `/cmd_vel` | Minione 的 [joydev](../minione_sdk/deploy/joystick.cpp) 在两端复用前进与偏航输入，手柄横移为零。仿真用提起、站立、行走流程，实机以服务显式使能、回中并经过默认 2 秒站姿过渡。手柄断开或 Home 会禁用策略 |
| 故障与过期 | Mini-Hi 在关节越过模型界限的保护分支设置停止标志，并改发阻尼命令。两套 RL 示例的外部失联处置需查主控 | Minione 默认关节与 IMU 超时均为 150 ms，控制命令超时 200 ms。过期速度置零与停止所有力矩含义不同。CAN 故障标志参与判断，收发错误计数单独保存，未见按计数增量单独判停 |
| 调试记录 | Mini-Hi 发布关节反馈、目标、IMU 和机身姿态。其两个入口引用 `record_data.launch`，该目录实际只有 [rosbag_topic.launch](../../gaoqing/Mini-Hi_Dynamic_Control/hi_controllers/launch/rosbag_topic.launch) 等文件，录包选项需复核 | Minione 已有 `/joint_states`、`/dynamic_joint_states` 及仿真 CSV，缺少与实际发包统一编号的策略输入、输出和命令记录 |

官方 ROS 2 的 `/rl_observation` 发布当前单帧，`/rl_action` 发布已裁剪、尚未乘运行状态比例的动作。Minione 若复用这两个话题，需同时标出观测的历史顺序、模型版本、轴顺序和动作处理阶段。否则看见同一数值，很难判断它代表原始网络输出、弧度目标还是电机力矩。

### 7.2 为什么不直接把官方推理包复制到 Orin

1. **推理后端不同。** 三份 RKNN 文件都含 `rk3588` 标识，两套 CMake 都链接 `rknnrt`。在所查三仓库未找到 `librknnrt.so` 文件，目标系统可能另行提供。ARM64 架构相同不足以证明具备相同推理加速器和运行库。当前 Orin 已使用 ARM64 ONNX Runtime CPU 版，未验证 TensorRT 或其他加速路径。
2. **外部接口不同。** 当前 Orin 已隔离原厂 ROS 1 环境，关闭原厂桌面自启。外部 `sim2real_master_node` 的接口和 `/develop/rl_path` 服务在本机方案中没有被当作前提条件。不能假设恢复旧自启就一定提供两个推理示例需要的匹配版本。
3. **传感器协议需要对齐。** Minione 的内置 IMU 用 `SensorDataQoS` 发布，官方 ROS 2 示例使用深度 100 的默认订阅配置。若发布端为 best effort、订阅端要求 reliable，仅改话题名仍可能收不到。应把消息类型、帧名、QoS 和时间源一起验收。
4. **资源所有权需要明确。** 原厂主控和当前 SDK 若同时读写同一通信板，反馈与命令将难以归属。迁移调试接口时，保持唯一的硬件控制进程，其他节点仅消费其状态或通过受控接口提交目标。

依据见 [ROS 1 构建依赖](../../gaoqing/sim2real-inference_code/src/hightorque_rl_inference/CMakeLists.txt#L81)、[ROS 2 构建依赖](../../gaoqing/sim2real-inference_code_ros2/src/hightorque_rl_inference/CMakeLists.txt#L42)、[Orin 实际配置](Jetson-Orin操作记录.md) 和 [本机 IMU 发布端](../minione_sdk/deploy/imu/yesense_imu_node.cpp#L90)。

## 8. 建议实施顺序与验收依据

以下均为后续建议，本次没有实施。先解决决定反馈与执行坐标是否正确的问题，再评估调度或算法替换。

| 优先级 | 建议 | 参考来源 | 如何判断已完成 |
| --- | --- | --- | --- |
| P0 | 核对 21 轴身份、方向、零偏、传动比及双踝机构，保留原始电机和换算后关节两套只读状态 | Mini-Hi 硬件桥、官方 `mtr_state / rbt_state` | 每个模型索引可追溯到 CAN 与 ID。双踝在实际可达范围内通过位置往返、速度差分和功率一致性检查，异常反馈会使成对结果失效 |
| P0 | 统一基座 IMU 输入定义并补齐上身到基座的动态转换 | Mini-Hi 估计接口、本机可视化补偿 | 用腰单动、基座单动、两者同时运动和时间错位四组回放，与仿真真值对照姿态及三轴角速度。缺失或过期样本被拒绝 |
| P0 | 核对模型、标定、每轴目标范围及实际力矩权限 | 官方逐轴裁剪、Minione 模型校验 | 输出每轴模型索引、目标上下界、URDF、传动可达范围和力矩上限差异。明确八个潜在越界轴的处理和动作历史语义 |
| P0 | 验证退出、掉线、旧指令和超时后的状态 | 两套官方状态机、当前硬件工作线程 | 通过离线回放覆盖 IMU 断流、一条 CAN 失效、手柄断开、旧命令和推理超时。能看出停机原因、最后有效帧以及是否需要重新使能 |
| P1 | 增加可回放的策略与硬件诊断 | 官方 ROS 2 观测、动作发布，Mini-Hi 目标与实测对照 | 保存同一次推理的 355 维输入、21 维原始与裁剪动作、目标角、PD 各项、实际发送值和时间戳，可重算选定一帧 |
| P1 | 量化调度并在仿真复现实机周期 | Mini-Hi 独立循环与求解统计 | 报告策略和 PD 的 P50、P95、P99、最大间隔、丢周期数、每轴新反馈率和五路发包时差。相同输入下能对照连续 PD 与力矩保持两种结果 |
| P1 | 将启动检查结果显式呈现 | 官方 ROS 2 配置服务与原厂分阶段操作 | 操作者能区分模型加载、反馈有效、允许输出、站姿过渡、策略运行和故障停用。窗口、进程与使能状态分别显示 |
| P2 | 按测试结果选择是否分离回调、增加接触估计或更换推理后端 | 官方 ROS 2 回调组和 Mini-Hi 估计器 | 先取得瓶颈证据。新方案在相同数据回放下对比时间分布、关节目标误差和故障行为，再决定是否采用 |

**最终取舍**　如果近期目标是让当前 21 轴策略从 Gazebo 走到 Orin，最有价值的是让同一帧数据从电机、IMU 一直追溯到策略和最终力矩。官方 ROS 2 示例提供了观测和动作可视化的起点，Mini-Hi 提供了硬件适配、估计和控制时序的参考。现有证据不足以支持直接更换为原厂 12 轴模型、套用其踝矩阵、提高策略频率或把主机 PD 迁到未经验证的外部主控。
