# 电机 SDK 函数接口

本文对应当前仓库的 HighTorque Robot SDK **v6.0.3**。C++ 工程链接 CMake 目标 `hightorque_robot`。SDK 通过 USB 串口与通信板收发，通信板再通过 FDCAN 与电机通信。当前代码要求通信板固件达到 v6.0.0。 [构建配置](../CMakeLists.txt) · [SDK 版本](../include/version.h) · [通信板初始化](../src/canport.cpp)

## 创建对象和定位电机

| 接口 | 用途 |
| --- | --- |
| `CanPort(uint8_t can_port_id, std::initializer_list<int> ids)` | 打开一条 SDK CAN 通道并注册电机。例如 `CanPort(7, {1, 2, 3, 4, 5, 6})`。 |
| `CanPort(uint8_t can_port_id, const std::map<uint8_t, std::string>& map_id_name)` | 按 `ID → 名称` 注册电机，名称保存在反馈的 `name` 字段。 |
| `Robot(const std::string& config_path)` | 从入口 YAML 的 `param_file` 加载拓扑，创建多个 `CanPort` 和 `Motor`。 |
| `Robot()` | 从相对进程工作目录的 `../robot_param/robot_config.yaml` 加载拓扑。 |
| `Motor(CanPort* port, uint8_t id)` | 创建指定电机的句柄。`Motor` 引用 `CanPort`，后者应在句柄的使用期间保持有效。 |
| `uint8_t Motor::get_id() const` | 获取电机 ID。 |

每台电机以 **SDK 通道号和该通道的电机 ID** 定位。SDK 支持注册 ID `1–30`。通道号从 `1` 开始，对应 SDK 启动时打印的 `[CanPortN] serial -> ...` 顺序。打开串口或握手失败的路径可能直接退出进程。 [CanPort 定义](../include/canport.h) · [Motor 定义](../include/motor.h)

`Robot` 提供 `can_ports` 和 `motors` 两个公共成员。当前 `Robot` 按 YAML 条目顺序创建通道 `1…N`，解析出的 `canport_id` 仅保存在参数结构里。当前 21 轴 demo 直接创建 `CanPort`，按 `canport_ids: [1, 2, 7, 4, 5]` 打开五路，电机分组为 `1 / 6 / 6 / 4 / 4`。如果需要显式选用 CAN 7，可以使用 `CanPort(7, ids)`。 [Robot 实现](../src/robot.cpp) · [五路 demo 通道配置](../robot_param/motors_sine_5can.yaml)

## 运动控制

表中使用 `Motor` 的签名。`CanPort` 版本在最前面增加 `uint8_t id`，`Robot` 版本在最前面增加 `uint8_t can_port_id, uint8_t id`。这些函数的返回值都是 `void`。

| 接口 | 参数与用途 |
| --- | --- |
| `position(float pos)` | 设置位置目标 `pos`，使用电机当前的零位坐标。适合应用自己生成并更新位置轨迹。 |
| `velocity(float vel)` | 设置有符号的速度目标 `vel`。 |
| `torque(float tqe)` | 设置力矩目标 `tqe`。 |
| `vel_acc(float vel, float acc)` | 设置速度目标 `vel` 和加速度参数 `acc`。 |
| `pos_vel_acc(float pos, float vel, float acc)` | 设置位置目标 `pos`，并传入该模式的速度、加速度参数。回到当前零位时可将 `pos` 设为 `0`。 |
| `pos_vel_MAXtqe(float pos, float vel, float max_tqe)` | 设置位置、速度与最大力矩参数。`MAXtqe` 区分大小写。 |
| `pos_vel_tqe_kp_kd(float pos, float vel, float tqe, float kp, float kd)` | 设置位置和速度目标、前馈力矩，以及位置和速度增益。驱动固件执行该模式。 |

默认角度单位由 `ANGLE_UNIT = RADIAN_2PI` 决定。`pos` 为 rad，`vel` 为 rad/s，`acc` 为 rad/s²，`tqe` 与 `max_tqe` 为 N·m，`kp` 为 N·m/rad，`kd` 为 N·m/(rad/s)。应用应根据实机行程和负载验证目标及参数，协议编码范围仅用于数值表示。 [参数转换](../src/convert.cpp) · [发送编码](../src/canport.cpp)

### 下发一轮目标

1. 按通道填充本轮所有参与控制的电机目标。例如 `port.pos_vel_acc(id, target_rad, speed_rad_s, accel_rad_s2)`。
2. 调用 `port.send()` 发出这一通道的指令，或者调用 `robot.send()` 依次发送整机各通道的缓冲。`Motor` 通过所属通道发送。
3. 从反馈确认电机的实际位置和状态。`send()` 是 `void`，发送缓冲写出后，是否收到有效反馈和是否到位仍由应用判断。

同一通道的发送缓冲只有一种命令模式。应在一轮中使用同一模式填齐各轴目标，并在切换模式后重新填充。`send()` 会保留已有缓冲，后续同模式只设置部分轴会沿用其他轴的旧目标。`request_motor_state()` 会把缓冲切到查询模式并立即发送，因此主动查询放在本轮填目标之前。控制函数按 `id - 1` 定位槽位，调用前确认 ID 已注册，并由同一发送线程组织该通道的写入和发送。 [发送缓冲实现](../src/canport.cpp) · [整机发送实现](../src/robot.cpp)

## 停止、制动与零位

| 接口 | 调用范围和结果 |
| --- | --- |
| `Motor::stop()`、`CanPort::stop(id)`、`Robot::stop(can_port_id, id)` | 准备指定电机的停止指令，随后调用对应通道或整机的 `send()`。 |
| `CanPort::stop()`、`Robot::stop()` | 准备当前通道或整机全部已注册电机的停止指令，随后调用 `send()`。 |
| `Motor::brake()`、`CanPort::brake(id)`、`Robot::brake(can_port_id, id)` | 准备指定电机的制动指令，随后调用 `send()`。 |
| `CanPort::brake()`、`Robot::brake()` | 准备当前通道或整机全部已注册电机的制动指令，随后调用 `send()`。 |
| `uint8_t CanPort::motor_zero_pos_reset()` | 对本通道已注册电机重新标定参考零位。函数内部发送停止、等待并查询重置应答，调用可能阻塞。返回 `0` 表示 SDK 的应答检查通过，`1` 表示失败。 |
| `uint8_t Robot::motor_zero_pos_reset()` | 逐通道调用零位重置。所有通道通过时返回 `0`，任一通道失败时返回 `1`。 |
| `Motor::reset()`、`CanPort::reset([id])`、`Robot::reset([can_port_id, id])` | 头文件中有声明，当前 `MODE_RESET` 缺少发送长度处理。实际调用会触发 `mode ... has been deprecated` 并退出进程。 |

**回到现有 0 位**用 `pos_vel_acc(..., 0.0f, vel, acc)` 加 `send()`。**把当前位置设为新 0 位**用 `motor_zero_pos_reset()`。重置前应确认机械参考姿态。SDK 每次重置都会清除已注册电机的缓存应答标志，调用方应依据新的位置反馈确认标定结果。析构 `CanPort` 会回收接收线程并关闭串口，应用退出控制循环时应先发送需要的停止或制动指令。 [零位与停止实现](../src/canport.cpp) · [整机零位重置实现](../src/robot.cpp)

## 反馈、故障和版本

| 接口 | 结果 |
| --- | --- |
| `void CanPort::request_motor_state()` | 立即向本通道发送状态查询。反馈由后台接收线程更新。 |
| `void Motor::request_motor_state()` | 转发到所属通道，查询范围为整条通道。 |
| `void Robot::request_motor_state()` | 逐个查询各通道。 |
| `bool CanPort::get_motor_state(uint8_t id, motor_state_t& state)` | 受锁保护地复制一台电机的缓存。`true` 表示找到该 ID，位置的有效性和时效需要另行校验。 |
| `motor_state_t* CanPort::get_motor_state(uint8_t id)` | 返回该 ID 的内部缓存指针，未知 ID 返回 `nullptr`。 |
| `motor_state_t* Motor::get_motor_state()` | 返回本电机的内部缓存指针。 |
| `motor_state_t* Robot::get_motor_state(uint8_t can_port_id, uint8_t id)` | 按通道和 ID 获取缓存指针，无效地址返回 `nullptr`。 |
| `fdcan_state_s* CanPort::get_can_port_state()` | 返回当前通道的内部状态指针。 |
| `fdcan_state_s CanPort::copy_can_port_state()` | 受锁保护地复制当前通道状态。 |
| `fdcan_state_s* Robot::get_can_port_state(uint8_t can_port_id)` | 按通道查找内部状态指针，无效通道返回 `nullptr`。 |
| `version_s CanPort::get_sdk_version()` | 返回宿主侧 SDK 版本。 |
| `version_s CanPort::get_comm_version()` | 返回该通道通信板的固件版本。 |

`motor_state_t` 包含 `mode`、`fault`、`position`、`velocity`、`torque`、`num`、`time`、`fw_version`、`model`、`name` 和零位应答标志 `flag`。在收到有效回传时，电机 `fault == 0` 表示正常。`position == 999.0f` 表示尚无有效位置或反馈已超时。读取到新样本可以用 `num` 的变化判断，也可以结合有效位置和 `time` 检查时效。超时处理也会写 `time`，所以应同时检查位置占位值。`version_s` 中用 `major`、`minor`、`patch` 访问版本号。 [反馈结构](../include/canport.h) · [接收处理](../src/canport.cpp)

指针重载、`CanPort::map_motors_state`、`CanPort::can_port_state` 都指向或直接暴露接收线程会更新的数据。并发控制循环读取单电机反馈时用 `port.get_motor_state(id, state)` 取得副本，读取通道状态用 `port.copy_can_port_state()`。 [CanPort 接口](../include/canport.h)

`fdcan_state_s` 的 `fault` 是总线状态，`rx_err_num`、`tx_err_num` 分别是接收和发送错误计数。状态枚举为 `UNKNOWN (-1)`、`OK (0)`、`ERROR_WARNING (1)`、`ERROR_PASSIVE (2)`、`BUS_OFF (3)`。诊断时可同时记录通道错误计数、电机故障码和反馈新鲜度。 [FDCAN 状态定义](../include/serial_struct.h)

下面的 C++ 程序查询 CAN 7，等待 ID 1 的有效位置反馈，超时则退出。构造 `CanPort` 会打开实机串口。

```cpp
#include "canport.h"

#include <chrono>
#include <cstdio>
#include <thread>

int main()
{
    using Clock = std::chrono::steady_clock;

    CanPort port(7, {1, 2, 3, 4, 5, 6});
    const auto deadline = Clock::now() + std::chrono::seconds(1);
    while (Clock::now() < deadline)
    {
        const auto requested_at = Clock::now();
        port.request_motor_state();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        motor_state_t state{};
        if (port.get_motor_state(1, state) && state.num != 0 &&
            state.position != 999.0f && state.time >= requested_at)
        {
            std::printf("CAN 7 ID 1: %.4f rad, fault=%d\n", state.position, state.fault);
            return state.fault == 0 ? 0 : 1;
        }
    }
    std::fprintf(stderr, "CAN 7 ID 1: no fresh feedback\n");
    return 1;
}
```

## 配置解析与协议辅助函数

| 头文件 | 可调用函数 |
| --- | --- |
| [`parse_robot_params.h`](../include/parse_robot_params.h) | `RobotParams parse_robot_params(const std::string& config_path)`。只解析入口 YAML 及其 `param_file`，返回机器人名称和通道、电机清单，无需连接硬件。 |
| [`convert.h`](../include/convert.h) | `pos_float2int()`、`vel_float2int()`、`tqe_float2int()`、`acc_float2int()`、`kp_float2int()`、`kd_float2int()` 把 `float` 转成 `int16_t`。`pos_int2float()`、`vel_int2float()`、`tqe_int2float()` 用于解码。 |
| [`crc.h`](../include/crc.h) | `uint8_t crc8_ccitt(const uint8_t* data, uint32_t len)` 为串口帧计算 CRC。`crc16_ccitt()` 目前只有声明，当前静态库无法链接对它的调用。 |

Minione 整机 Policy、状态回调及批量力矩接口见 [Minione SDK 文档](../minione_sdk/README.md)。
