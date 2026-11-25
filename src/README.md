# 核心 SDK 源码

| 文件 | 作用 |
| --- | --- |
| [robot.cpp](robot.cpp) | 读取机器人配置并创建 CAN 通道和电机对象。提供按通道和电机 ID 控制、查询，以及整机批量发送等接口。 |
| [motor.cpp](motor.cpp) | 将单台电机的控制指令转给所属 `CanPort`，并按电机 ID 读取反馈缓存。 |
| [canport.cpp](canport.cpp) | 枚举通信板串口、初始化 CAN 通道、组装并发送控制帧。后台线程接收应答，更新通道状态和各电机的反馈。 |
| [parse_robot_params.cpp](parse_robot_params.cpp) | 从入口 YAML 的 `param_file` 加载机器人配置，解析通道列表及其电机 ID 和名称。字段错误会报告配置位置。 |
| [convert.cpp](convert.cpp) | 在应用层浮点值和协议定点整数之间换算位置、速度和转矩，并编码加速度及控制增益。 |
| [crc.cpp](crc.cpp) | 提供串口帧头和载荷使用的 CRC-8 查表算法。 |

应用可以通过 `Robot` 和 `Motor` 控制 YAML 中配置的电机，也可以直接创建 `CanPort`。控制方法先把参数写入通道的发送缓冲区，调用 `send()` 后才写入串口。状态查询会立即发送，后台接收线程将应答解码到缓存，`get_motor_state()` 读取缓存中的状态。
