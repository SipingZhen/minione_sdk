# 每条消息对应一个电机，使用 CAN 通道号和通道内电机 ID 标识。
uint8 can_port_id
uint8 id
uint8 mode
uint8 fault
# 以下为 SDK 解码后的反馈量，默认角度单位为弧度。
float32 position
float32 velocity
float32 torque
