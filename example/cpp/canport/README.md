# C++ CAN 通道示例

这些示例直接创建编号为 1 的 `CanPort`，循环的目标周期为 1 ms。

| 文件 | 作用 |
| --- | --- |
| [canport_feedback.cpp](canport_feedback.cpp) | 查询电机 1 的状态并打印模式、故障、位置、速度和转矩。 |
| [canport_run.cpp](canport_run.cpp) | 控制电机 1、2、3 往复运动，每秒切换一次目标位置，目标为 ±0.314 rad。 |
| [canport_move_zero.cpp](canport_move_zero.cpp) | 以给定的速度和加速度让电机 1、2、3 移动到当前零位。 |
| [canport_set_zero.cpp](canport_set_zero.cpp) | 启动时重新标定电机 1 的零位，随后循环查询并打印反馈。 |
