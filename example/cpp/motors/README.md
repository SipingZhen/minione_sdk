# C++ 整机电机示例

这些示例从 `../robot_param/robot_config.yaml` 加载 `Robot`，通过 `robot.motors` 访问配置中的电机。循环的目标周期为 1 ms。

| 文件 | 作用 |
| --- | --- |
| [motors_feedback.cpp](motors_feedback.cpp) | 遍历电机发出状态查询，再打印各电机的反馈。 |
| [motors_run.cpp](motors_run.cpp) | 给所有电机下发同一位置目标，每秒在 ±0.314 rad 间切换一次。 |
| [motors_move_zero.cpp](motors_move_zero.cpp) | 以给定的速度和加速度让所有电机移动到当前零位。 |
| [motors_set_zero.cpp](motors_set_zero.cpp) | 启动时重新标定所有电机的零位，随后循环查询并打印反馈。 |
