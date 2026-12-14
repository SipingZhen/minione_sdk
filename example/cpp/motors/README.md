# C++ 整机电机示例

反馈、往复和零位示例从 `../robot_param/robot_config.yaml` 加载 `Robot`，通过 `robot.motors` 访问配置中的电机，控制循环的目标周期为 1 ms。五路 CAN 简谐运动示例直接使用 `CanPort`。

| 文件 | 作用 |
| --- | --- |
| [motors_feedback.cpp](motors_feedback.cpp) | 遍历电机发出状态查询，再打印各电机的反馈。 |
| [motors_run.cpp](motors_run.cpp) | 给所有电机下发同一位置目标，每秒在 ±0.314 rad 间切换一次。 |
| [motors_move_zero.cpp](motors_move_zero.cpp) | 以给定的速度和加速度让所有电机移动到当前零位。 |
| [motors_set_zero.cpp](motors_set_zero.cpp) | 启动时重新标定所有电机的零位，随后循环查询并打印反馈。 |
| [motors_sine_5can.cpp](motors_sine_5can.cpp) | 控制五路 CAN 上的 21 台电机回到各自的行程中心，再同相做简谐运动。 |

## 五路 CAN 简谐运动

在 [motors_sine_5can.yaml](../../../robot_param/motors_sine_5can.yaml) 中填写每台电机在实际反馈坐标下的 `[下限, 上限]`，单位为 rad。第 1 组只有一台，ID 默认为 1，由 `can1_motor_id` 指定。第 2、3 组按 ID 1–6 排列，第 4、5 组按 ID 1–4 排列。`canport_ids` 按组指定 SDK 日志中的 `[CanPortN]` 编号，当前配置为 `[1, 2, 7, 4, 5]`，第 3 组接到 CAN 7。省略此字段时按 `[1, 2, 3, 4, 5]` 连接。

从仓库根目录执行以下命令。`--dry-run` 校验配置并打印每台电机的中心和摆动区间，且无需连接通信板。省略该选项即运行电机。

```bash
cmake -S . -B build
cmake --build build --target motors_sine_5can
./build/motors_sine_5can --dry-run robot_param/motors_sine_5can.yaml
./build/motors_sine_5can robot_param/motors_sine_5can.yaml
```

程序收到所有电机的新鲜反馈后开始计时。前 0.9 s 的位置目标从实测位置平滑过渡到各自的中心，随后保持中心到第 1 秒。程序确认 21 台电机均到达中心后进入正弦阶段。两段轨迹均按 100 Hz 更新目标，所有轴共用同一时钟，每轮按通道依次发送。对于下限 `lo`、上限 `hi`，中心为 `(lo + hi) / 2`，振幅为 `0.45 × (hi - lo)`，周期为 5 s，峰峰行程为总范围的 90%。

按 `Ctrl+C` 停止。若第 1 秒有轴未到中心，或运动中发生反馈超时、越限或电机故障，程序会退出控制循环并向五路发送停止命令。实际跟踪效果取决于电机和负载。

限位未知时，可用 `--feedback` 查看五路电机的实测位置。该模式支持 `limits_rad` 留空，按 `canport_ids` 连接并显示 SDK 通道号，每 0.5 s 输出一组位置，`--` 表示该 ID 未收到本轮反馈。现场确认机构允许的两个端点后，可把对应的电机位置填入配置。

```bash
./build/motors_sine_5can --feedback robot_param/motors_sine_5can.yaml
```
