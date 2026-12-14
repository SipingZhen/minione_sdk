# C++ 示例

- [canport](canport/README.md) 直接指定 CAN 通道和电机 ID。
- [motors](motors/README.md) 从 YAML 加载整机配置，通过 `Robot` 和 `Motor` 操作电机。
- [example_policy.cpp](example_policy.cpp) 离线演示关节顺序转换、动作到位置目标的转换和 PD 力矩计算。

从仓库根目录执行 `cmake -S . -B build` 和 `cmake --build build`。编译后，可在 `build/` 中运行与源码同名的程序。整机反馈、往复和零位示例使用相对于工作目录的 `../robot_param/robot_config.yaml`。五路 CAN 简谐运动示例通过命令行接收限位配置路径。

运行单电机反馈时，可在 `build/` 中执行 `./canport_feedback` 或 `./motors_feedback`。多电机调试可在 [canport_run.cpp](canport/canport_run.cpp) 中指定通道和 ID，也可从 [单电机拓扑](../../robot_param/1dof_params.yaml) 复制一份 YAML，按实际连接增加电机条目并更新 `motor_num`，再让 `robot_config.yaml` 的 `param_file` 指向它。

从仓库根目录运行 `./build/minione-deploy/example_policy minione_sdk/config/minione.yaml` 可核对 Policy 的离线计算。
