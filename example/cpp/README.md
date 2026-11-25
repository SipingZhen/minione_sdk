# C++ 示例

- [canport](canport/README.md) 直接指定 CAN 通道和电机 ID。
- [motors](motors/README.md) 从 YAML 加载整机配置，通过 `Robot` 和 `Motor` 操作电机。

从仓库根目录执行 `cmake -S . -B build` 和 `cmake --build build`。编译后，在 `build/` 中运行与源码同名的程序，`motors_*` 使用相对于工作目录的 `../robot_param/robot_config.yaml`。
