# Python 示例

- [canport](canport/README.md) 直接指定 CAN 通道和电机 ID。
- [motors](motors/README.md) 从 YAML 加载整机配置，访问其中的电机。

示例导入 `hightorque_robot`，安装方式见 [Python 打包说明](../../tools/python-build/README.md)。`motors_*` 使用相对于工作目录的 `../robot_param/robot_config.yaml`，可以从仓库的 `build/` 目录运行这些脚本。
