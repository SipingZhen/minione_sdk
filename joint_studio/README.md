# Minione Joint Studio（独立可视化交互关节控制工具）

位于仓库独立目录 `joint_studio/`，用于打开 Minione 21 轴 URDF 3D 可视化，并通过以下三种方式改变**仿真**或**实机**的关节位置，底层统一采用**限速线性插值 + PD 力矩控制**：

1. **RViz 2 3D 拖拽**：在 RViz 2 顶部工具栏选中 `Interact`，直接拖拽机器人各关节上的彩色旋转圆环（按肢体分色）。
2. **Web 滑动条与单轴数值输入**：浏览器打开 `http://127.0.0.1:8765`（在 Orin 上运行时可从开发电脑直接访问 `http://192.168.50.2:8765`），支持 `rad / deg` 切换、实时拖动滑块或直接输入目标角度。
3. **批量数值写入 / ROS 2 话题**：支持在页面粘贴 JSON 字典（如 `{"waist_yaw_joint": 0.2}`）或 21 维数组，也可向 `/joint_studio/target_joints`（`sensor_msgs/msg/JointState`）发布目标。

## 启动方式

### 1. 仿真模式（默认，内置 21 轴 PD 动力学）

```bash
./joint_studio/run.sh --mode sim
```

- 自动打开 RViz 2（带 `RobotModel` 和 21 个 3D `InteractiveMarkers` 拖拽圆环）并启动 Web 控制面板 `http://127.0.0.1:8765`。
- 可选参数：`--max-vel 0.25`（线性插值最大角速度 rad/s，硬上限 1.0）、`--kp 15.0`、`--kd 1.0`、`--max-effort 10.0`、`--no-rviz`、`--port 8765`。

### 2. 实机模式（通过 `minione_node` 的 `/minione/effort_command`）

```bash
./joint_studio/run.sh --mode real --config /path/to/your_calibrated_minione.yaml
```

- 在 Orin 上通过 SSH 运行（无界面，从本机电脑浏览器打开 `http://192.168.50.2:8765` 控制；或配合 `minione-ros2 --display` 同时在 Orin 显示器打开 RViz 2）：
  ```bash
  ssh -t nvidia@192.168.50.2 minione-ros2 ./joint_studio/run.sh --mode real --no-rviz
  ```
- **安全机制**：
  - 实机模式启动时**默认禁用力矩输出**，自动先读取并同步 21 轴当前真实角度（避免使能瞬间跳变）。
  - 只有在 YAML 配置了正的 `max_effort_nm`、21 轴与 5 路 CAN 均无故障、且你在界面点击 **“使能 PD 输出”** 后，才开始按 `max_vel` 缓慢线性插值下发 PD 力矩。
  - 力矩输出同时受界面上限、URDF 上限和 YAML `max_effort_nm` 三重限幅；超过 150 ms 无新鲜反馈或点击 **急停 STOP** 会立即调用 `/minione/set_effort_enabled(false)` 停机。

## 自测

```bash
python3 joint_studio/test_joint_studio.py
```
