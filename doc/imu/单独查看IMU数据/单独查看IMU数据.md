# 单独查看 IMU 数据

## 1. 操作前确认

1. 机器人已开机，主控可以登录。
2. 先停掉正在运行的运控程序。运控和本文的 IMU 程序会占用同一个串口，不能同时开。
4. 需远程登录到机器人上操作

登录示例，把 IP 换成这台机器人的地址：

```bash
ssh nvidia@192.168.x.x
```

## 2. 找到 livelybot_sdk

在机器人上执行：

```bash
find /home /opt /sim2real -type d -name livelybot_sdk 2>/dev/null
```

记下找到的路径。常见形式如下：

```text
/home/nvidia/xxx/src/livelybot_sdk
/opt/xxx/src/livelybot_sdk
```

如果这条命令没有结果，再查一次：

```bash
find /home /opt /sim2real -type d -name livelybot_robot 2>/dev/null
```

后面步骤里的 `livelybot_sdk`，都换成实际找到的路径。

## 3. 找到环境文件 setup.bash

`livelybot_sdk` 一般在工作空间的 `src` 目录下。工作空间根目录里会有 `install/setup.bash` 或 `devel/setup.bash`。

把下面的路径换成第 2 步找到的路径后执行：

```bash
SDK=/home/nvidia/xxx/src/livelybot_sdk
WS=$(dirname "$SDK")
[ "$(basename "$WS")" = "src" ] && WS=$(dirname "$WS")

echo "工作空间: $WS"
ls "$WS/install/setup.bash" "$WS/devel/setup.bash"
```

判断方法：

| 看到的文件 | 后面要 source 的文件 |
| --- | --- |
| 有 `install/setup.bash` | `<工作空间>/install/setup.bash` |
| 没有 install，只有 `devel/setup.bash` | `<工作空间>/devel/setup.bash` |
| 两个都没有 | 停下来，把第 2、3 步的完整输出发给技术支持 |

后文用 `<setup.bash路径>` 表示这里确认到的文件。


## 4. 启动 ROS

第 1 个终端执行：

```bash
source /opt/ros/noetic/setup.bash
roscore
```

这个窗口保持打开，不要关。

如果提示 `roscore` 已经在运行，说明 ROS 主节点还在。先确认运控已经停掉，再继续后面步骤。

## 5. 单独启动 IMU

第 2 个终端执行下面 3 行。第 2 行换成第 3 步确认的 `setup.bash`：

```bash
source /opt/ros/noetic/setup.bash
source <setup.bash路径>
rosrun yesense_imu yesense_imu_node _yesense_port:=/dev/ttyUSB0 _yesense_baudrate:=460800
```

示例 1，工作空间里有 install：

```bash
source /opt/ros/noetic/setup.bash
source /home/nvidia/xxx/install/setup.bash
rosrun yesense_imu yesense_imu_node _yesense_port:=/dev/ttyUSB0 _yesense_baudrate:=460800
```

启动成功后，这个窗口会停在 IMU 程序里，持续占用串口。不要关这个窗口。

## 6. 查看 IMU 数据

第 3 个终端执行：

```bash
source /opt/ros/noetic/setup.bash
source <setup.bash路径>
```

先看有没有数据、频率是否正常：

```bash
rostopic hz /imu/data
```

正常时大约是 `200` Hz 左右。看到频率后，按 `Ctrl+C` 结束。

再看姿态数据：

```bash
rostopic echo /yesense/sensor_data
```

这个话题里可以直接看到：

- `accel`：加速度、角速度
- `quaternion`：四元数
- `eulerAngle`：横滚 `roll`、俯仰 `pitch`、航向 `yaw`，单位是度

也可以看标准 IMU 话题：

```bash
rostopic echo /imu/data
```

看完后按 `Ctrl+C` 结束显示。结束显示不会关掉 IMU 程序。

## 7. 如果不行，改用备用软件包

备用软件包：

[sim2real.tar.gz](./sim2real.tar.gz)

把这个压缩包和本文放在同一目录。客户电脑上打开上面的链接，即可拿到 `sim2real.tar.gz`。

### 7.1 把压缩包放到机器人上

在自己电脑上执行，把 IP 换成这台机器人的地址：

```bash
scp sim2real.tar.gz nvidia@192.168.x.x:~/
```

用户名以现场机器为准。

### 7.2 解压

登录机器人后执行：

```bash
cd ~
```

如果机器人上已经有 `~/sim2real`，先改名备份，避免覆盖客户原来的文件：

```bash
mv ~/sim2real ~/sim2real_bak
```

然后解压：

```bash
tar -xzvf ~/sim2real.tar.gz 
ls ~/sim2real/install/setup.bash
ls ~/sim2real/install/lib/yesense_imu/yesense_imu_node
```

两条 `ls` 都能看到文件，说明解压成功。

### 7.3 启动 ROS

第 1 个终端执行：

```bash
source /opt/ros/noetic/setup.bash
roscore
```

这个窗口保持打开，不要关。

### 7.4 单独启动 IMU

第 2 个终端执行：

```bash
source /opt/ros/noetic/setup.bash
source ~/sim2real/install/setup.bash
rosrun yesense_imu yesense_imu_node _yesense_port:=/dev/ttyUSB0 _yesense_baudrate:=460800
```

启动成功后，这个窗口会停在 IMU 程序里，持续占用串口。不要关这个窗口。

如果提示串口打不开，先确认运控已经停掉，再检查 IMU 串口名：

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

串口不是 `/dev/ttyUSB0` 时，把上面命令里的串口换成实际名字。

### 7.5 查看 IMU 数据

第 3 个终端执行：

```bash
source /opt/ros/noetic/setup.bash
source ~/sim2real/install/setup.bash
rostopic echo /imu/data
```

看完后按 `Ctrl+C` 结束显示。结束显示不会关掉 IMU 程序。

### 7.6 查看结束后恢复

1. 在第 2 个终端按 `Ctrl+C`，停止 IMU 程序。
2. 在第 1 个终端按 `Ctrl+C`，停止 `roscore`。
3. 如果第 7.2 步备份过原来的 `~/sim2real`，确认 IMU 查看已经结束后，再恢复客户原来的目录：

```bash
rm -rf ~/sim2real
mv ~/sim2real_bak ~/sim2real
```

