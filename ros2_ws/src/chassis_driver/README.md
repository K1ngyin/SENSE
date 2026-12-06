# chassis_driver

读取 STM32 底盘反馈并发布 ROS 2 传感器话题，同时订阅 `/cmd_vel` 并通过同一串口发送速度控制帧。反馈和控制由同一个节点独占串口，避免多个进程争用设备。

## 构建和启动

在已安装 ROS 2 Humble 的计算板上，从工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select chassis_driver
source install/setup.bash
ros2 launch chassis_driver chassis_driver.launch.py
```

默认 `port:=auto` 会优先查找 `/dev/serial/by-id/` 下的稳定设备名，并在目标唯一时选用；找不到稳定设备名时，会尝试唯一的 `/dev/ttyUSB*` 或 `/dev/ttyACM*`。检测到多个候选设备时节点会报告候选路径并继续重试，不会任意选择。设备不止一个时可显式指定：

```bash
ros2 launch chassis_driver chassis_driver.launch.py port:=/dev/ttyUSB0
```

`odom_topic` 默认是 `/odom`，SLAM 启动文件将它设为 `/wheel/odom`。启动文件默认使用 `odom_yaw_source:=imu`，将 STM32 的轮速与同帧、已校准的车体 IMU Z 轴角速度积分为里程计。这样可以减少低速转弯时 STM32 轮速差上报波动造成的航向偏差。加 `odom_yaw_source:=wheel` 可切换到纯轮式积分。纯轮式里程计一直可以通过主话题加 `_raw` 后缀访问。EKF 继续独立融合轮速和 IMU，并发布 `odom -> base_link` TF。

确保运行用户有串口设备访问权限。串口监视脚本运行时应先停止它，避免两个进程争用同一串口。

## 发布话题

| 话题 | 类型 | 内容 |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | 底盘轮速、选定来源的偏航角速度及其积分位姿 |
| `/odom_raw` | `nav_msgs/msg/Odometry` | STM32 轮速和轮式偏航角速度的积分，用于对照 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 三轴加速度与角速度；反馈帧未提供姿态，orientation 标记为不可用 |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | 电池电压；协议未提供的电量和电流字段标记为未知 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 串口连接、帧率、校验错误、帧超时、电机标志、命令超时和限幅统计 |

反馈帧没有 STM32 时间戳，消息时间戳使用计算板 ROS 时钟，速度积分间隔使用本地单调时钟。超过 `max_integration_dt_sec` 的间隔不用于位姿积分，并计入诊断信息。

## `/cmd_vel` 控制

订阅类型为 `geometry_msgs/msg/Twist`。支持 `linear.x`（m/s）和 `angular.z`（rad/s）；L150 不支持 Y 轴平移，`linear.y` 及其他未支持分量会被忽略并记入诊断。控制帧以 20 Hz 定期发送，超过 `cmd_vel_timeout_sec` 没有新命令时自动发送零速度。默认速度限制为 `linear.x` ±0.2 m/s、`angular.z` ±0.5 rad/s，超过后会限幅；可在 YAML 中修改。

串口读取超时和写入超时分开配置：默认 `serial_timeout_sec=0.01`、`serial_write_timeout_sec=0.1`。若写控制帧超时，节点会关闭并尝试重连串口；重连期间无法发出速度指令，底盘端应配置串口失联停车保护。

控制帧依据《L150-C30D SE 避障巡线雷达小车用户手册（2026.10.29）》：11 字节，帧头 `0x7B`，两个预留字节置零，X/Y/Z 三轴目标速度为大端有符号 16 位数，BCC 为前 9 字节异或，帧尾 `0x7D`。线速度和角速度分别按 0.001 m/s、0.001 rad/s 编码。手册定义 Z 轴正方向为逆时针，与 ROS `angular.z` 一致。L150 不支持 Y 轴平移，因此 Y 速度发零。

ROS 控制模式需在小车处于 APP 或 PS2 遥控模式时使用；控制串口为 STM32 的 UART3，主控板经 CH9102 USB 串口连接计算板。反馈帧仍为 24 字节、20 Hz，BCC 对帧头及前 21 个字段异或。C30D SE 固件以 ±2000°/s 量程输出 ICM45608 的 16 位陀螺仪原始计数，驱动按每计数 `radians(2000) / 32768` 转为 rad/s。若串口断开，节点无法发送停止帧；底盘固件侧仍需有串口失联停车保护。初次上电控制前请先架空车轮验证方向和限速。

### 完整运行示例：前进并向右转

小车先切换到 APP 或 PS2 遥控模式。打开两个终端；每个新终端都需要加载 ROS 2 环境，除非已将 source 命令加入 `~/.bashrc`。

终端 A 启动底盘驱动并保持运行：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select chassis_driver
source install/setup.bash
ros2 launch chassis_driver chassis_driver.launch.py
```

如果驱动节点已经运行，不要再启动第二个实例。终端 B 加载环境并持续发布前进、同时顺时针右转的速度指令：

```bash
source /opt/ros/humble/setup.bash
source ~/project/SENSE/ros2_ws/install/setup.bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: -0.3}}"
```

其中 `linear.x: 0.1` 表示前进 0.1 m/s，`angular.z: -0.3` 表示顺时针右转 0.3 rad/s。按终端 B 的 `Ctrl+C` 停止发布后，驱动会在 `cmd_vel_timeout_sec` 超时后持续发送零速度；需要立即停车时可先停止持续发布，再单独发送一次全零 Twist。

简单发布示例如下，停止发布后节点会在超时后归零：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}"
```

当前默认假设反馈速度按 X 前、Y 横向、Z 旋转表达，`vx/vy` 是编码器反馈速度，电机标志 `0` 表示使能、`1` 表示失能。新版手册定义反馈 Z 轴正方向为逆时针，驱动按该方向发布 `/odom` 并积分 yaw。IMU 轴向仍应结合主控板安装方向和 `imu_link` 外参核对。里程计协方差是初始配置值，需根据实测调参。

## 轮式里程计与 IMU 动作测试

在平坦空地上标出起点和互相垂直的两条方向线，把小车切到 APP 或 PS2 遥控模式。先停止正在运行的底盘驱动或 SLAM，测试启动文件会启动一套独立的底盘驱动、EKF 和 RViz2。用 `move:=true` 明确启用自动动作。按 `Ctrl+C` 可退出测试。

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select chassis_driver robot_description sense_slam
source install/setup.bash
ros2 launch sense_slam wheel_imu_test.launch.py move:=true
```

如需指定串口，可加 `port:=/dev/ttyUSB0`。省略 `move:=true` 时只打开观测。计算板无图形桌面时，加 `use_rviz:=false`，然后在同一 ROS 2 网络中有图形桌面的一端加载相同工作区并运行：

```bash
rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/wheel_imu_test.rviz"
```

默认按 AKM（阿克曼）底盘发送定时指令。启动后先发送零速 8 秒，再以 `0.10 m/s` 直行 10 秒，以 `0.10 m/s` 和 `+0.40 rad/s` 向右转 4 秒，再以 `0.10 m/s` 直行 10 秒，最后持续发送零速。各阶段直接按时间切换，轮式里程计和 IMU 用于记录和显示。实际位移和转角取决于底盘。用 `first_straight_m` 调整第一段的标称距离，用 `right_turn_seconds` 调整右转指令时长。

默认 `right_turn_positive:=true` 按已测底盘的转向极性发送指令。如果底盘使用 ROS 标准的负角速度右转，启动时加 `right_turn_positive:=false`。支持原地转向的底盘可加 `turn_in_place:=true`。`turn_only:=true` 保留原有的定时右转和左转诊断。要先验证转向和停车，可加 `turn_probe:=true` 只发一次 1 秒右转，并持续发零速等待停稳确认。

RViz2 固定坐标系为 `odom`，网格间距是 10 cm。橙色箭头是 `/wheel/odom`，默认用轮速和 IMU Z 轴角速度积分，可用 `odom_yaw_source:=wheel` 切回纯轮式轨迹。也可以在 RViz 添加 `/wheel/odom_raw`，同时查看 STM32 的纯轮式反馈。蓝色箭头和车模是 `/chassis_test/imu_odom`，其前进速度来自轮速计，朝向只由 IMU Z 轴角速度积分。可对照地面标记检查两段直行的长度和转弯前后的航向。可单独关闭一个显示项查看重合的箭头。
