# chassis_driver

读取 STM32 底盘反馈并发布 ROS 2 传感器话题，同时订阅 `/cmd_vel` 并通过同一串口发送速度控制帧。反馈和控制由同一个节点独占串口，避免多个进程争用设备。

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

订阅类型为 `geometry_msgs/msg/Twist`。支持 `linear.x`（m/s）和 `angular.z`（rad/s）；L150 不支持 Y 轴平移，`linear.y` 及其他未支持分量会被忽略并记入诊断。控制帧默认以 5 Hz 定期发送（每 200 ms 一帧，可通过 `cmd_publish_rate_hz` 调整），超过 `cmd_vel_timeout_sec` 没有新命令时自动发送零速度。从运动切换到零速时，串口线程优先发送停车帧，无需等到下一个周期。默认速度限制为 `linear.x` ±0.2 m/s、`angular.z` ±0.5 rad/s，超过后会限幅；可在 YAML 中修改。

串口读取超时和写入超时分开配置：默认 `serial_timeout_sec=0.01`、`serial_write_timeout_sec=0.1`。若写控制帧超时，节点会关闭并尝试重连串口；重连期间无法发出速度指令，底盘端应配置串口失联停车保护。

控制帧依据《L150-C30D SE 避障巡线雷达小车用户手册（2026.10.29）》：11 字节，帧头 `0x7B`，两个预留字节置零，X/Y/Z 三轴目标速度为大端有符号 16 位数，BCC 为前 9 字节异或，帧尾 `0x7D`。线速度和角速度分别按 0.001 m/s、0.001 rad/s 编码。手册定义 Z 轴正方向为逆时针，与 ROS `angular.z` 一致。L150 不支持 Y 轴平移，因此 Y 速度发零。

ROS 控制模式需在小车处于 APP 或 PS2 遥控模式时使用；控制串口为 STM32 的 UART3，主控板经 CH9102 USB 串口连接计算板。反馈帧仍为 24 字节、20 Hz，BCC 对帧头及前 21 个字段异或。C30D SE 固件以 ±2000°/s 量程输出 ICM45608 的 16 位陀螺仪原始计数，驱动按每计数 `radians(2000) / 32768` 转为 rad/s。若串口断开，节点无法发送停止帧；底盘固件侧仍需有串口失联停车保护。初次上电控制前请先架空车轮验证方向和限速。

## 完整运行示例：前进并向右转

终端 A 启动底盘驱动并保持运行：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select chassis_driver
source install/setup.bash
ros2 launch chassis_driver chassis_driver.launch.py
```

终端 B 加载环境并持续发布前进、同时顺时针右转的速度指令：

```bash
source /opt/ros/humble/setup.bash
source ~/project/SENSE/ros2_ws/install/setup.bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: -0.3}}"
```

其中 `linear.x: 0.1` 表示前进 0.1 m/s，`angular.z: -0.3` 表示顺时针右转 0.3 rad/s。按终端 B 的 `Ctrl+C` 停止发布后，驱动会在 `cmd_vel_timeout_sec` 超时后持续发送零速度；需要立即停车时可先停止持续发布，再单独发送一次全零 Twist。


## 轮式里程计与 IMU 动作测试

终端A

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix chassis_driver)/share/chassis_driver/rviz/wheel_imu_test.rviz"
```

终端B

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch chassis_driver wheel_imu_test.launch.py move:=true use_rviz:=false
```

## 无地图自主探索测试

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to chassis_driver
source install/setup.bash
ros2 launch chassis_driver autonomous_explore_test.launch.py move:=true use_rviz:=false
```

## 键盘控制测试

```bash
cd /home/ucas/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select chassis_driver
source install/setup.bash
ros2 launch chassis_driver keyboard_test.launch.py
```

键盘测试默认匹配 STM32 APP 的速度参数：线速度 0.35 m/s、转向量 π/4 rad/s。按 `W/S/A/D` 控制前后左右，`Q/E/Z/C` 为四个斜向（单独按键），空格停止，`X` 或 Ctrl+C 退出。松开按键依靠终端按键重复超时检测。可用 `linear_speed:=0.1 angular_speed:=0.3` 降速测试。按 APP 与 ROS 固件的符号转换，键盘右方向发送正角速度；请架空验证实际转向。仅键盘启动文件调整驱动限幅，其余启动方式保持原有配置。ROS 模式不执行 APP 模式的板端雷达避障叠加；串口或电脑突然失效时固件可能保持最后指令。

## 控制帧日志

底盘驱动在启动时自动创建 `~/project/SENSE/save/stm32_commands/stm32_commands_<时间戳>_<进程号>.csv`。设置 `SENSE_PROJECT_ROOT` 时使用该项目根目录。串口重连继续写入本次运行的文件。

每个串口写入尝试记录一行，包括周期控制帧、零速帧、超时停车、断连前停车和退出时的三次停车尝试。文件由后台线程写入。磁盘错误会打印提示，控制线程仍可发送停车指令。

- `timestamp`、`unix_ns`、`elapsed_s`、`seq` 记录写入开始时间、系统时间纳秒、启动后秒数和本次进程内的连续尝试序号。
- `port`、`state`、`frame_hex` 记录串口、发送原因和完整 11 字节目标帧。速度列按实际编码解码。
- `bytes_written`、`write_ms`、`result`、`error` 记录串口返回字节数、写入耗时、成功或错误及异常详情。异常时若无法确定字节数，该列留空。
- `feedback_vx_mps`、`feedback_wz_radps`、`feedback_age_s` 为发送前最近一次有效反馈的速度与帧龄。写入成功只表示串口写操作成功，不能确认 STM32 已执行。请对照后续轮速与探索运动日志。
