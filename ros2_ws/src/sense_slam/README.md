# sense_slam

## 1. 节点介绍

`sense_slam` 启动相机、底盘、固定坐标变换、robot_localization EKF、RTAB-Map RGB-D 视觉里程计和 RTAB-Map 建图/定位节点。RViz2 单独启动，启动命令见第 4 节。

数据流如下：

```text
/camera/color/image_raw ─┐
/camera/depth/image_raw ──┼─> rgbd_odometry ─> /visual/odom ─> quality gate ─┐
/camera/color/camera_info┘                                                   │
/wheel/odom ─────────────────────────────────────────────────────────────────┼─> EKF ─> /odometry/filtered
/imu/data_raw (角速度 Z) ────────────────────────────────────────────────────┘                  │
                                                                                v
RGB-D + /odometry/filtered ───────────────────────────────────────────────> RTAB-Map
                                                                                │
                                                           地图话题 + map -> odom TF
```

EKF 配置在 `config/ekf.yaml`：轮速计提供前向速度和角速度，质量门控节点只在 RTAB-Map 报告未丢失、内点不少于 20 且平面位姿协方差有效时，才将 `/visual/odom` 转发为 `/visual/odom_valid`。EKF 使用该话题的平面位置与航向，并使用 IMU 的 Z 轴角速度。跟踪失效或内点不足时，视觉测量会被丢弃，EKF 暂时依靠轮速计和 IMU 预测。EKF 发布融合里程计 `/odometry/filtered` 和 `odom -> base_link` TF；RTAB-Map 使用 RGB-D 与融合里程计建图，并发布 `map -> odom` TF。IMU 不直接作为 RTAB-Map 的传感器输入。

固定坐标系由 `robot_state_publisher` 发布：

```text
map -> odom -> base_link
                    ├── imu_link
                    └── camera_link -> camera_color_optical_frame -> camera_depth_optical_frame
```

相机临时默认位姿为 `camera_x/y/roll/pitch/yaw=0`、`camera_z=0.10` 米（10 cm）。安装后请测量外参，并在启动时传入实测值。

## 2. 环境构建

项目使用 ROS 2 Humble，目标环境为 Ubuntu 22.04 或小车计算板。相机驱动还需要按 [`astra_camera_driver` 文档](../astra_camera_driver/README.md)安装 OpenNI2 SDK 和系统依赖，并确保当前用户有相机及底盘串口访问权限。

从 SENSE 项目根目录执行以下命令安装依赖并构建 `sense_slam` 及其工作区依赖：

首次使用 rosdep 时，先运行 `sudo rosdep init`，再以普通用户运行 `rosdep update`；若已初始化，只需运行 `rosdep update`。

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to sense_slam
source install/setup.bash
```

## 3. 环境加载与启动节点

每次在新终端启动节点时，都可复制对应的完整命令块。默认启动建图会启动相机、底盘、固定 TF、EKF、RGB-D 视觉里程计和 RTAB-Map：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py
```

底盘串口默认自动选择唯一的 `/dev/serial/by-id/*`、`/dev/ttyUSB*` 或 `/dev/ttyACM*` 设备。若检测到多个串口，启动日志会列出候选项并要求显式指定；例如：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py port:=/dev/ttyUSB0
```

默认参数如下：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `port` | `auto` | 自动选择唯一的底盘串口设备；多设备时请传入实际路径 |
| `camera_params_file` | `astra_camera_driver/config/astra_camera.yaml` | Astra 相机参数文件 |
| `database_path` | `maps/<启动时间戳>/sense_slam_<启动时间戳>.db` | RTAB-Map 数据库；指定已有数据库可继续在该地图上建图 |
| `localization` | `false` | `true` 时在已有地图上纯定位，不添加地图节点 |
| `camera_x`, `camera_y`, `camera_z` | `0.0`, `0.0`, `0.10` | 相机相对 `base_link` 的位置，单位米 |
| `camera_roll`, `camera_pitch`, `camera_yaw` | `0.0` | 相机相对 `base_link` 的姿态，单位弧度 |

每次启动都会在项目根目录 `maps/年月日_时分秒_微秒/` 下新建本次运行文件夹，包含 `logs/` 节点日志目录和地图数据库。省略 `database_path` 时，数据库为同目录下的 `sense_slam_年月日_时分秒_微秒.db`，从空地图开始。`maps/` 整体已加入 Git 忽略规则。

若要继续已有地图的建图，请传入那个数据库的完整路径，并保持 `localization:=false`。本次节点日志仍写入新建的运行文件夹，数据库继续写入指定的原数据库：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py \
  database_path:=$HOME/project/SENSE/maps/20261202_153000_000000/sense_slam_20261202_153000_000000.db \
  port:=/dev/ttyUSB0
```

继续建图时，启动参数会把数据库已有地图节点载入工作内存。还可以按实测情况覆盖相机外参，例如：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py \
  port:=/dev/ttyUSB0 \
  camera_x:=0.10 camera_y:=0.0 camera_z:=0.25 \
  camera_roll:=0.0 camera_pitch:=0.0 camera_yaw:=0.0
```

按 `Ctrl+C` 停止节点。再次启动时省略数据库参数会新建一张地图；指定原数据库路径则继续使用该地图。

## 4. 环境加载与一键 RViz2 启动

本节用于查看 SLAM 地图。只排查轮式里程计和 IMU 时，请使用[第 7 节的测试启动方式和 RViz2 配置](#7-轮式里程计和-imu-动作测试)。

先在另一终端启动第 3 节的 SLAM 节点并保持运行。若系统尚未安装 RViz2，先安装：

```bash
sudo apt install ros-humble-rviz2
```

然后在新的终端中复制并运行以下整段命令，即可加载 ROS 环境、工作区和项目预设配置启动 RViz2：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/sense_slam.rviz"
```

预设将 **Fixed Frame** 设为 `map`，并加载 `/map` OccupancyGrid、RTAB-Map **MapCloud** 点云、TF 和机器人模型；RGB 与深度图显示项也已预置，可在 RViz2 左侧 **Displays** 面板启用。点云使用 `/rtabmap/mapData` 增量更新。若提示插件不可用，请确认已按第 2 节安装依赖，其中包括 `rtabmap_rviz_plugins`。

若 RViz2 在本机而传感器节点在远程计算板运行，两端需要使用兼容的 ROS 2 环境、相同的 `ROS_DOMAIN_ID` 和可互通的网络发现配置。也可以通过 VNC 连接计算板桌面并在计算板上运行 RViz2。

## 5. 检查节点和话题

在新的终端复制以下命令，加载环境后检查节点、话题、传感器频率、融合里程计和 TF：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 node list
ros2 topic list -t
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /visual/odom_valid
ros2 topic echo /rgbd_odometry/odom_info --once
ros2 topic echo /odometry/filtered --once
ros2 run tf2_ros tf2_echo map base_link
```

主要数据话题：

| 话题 | 类型 | 来源/用途 |
|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | Astra RGB 图像 |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | Astra 深度图像 |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | RGB 相机内参，供视觉里程计和 RTAB-Map 使用 |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | 底盘轮速计原始里程计 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 底盘 IMU 原始数据 |
| `/visual/odom` | `nav_msgs/msg/Odometry` | RTAB-Map 原始 RGB-D 视觉里程计 |
| `/visual/odom_valid` | `nav_msgs/msg/Odometry` | 质量门控后的视觉里程计，输入 EKF |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF 融合里程计，输入 RTAB-Map |
| `/map` 等 RTAB-Map 地图话题 | 以 `ros2 topic list -t` 为准 | 占据栅格和点云地图，具体名称依 RTAB-Map 版本与配置而定 |

若地图没有更新，先确认相机图像和 `/odometry/filtered` 正常发布，再检查 SLAM 终端中的 TF、同步和传感器错误。

## 6. 定位

使用已有地图定位前，先停止其他建图或定位实例，并确认数据库文件存在。将下面路径替换为实际数据库路径；相机参数应与建图时一致：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py \
  localization:=true \
  database_path:=$HOME/project/SENSE/maps/20261202_153000_000000/sense_slam_20261202_153000_000000.db
```

`localization:=true` 会设置 `Mem/IncrementalMemory=false`，并将数据库地图载入工作内存；此模式只在已有地图中定位，不会添加地图节点。定位需要有效数据库、正常的相机和里程计输入，以及与建图时一致的相机安装位姿。定位期间，可按第 4 节的命令在另一终端启动 RViz2。

若定位稳定后要在当前地图上继续扩图，可在另一终端调用 RTAB-Map 模式切换服务：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /rtabmap/set_mode_mapping std_srvs/srv/Empty "{}"
```

RTAB-Map 会切换到建图模式，并尝试通过回环检测与已有地图关联。需要切回纯定位模式时运行：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /rtabmap/set_mode_localization std_srvs/srv/Empty "{}"
```

查看当前模式：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 param get /rtabmap Mem/IncrementalMemory
```

## 7. 轮式里程计和 IMU 动作测试

测试使用底盘驱动和专用 EKF，在 `odom` 坐标系中对比轮式里程计与 IMU 航向。先停止正在运行的 SLAM 或底盘驱动，避免两个节点同时使用串口。把车切到 APP 或 PS2 遥控模式，在平坦空地标出起点和两条垂直方向线。

### 7.1 计算板有图形桌面

下列命令启动底盘、专用 EKF、预设动作和对应的 RViz2。`use_rviz` 默认为 `true`，因此这时无需另开 RViz2。

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select chassis_driver robot_description sense_slam
source install/setup.bash
ros2 launch sense_slam wheel_imu_test.launch.py move:=true
```

需要指定串口时加 `port:=/dev/ttyUSB0`。想先静止检查两条轨迹是否有数据，可省略 `move:=true`。此时 RViz2 照常启动，预设动作保持关闭。结束观测后按 `Ctrl+C`，再用 `move:=true` 重新启动动作测试。

### 7.2 计算板无图形桌面，或单独打开 RViz2

先在有图形桌面的电脑上加载测试专用的 `wheel_imu_test.rviz`。该电脑也需要构建同一项目的工作区。分两台设备运行时，两端需要使用相同的 `ROS_DOMAIN_ID`，且 ROS 2 节点能通过网络互相发现。

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/wheel_imu_test.rviz"
```

然后在小车计算板上启动动作测试。如果测试节点已经在运行，可跳过这一步。

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam wheel_imu_test.launch.py move:=true use_rviz:=false
```

### 7.3 动作顺序和 RViz2 判读

收到轮速、IMU 和 EKF 的反馈，并连上底盘命令订阅后，小车静止等待 8 秒。随后执行 **前进 → 后退 → 前进左转 → 沿新方向前进 → 后退 → 前进右转**，每段动作后停 2 秒。直行段以 `0.10 m/s` 运行 3 秒，转弯段同时给 `0.10 m/s` 的前进速度和 `±0.30 rad/s` 的角速度，持续约 5.24 秒。约 30 cm 的直行距离和 90° 的转角是按指令计算的目标，实际距离和转角以地面标记为准。测试只跑一轮，结束后 RViz2 保持打开。反馈中断时会停车并取消剩余动作，按 `Ctrl+C` 可退出测试。

| RViz2 显示项 | 话题 | 比较内容 |
|---|---|---|
| 橙色箭头 `Wheel odometry (orange)` | `/wheel/odom` | 轮编码器积分得到的位置和朝向 |
| 蓝色箭头 `IMU heading with wheel speed (blue)` 和车模 | `/chassis_test/imu_odom` | 轮速计提供前进速度，IMU Z 轴角速度提供航向 |

**Fixed Frame** 应显示为 `odom`，网格间距为 10 cm。左转时从上方看，两组箭头都应逆时针转向。先比较两组箭头的转向和角度，再和实车朝向核对，最后看转弯后的前进轨迹。箭头重合时可以临时关闭其中一个显示项。若没有箭头，在已加载环境的终端分别检查 `ros2 topic hz /wheel/odom` 和 `ros2 topic hz /chassis_test/imu_odom`。

### 7.4 已发动作指令，但小车没有动

测试根据底盘反馈确认动作是否发生。直行段结束时，轮速反馈的前向速度绝对值峰值低于 `0.02 m/s` 会停止测试。转弯段用轮速和 IMU 的 Z 轴角速度检查，两路绝对值峰值都低于 `0.05 rad/s` 时停止。停止时会发零速，并打印底盘上报的电池电压。

先看主控 OLED 最后一行，核对模式、使能和电压。L150 手册要求从 `APP` 或 `PS2` 模式接收 ROS 控制，且电机使能开关为 `ON`。手册给出的低压报警阈值为 `10.2 V`，低于 `10.0 V` 会触发停机保护。OLED 电压也很低时，检查小车电池、供电开关和电池插头。若 OLED 电压正常而 ROS 的读数相差很大，记下两边的实际电压，核对固件反馈字段，再判断是供电问题还是电压上报问题。 [L150 手册第 4–5、24–26 页](<../../../doc/L150-C30D SE避障巡线雷达小车用户手册_2026.10.29.pdf>)

在另一个已加载环境的终端，查看正在运行的底盘诊断和电池上报。

```bash
ros2 topic echo /diagnostics --filter 'any(s.name == "chassis_driver/serial_feedback" for s in m.status)' --once
ros2 topic echo /battery_state --field voltage --once
```

需要区分电机端和串口控制端时，观察动作期间 OLED 上 `A`、`B` 电机的目标速度和实际速度。目标速度始终为零，先查控制模式和底盘是否采纳了 ROS 指令。目标速度已有变化但实际速度为零，先查电机使能、供电和接线。

如果原厂 APP 能让小车运动，验证串口控制前先断开手机的蓝牙遥控，并确认计算板接在主控的 `UART3` ROS 通信口。驱动首次成功向串口写入非零速度后，会打印 `First nonzero command written` 和原始字节。预设前进速度 `0.10 m/s` 对应 `7b 00 00 00 64 00 00 00 00 1f 7d`。`/diagnostics` 中的 `nonzero_command_frame_sent_count` 和 `last_nonzero_command_frame_hex` 在停车后仍可查询。这些字段记录主机串口写入结果，STM32 是否采纳指令仍需看 OLED 的目标速度。

### 7.5 直行正常，转弯异常

先核对 OLED 第二行的 `CAR`。阿克曼车型 `Akm` 通过前轮转向和后轮驱动走弧线，车身静止时无法原地自转。测试默认采用前进转弯，适用于阿克曼底盘。确认底盘支持原地自转时，可用 `turn_in_place:=true` 对比纯角速度命令。

使用 `turn_only:=true` 可以先向前右转、停顿，再向前左转，每次发 `0.10 m/s` 和 `±0.30 rad/s` 约 5.24 秒。这样可以区分右转方向单独失效和长序列末尾才失效。留出弧线行驶空间并标记起始朝向。右转段没有检测到转动时，测试会停车并取消剩余动作。 [L150 手册第 4、7–8、15 页](<../../../doc/L150-C30D SE避障巡线雷达小车用户手册_2026.10.29.pdf>)

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select chassis_driver sense_slam
source install/setup.bash
ros2 launch sense_slam wheel_imu_test.launch.py move:=true turn_only:=true use_rviz:=false
```

每段结束时查找 `turn right feedback` 或 `turn left feedback`。日志分别列出轮速计和 IMU 积分转角、角速度峰值，以及该段最低的上报电压。左转预期为正，右转预期为负。两组角度应和地面标记比较。底盘上报电压和 OLED 读数有差异时，以 OLED 或实测电压核对转弯期间是否掉压。
