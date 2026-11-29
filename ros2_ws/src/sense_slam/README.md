# sense_slam

SENSE 小车的 RGB-D 视觉里程计、轮速计与 IMU 融合，以及 RTAB-Map 建图启动包。

## 数据流

```text
Astra 彩色图 + 对齐深度图 + CameraInfo -> RGB-D 视觉里程计 --+
                                                               |
STM32 轮速计 -> /wheel/odom ----------------------------------+-> EKF
STM32 IMU 陀螺仪 Z 轴 -> /imu/data_raw ------------------------+   |
                                                                   +-> /odometry/filtered -> RTAB-Map
Astra RGB-D ---------------------------------------------------------------> RTAB-Map
```

EKF 是 `odom -> base_link` 的唯一发布者。RTAB-Map 发布 `map -> odom`，
`robot_state_publisher` 发布传感器固定 TF。底盘驱动积分得到的轮速计位姿不参与融合；
EKF 只使用轮速计前向速度和角速度，避免重复积分同一组编码器数据。平面机器人使用
IMU Z 轴陀螺仪角速度估计航向。完成加速度计偏置、协方差、轴向和重力补偿标定前，
暂不融合加速度数据。

## 安装依赖

在 Ubuntu 22.04 / ROS 2 Humble 上安装：

```bash
sudo apt update
sudo apt install -y ros-humble-robot-localization ros-humble-rtabmap-ros
```

按照相机驱动和底盘驱动 README 安装其余依赖，然后构建工作区：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to sense_slam
source install/setup.bash
```

## 启动

启动文件会运行机器人描述、Astra 相机驱动、底盘驱动、EKF、RGB-D 视觉里程计和
RTAB-Map：

```bash
ros2 launch sense_slam sense_slam.launch.py
```

可覆盖串口路径、相机安装外参和数据库位置：

```bash
ros2 launch sense_slam sense_slam.launch.py \
  port:=/dev/ttyUSB0 \
  camera_x:=0.10 camera_y:=0.00 camera_z:=0.24 \
  database_path:=/home/robot/project/SENSE/sense_slam.db
```

默认数据库为项目根目录下的 `sense_slam.db`。启动文件会从已安装的 ROS 包路径定位
SENSE 项目根目录；也可通过 `SENSE_PROJECT_ROOT` 环境变量指定项目根目录。数据库和
SQLite 临时文件已加入仓库 `.gitignore`。每张独立地图建议使用单独的数据库路径。

该启动文件已包含相机、底盘和机器人描述，不要再单独启动这些 launch 文件。启动后
先让小车保持静止，再在光线充足、纹理较丰富的区域低速绕行，确认视觉跟踪和 TF 正常
后再正式建图。

## 话题与坐标系

| 话题 / TF | 来源 | 用途 |
|---|---|---|
| `/camera/color/image_raw` | Astra 驱动 | 视觉里程计和回环检测 |
| `/camera/depth/image_raw` | Astra 驱动 | RGB-D 里程计和占据栅格 |
| `/camera/color/camera_info` | Astra 驱动 | RGB-D 投影内参 |
| `/wheel/odom` | 底盘驱动 | EKF 前向速度和角速度输入 |
| `/imu/data_raw` | 底盘驱动 | EKF 航向角速度输入 |
| `/visual/odom` | RTAB-Map RGB-D 里程计 | EKF 平面位姿输入 |
| `/odometry/filtered` | `robot_localization` | 融合里程计及 `odom -> base_link` TF |
| `/map` | RTAB-Map | 二维占据地图 |
| `map -> odom` | RTAB-Map | 经回环修正的全局变换 |

RGB-D 里程计和 EKF 使用同一个 `odom` 局部坐标系。RGB-D 里程计关闭 TF 发布，确保
`odom -> base_link` 只有 EKF 一个发布者。

Astra 图像和 CameraInfo 使用 ROS 2 `SensorDataQoS`（Best Effort）发布。`rgbd_odometry`
和 RTAB-Map 的图像订阅必须使用兼容的 Reliability QoS，否则节点虽能发现话题但收不到
消息。`sense_slam.launch.py` 设置了 `qos` 和 `qos_camera_info`；计算板实测显示将其设为
`1` 后仍出现 Reliability 不兼容警告，因此应通过 `ros2 topic info -v` 核对运行时端点
QoS，并按设备安装的 `rtabmap_ros` 版本确定正确选项。Best Effort 发布者不能匹配要求
Reliable 的订阅者。确认 `/camera/color/image_raw`、`/camera/depth/image_raw` 和
`/camera/color/camera_info` 上每个 RTAB-Map 订阅端点都与发布端可靠性兼容后，才算通过
图像通信检查。启动文件使用 `sync_queue_size` 配置近似时间同步队列。

## 实车调试

底盘驱动当前会积分轮速计反馈生成轮速计位姿。EKF 配置只使用轮速计的 `linear.x` 和
`angular.z`，以及 RGB-D 视觉里程计的平面位姿和 IMU 的 `angular_velocity.z`。

`chassis_driver.yaml` 中的 `imu_angular_velocity_variance_rad2ps2` 已设置一个初始值，
使陀螺仪数据不会被标记为不可用。应在小车静止时测量陀螺仪噪声并调整该值。逆时针转动
小车，确认 IMU 坐标变换和角速度符号符合 ROS REP-103，即逆时针角速度为正。相机相对
底盘的外参目前是临时值，应替换为实测值。IMU 协方差或相机外参不准确都会使融合轨迹和
地图变形。

## 完整通信验证

以下命令面向 Ubuntu 22.04 / ROS 2 Humble。在终端 A 启动整套节点：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py
```

保持终端 A 运行，在终端 B 加载同一个 ROS 环境。若使用多个终端或多台主机，确认它们
使用相同的 `ROS_DOMAIN_ID`，并且没有被不同的 DDS 网络配置隔离：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
```

### 1. 节点和话题是否存在

节点列表应包含相机、底盘、EKF、视觉里程计、RTAB-Map 和机器人状态发布器：

```bash
ros2 node list
ros2 node info /astra_camera_node
ros2 node info /chassis_driver
ros2 node info /ekf_filter_node
ros2 node info /rgbd_odometry
ros2 node info /rtabmap
ros2 node info /robot_state_publisher
```

查看实际发现的话题及类型。关键类型应分别为 `Image`、`CameraInfo`、`Odometry`、
`Imu`、`OccupancyGrid`：

```bash
ros2 topic list -t
ros2 topic type /camera/color/image_raw
ros2 topic type /camera/depth/image_raw
ros2 topic type /camera/color/camera_info
ros2 topic type /wheel/odom
ros2 topic type /imu/data_raw
ros2 topic type /visual/odom
ros2 topic type /odometry/filtered
ros2 topic type /map
```

### 2. 检查端点 QoS

逐一查看图像、CameraInfo、里程计和 IMU 的发布端与订阅端 QoS：

```bash
ros2 topic info -v /camera/color/image_raw
ros2 topic info -v /camera/depth/image_raw
ros2 topic info -v /camera/color/camera_info
ros2 topic info -v /wheel/odom
ros2 topic info -v /imu/data_raw
ros2 topic info -v /visual/odom
ros2 topic info -v /odometry/filtered
```

在相机三个话题的详细输出中，确认 RTAB-Map 和 `rgbd_odometry` 的订阅端都能与
Best Effort 发布端匹配，并确认订阅者数量大于零。若看到 reliability 不兼容警告，
按已安装 `rtabmap_ros` 版本支持的参数枚举调整 launch 中 `qos` 和
`qos_camera_info`，重启后再次运行 `ros2 topic info -v`。只检查话题名或节点列表
不足以证明消息已传递。

也可查看节点实际加载的 QoS 参数（如果当前版本公开这些参数）：

```bash
ros2 param get /rgbd_odometry qos
ros2 param get /rgbd_odometry qos_camera_info
ros2 param get /rtabmap qos
ros2 param get /rtabmap qos_camera_info
```

### 3. 检查消息是否持续到达

分别运行以下命令观察频率。图像和传感器频率应持续大于零；`/visual/odom` 和
`/odometry/filtered` 有持续输出，才说明里程计链路正在工作：

```bash
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /camera/color/camera_info
ros2 topic hz /wheel/odom
ros2 topic hz /imu/data_raw
ros2 topic hz /visual/odom
ros2 topic hz /odometry/filtered
```

`ros2 topic hz` 会持续运行；每条命令在单独终端执行，或观察一段时间后按 `Ctrl+C`。
检查消息字段、frame ID、时间戳和 CameraInfo 标定值：

```bash
ros2 topic echo --once /camera/color/image_raw --field header
ros2 topic echo --once /camera/depth/image_raw --field header
ros2 topic echo --once /camera/color/camera_info
ros2 topic echo --once /wheel/odom
ros2 topic echo --once /imu/data_raw
ros2 topic echo --once /visual/odom
ros2 topic echo --once /odometry/filtered
```

相机标定信息中的 `k[0]` 应为非零焦距；图像 `frame_id` 应与机器人描述里的相机光学坐标系
一致。底盘里程计应为 `header.frame_id: odom`、`child_frame_id: base_link`；IMU 应使用
`imu_link`。不要对 Image 直接执行完整 `echo`，图像数据会产生大量终端输出。

地图通常在收到有效 RGB-D 和里程计数据后才更新。活动建图时可检查地图话题是否有发布者，
并取一条消息查看地图元信息：

```bash
ros2 topic info -v /map
ros2 topic echo --once /map --field info
```

### 4. 检查 TF 树

下面每条 `tf2_echo` 命令都会持续输出，确认变换可查到后按 `Ctrl+C`：

```bash
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
ros2 run tf2_ros tf2_echo base_link imu_link
```

还可生成 TF 树 PDF 报告（在当前目录生成 `frames.pdf`）：

```bash
ros2 run tf2_tools view_frames
```

预期 `odom -> base_link` 由 EKF 提供，`map -> odom` 由 RTAB-Map 提供，固定传感器变换由
`robot_state_publisher` 提供。若 TF 缺失，先检查对应节点、frame ID 和 `ros2 topic echo`
中的消息头；不要同时启动另一份底盘或机器人描述 launch，以免产生重复 TF 发布者。

### 5. 最小实车验收顺序

1. 静止启动后确认相机、轮速计和 IMU 话题持续有数据，CameraInfo 已标定，TF 查询成功。
2. 确认 `/visual/odom` 和 `/odometry/filtered` 持续更新；原地转向时航向变化方向应符合
   ROS REP-103（逆时针为正）。
3. 在有纹理、光线充足的区域低速移动，确认 `/map` 开始发布或更新，RTAB-Map 日志中没有
   QoS、同步或 TF 错误。
4. 停止节点后确认数据库文件已生成；重新启动时使用新数据库路径进行独立建图会话。

若 `/visual/odom` 没有数据，优先检查相机端点 QoS、RGB/深度图频率、CameraInfo 内参、
相机 frame 的 TF 和同步警告。若视觉里程计正常但 `/odometry/filtered` 不更新，检查
`/wheel/odom`、`/imu/data_raw`、EKF 日志及 EKF 参数。若滤波里程计正常但没有地图，检查
RTAB-Map 是否收到图像与 `/odometry/filtered`，以及 `map -> odom` 所需 TF。

RTAB-Map 会把建图会话和传感器数据保存到数据库。后续导航前需将最终占据栅格导出，供
地图服务器加载。
