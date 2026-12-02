# sense_slam

SENSE 小车的 RGB-D SLAM 启动包。启动文件会一起拉起相机、底盘、机器人固定 TF、robot_localization EKF、RTAB-Map RGB-D 视觉里程计和 RTAB-Map 建图/定位节点。

## 数据流与坐标系

```text
/camera/color/image_raw ─┐
/camera/depth/image_raw ──┼─> rgbd_odometry ─> /visual/odom ─┐
/camera/color/camera_info┘                                  │
/wheel/odom ────────────────────────────────────────────────┼─> EKF ─> /odometry/filtered
/imu/data_raw (角速度 Z) ───────────────────────────────────┘                  │
                                                                                v
RGB-D + /odometry/filtered ───────────────────────────────────────────────> RTAB-Map
                                                                                │
                                                           地图话题 + map -> odom TF
```

EKF 配置在 `config/ekf.yaml`：轮速计提供前向速度和角速度，RGB-D 视觉里程计提供平面位置与航向，IMU 提供 Z 轴角速度。EKF 发布融合里程计 `/odometry/filtered` 和 `odom -> base_link` TF；RTAB-Map 使用 RGB-D 与融合里程计进行建图，并发布 `map -> odom` TF。IMU 没有直接作为 RTAB-Map 的传感器输入。

固定坐标系由 `robot_state_publisher` 发布，关系大致如下：

```text
map -> odom -> base_link
                    ├── imu_link
                    └── camera_link -> camera_color_optical_frame -> camera_depth_optical_frame
```

相机安装位姿默认是临时值：`camera_x/y/roll/pitch/yaw=0`，`camera_z=0.10` 米（10 cm）。安装相机后，请测量外参并通过启动参数更新。

## 环境与构建

项目使用 ROS 2 Humble。请在 Ubuntu 22.04 / 小车计算板上，从 SENSE 项目根目录构建：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to sense_slam
source install/setup.bash
```

`--packages-up-to` 会同时构建工作区内 `sense_slam` 的依赖包。相机驱动还要求按照 [`astra_camera_driver`](../astra_camera_driver/README.md) 的说明安装 OpenNI2 SDK 和系统依赖，并确保当前用户有相机及底盘串口的访问权限。

每个新终端都要加载 ROS 环境和工作区：

```bash
source /opt/ros/humble/setup.bash
source ~/project/SENSE/ros2_ws/install/setup.bash
```

## 启动建图节点（默认模式）

建图节点会启动相机、底盘、机器人固定 TF、EKF、RGB-D 视觉里程计和 RTAB-Map；它不会自动启动 RViz。确认小车串口设备路径与启动参数相符，在第一个终端运行：

```bash
ros2 launch sense_slam sense_slam.launch.py
```

启动文件默认使用串口 `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C98180921-if00`，并为每次启动新建独立地图数据库，放在项目根目录的 `maps/` 文件夹中，文件名为 `sense_slam_年月日_时分秒_微秒.db`。因此每次默认启动都会从空地图开始；RViz2 显示当前运行中的新地图。`maps/` 已加入 Git 忽略规则。串口设备不同时可覆盖 `port`：

```bash
ros2 launch sense_slam sense_slam.launch.py port:=/dev/ttyUSB0
```

可选启动参数：

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `port` | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C98180921-if00` | STM32 底盘串口设备 |
| `camera_params_file` | `astra_camera_driver/config/astra_camera.yaml` | Astra 相机参数文件 |
| `database_path` | `maps/sense_slam_<启动时间戳>.db` | RTAB-Map 数据库；指定已有数据库可在该地图上继续建图 |
| `localization` | `false` | `true` 时从数据库加载已有地图并纯定位，不写入新地图节点 |
| `camera_x`, `camera_y`, `camera_z` | `0.0`, `0.0`, `0.10` | 相机相对 `base_link` 的位置，单位米 |
| `camera_roll`, `camera_pitch`, `camera_yaw` | `0.0` | 相机相对 `base_link` 的姿态，单位弧度 |

例如指定串口、独立数据库和相机安装位姿：

```bash
ros2 launch sense_slam sense_slam.launch.py \
  port:=/dev/ttyUSB0 \
  database_path:=/home/ucas/project/SENSE/maps/sense_slam_20261202_153000_000000.db \
  camera_x:=0.10 camera_y:=0.0 camera_z:=0.25 \
  camera_roll:=0.0 camera_pitch:=0.0 camera_yaw:=0.0
```

停止建图请在第一个终端按 `Ctrl+C`。数据库会保存 RTAB-Map 会话。下一次启动时省略 `database_path` 会新建地图；若要从已有地图继续建图，请显式指定对应数据库文件，并保持 `localization:=false`（默认值）。建图模式会将已有地图节点载入工作内存，以便在该数据库上继续建图。

## 在已有地图上定位

先停止其他建图/定位实例，并确认建图时使用的数据库文件存在。使用同一数据库、相机参数和安装位姿启动纯定位模式：

```bash
ros2 launch sense_slam sense_slam.launch.py \
  localization:=true \
  database_path:=/home/ucas/project/SENSE/maps/sense_slam_20261202_153000_000000.db
```

`localization:=true` 会设置 `Mem/IncrementalMemory=false` 并将数据库中的地图节点载入工作内存，因此机器人只在已有地图中定位，不会向数据库添加新地图节点。RViz 仍在单独终端启动，命令见下方。定位需要有效的已有数据库、可用的相机/里程计输入，以及与建图时一致的相机安装位姿。

确认小车在旧地图中定位稳定后，如果希望后续行驶也继续扩图，不要重启节点；另开终端调用 RTAB-Map 的模式切换服务：

```bash
ros2 service call /rtabmap/set_mode_mapping std_srvs/srv/Empty "{}"
```

RTAB-Map 会开始创建新的建图 session，并尝试通过回环检测与已有地图关联。需要回到纯定位模式时调用：

```bash
ros2 service call /rtabmap/set_mode_localization std_srvs/srv/Empty "{}"
```

可用以下命令检查当前模式和 `map` 坐标系下的位姿：

```bash
ros2 param get /rtabmap Mem/IncrementalMemory
ros2 run tf2_ros tf2_echo map base_link
```

## 检查节点和话题

另开一个已加载工作区环境的终端：

```bash
ros2 node list
ros2 topic list -t
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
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
| `/visual/odom` | `nav_msgs/msg/Odometry` | RTAB-Map RGB-D 视觉里程计 |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF 融合里程计，输入 RTAB-Map |
| `/map` 等 RTAB-Map 地图话题 | 以 `ros2 topic list -t` 为准 | 占据栅格/点云地图，具体名称依 RTAB-Map 版本与配置而定 |

若没有地图更新，先确认相机图像和 `/odometry/filtered` 正常发布，并检查启动终端的 TF、同步和传感器错误。

## 单独启动 RViz2

先保持建图节点运行，再打开第二个终端并加载环境。若尚未安装 RViz2：

```bash
sudo apt install ros-humble-rviz2
```

单独启动 RViz2 并加载项目预设配置：

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/sense_slam.rviz"
```

配置默认将 **Fixed Frame** 设为 `map`，并加载 `/map` OccupancyGrid、RTAB-Map **MapCloud** 点云、TF 和机器人模型。点云通过 `/rtabmap/mapData` 增量生成；RGB 与深度图显示项也已预置，可在左侧 **Displays** 面板中按需启用。构建前运行上文的 `rosdep install`，以安装 `rtabmap_rviz_plugins`。若 RViz 报告显示插件、`map` 坐标系或地图话题不可用，先确认依赖已安装、建图节点已运行并收到 RGB-D 与里程计数据；可用 `ros2 topic list -t` 核对实际话题。

若 RViz2 在本机、传感器节点在远程计算板运行，请保证两端 ROS 2 发行版、`ROS_DOMAIN_ID`、网络发现配置一致，并能互相发现节点。项目流程使用 VNC 连接计算板桌面时，也可以直接在计算板图形桌面启动 RViz2。
