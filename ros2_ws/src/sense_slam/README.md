# sense_slam

SENSE 小车的 RGB-D SLAM 启动包。启动文件会一起拉起相机、底盘、机器人固定 TF、robot_localization EKF、RTAB-Map RGB-D 视觉里程计和 RTAB-Map 建图节点。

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

相机安装位姿默认是临时值：`camera_x/y/roll/pitch/yaw=0`，`camera_z=0.20` 米。安装相机后，请测量外参并通过启动参数更新。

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

## 启动建图

确认小车串口设备路径与启动参数相符，然后运行：

```bash
ros2 launch sense_slam sense_slam.launch.py
```

启动文件默认使用串口 `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C98180921-if00`，并将 RTAB-Map 数据库写入项目根目录 `sense_slam.db`。串口设备不同时可覆盖 `port`：

```bash
ros2 launch sense_slam sense_slam.launch.py port:=/dev/ttyUSB0
```

可选启动参数：

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `port` | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C98180921-if00` | STM32 底盘串口设备 |
| `camera_params_file` | `astra_camera_driver/config/astra_camera.yaml` | Astra 相机参数文件 |
| `database_path` | 项目根目录下的 `sense_slam.db` | RTAB-Map 数据库；指定其他路径可保留多份地图 |
| `camera_x`, `camera_y`, `camera_z` | `0.0`, `0.0`, `0.20` | 相机相对 `base_link` 的位置，单位米 |
| `camera_roll`, `camera_pitch`, `camera_yaw` | `0.0` | 相机相对 `base_link` 的姿态，单位弧度 |

例如指定串口、独立数据库和相机安装位姿：

```bash
ros2 launch sense_slam sense_slam.launch.py \
  port:=/dev/ttyUSB0 \
  database_path:=/home/ucas/maps/test_mapping.db \
  camera_x:=0.10 camera_y:=0.0 camera_z:=0.25 \
  camera_roll:=0.0 camera_pitch:=0.0 camera_yaw:=0.0
```

停止建图请在启动终端按 `Ctrl+C`。数据库会保存 RTAB-Map 会话；若要开始独立的新地图，请为 `database_path` 指定一个新文件名。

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

## RViz2 可视化

在建图节点保持运行时，另开终端并加载环境。若尚未安装 RViz2：

```bash
sudo apt install ros-humble-rviz2
```

启动 RViz2：

```bash
rviz2
```

在 RViz2 左下角点击 **Add**，添加以下显示项：

1. **Global Options → Fixed Frame** 设为 `map`。如果列表里没有 `map`，先确认 RTAB-Map 正常启动并已收到 RGB-D 和里程计数据。
2. **TF**：查看 `map -> odom -> base_link` 及相机、IMU 固定坐标系。
3. **RobotModel**：显示机器人模型；若没有自动加载模型，检查 `robot_state_publisher` 节点及 `/robot_description`。
4. **Map**：选择 RTAB-Map 发布的 `nav_msgs/msg/OccupancyGrid` 地图话题，通常为 `/map`。若未出现或没有数据，展开话题选择器并以 `ros2 topic list -t` 中实际类型为准。
5. **PointCloud2**（可选）：选择 RTAB-Map 发布的地图点云话题（常见名称为 `/rtabmap/cloud_map` 或 `/cloud_map`，以实际话题列表为准），调整 `Size (m)` 以便观察。
6. **Image**（可选）：选择 `/camera/color/image_raw` 查看 RGB 输入。深度图可通过 **Image** 显示 `/camera/depth/image_raw`；显示异常时检查图像编码和相机话题是否有数据。

若 RViz2 在本机、传感器节点在远程计算板运行，请保证两端 ROS 2 发行版、`ROS_DOMAIN_ID`、网络发现配置一致，并能互相发现节点。项目流程使用 VNC 连接计算板桌面时，也可以直接在计算板图形桌面启动 RViz2。
