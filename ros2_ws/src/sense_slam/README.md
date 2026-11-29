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
QoS，并按设备安装的 `rtabmap_ros` 版本确定正确选项。启动文件使用 `sync_queue_size`
配置近似时间同步队列。

## 实车调试

底盘驱动当前会积分轮速计反馈生成轮速计位姿。EKF 配置只使用轮速计的 `linear.x` 和
`angular.z`，以及 RGB-D 视觉里程计的平面位姿和 IMU 的 `angular_velocity.z`。

`chassis_driver.yaml` 中的 `imu_angular_velocity_variance_rad2ps2` 已设置一个初始值，
使陀螺仪数据不会被标记为不可用。应在小车静止时测量陀螺仪噪声并调整该值。逆时针转动
小车，确认 IMU 坐标变换和角速度符号符合 ROS REP-103，即逆时针角速度为正。相机相对
底盘的外参目前是临时值，应替换为实测值。IMU 协方差或相机外参不准确都会使融合轨迹和
地图变形。

检查输入话题和 TF：

```bash
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /wheel/odom
ros2 topic hz /imu/data_raw
ros2 topic hz /visual/odom
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map odom
```

RTAB-Map 会把建图会话和传感器数据保存到数据库。后续导航前需将最终占据栅格导出，供
地图服务器加载。
