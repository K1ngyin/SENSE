# sense_slam

## 1. 节点介绍

`sense_slam` 启动相机、底盘、固定坐标变换、robot_localization EKF 和 RTAB-Map。RViz2 单独启动，启动命令见第 4 节。

```text
/wheel/odom_raw (vx) + /imu/data_raw (wz) -> EKF -> /odometry/filtered
RGB-D + odom-to-base_link TF from EKF -> RTAB-Map -> /map
```

SLAM 和运动测试共用 [EKF 配置](config/ekf.yaml)，只融合 `/wheel/odom_raw` 的前进速度 `vx` 和已校准的 `/imu/data_raw` Z 轴角速度 `wz`。正式 EKF 发布 `/odometry/filtered` 与 `odom -> base_link` TF。默认建图时，RTAB-Map 通过 EKF 发布的 `odom -> base_link` TF 获取图像时刻的位姿并放置深度观测，生成二维占据栅格，`map -> odom` 使用恒等静态变换。视觉特征提取、回环和位姿图优化在默认建图时关闭，里程计误差会随行驶累积。

显式指定 `localization:=true` 会启用 RTAB-Map 的视觉定位，需要提供包含视觉特征的旧地图数据库。这种模式下，视觉定位结果通过 `map -> odom` 对齐到旧地图，正式 EKF 仍只融合轮速和 IMU。

固定坐标系由 `robot_state_publisher` 发布：

```text
map -> odom -> base_link
                    ├── imu_link
                    └── camera_link -> camera_color_optical_frame -> camera_depth_optical_frame
```

相机临时默认位姿为 `camera_x/y/roll/pitch/yaw=0`、`camera_z=0.10` 米（10 cm）。安装后请测量外参，并在启动时传入实测值。

两个 RViz 配置都用橙线显示底盘驱动的 `/wheel/odom`。默认用 IMU 积分航向，`odom_yaw_source:=wheel` 可将橙线切换为纯轮式积分。SLAM 的蓝线显示与建图所用 TF 来自同一个 EKF 的 `/odometry/filtered`，运动测试的蓝线显示 `/chassis_test/imu_odom`。SLAM 同时保留后者作为对照话题。

## 2. 环境构建

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to sense_slam
source install/setup.bash
```

## 3. 环境加载与启动节点

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py
```

## 4. 环境加载与一键 RViz2 启动

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/sense_slam.rviz"
```

## 5. 轮式里程计和 IMU 动作测试

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/wheel_imu_test.rviz"
```

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam wheel_imu_test.launch.py move:=true use_rviz:=false
```

## 6. 录制 SLAM 基线 rosbag

在小车的终端 A 按第 3 节启动 `sense_slam`，并使用实车的相机安装外参。等 RGB-D、轮速、IMU 和 EKF 开始发布后，在终端 B 执行下面的命令。每次录制会在 `/home/ucas/project/SENSE/rosbag` 下创建一个带时间戳的子目录。

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

bag_root=/home/ucas/project/SENSE/rosbag
mkdir -p "$bag_root"
df -h "$bag_root"
bag_dir="$bag_root/slam_baseline_$(date +%Y%m%d_%H%M%S)"
printf '录制目录 %s\n' "$bag_dir"

ros2 bag record -o "$bag_dir" \
  /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_raw /camera/depth/camera_info \
  /wheel/odom_raw /imu/data_raw \
  /tf_static /tf /odometry/filtered /wheel/odom
```

看到录包器已订阅这些话题后再动车。起步前静止几秒，走一段有直线和转弯的路线，最后回到地面标记的起点并尽量对准原朝向。停车后再录几秒，在终端 B 按 `Ctrl+C` 正常结束录制。建议先录约 10 秒确认写盘和话题正常。默认 640×480 双路图像在 30 Hz 满帧时，原始图像数据约 2.8 GB/分钟。

在终端 B 检查录包时长、体积和各话题的 `Count`。两路图像、两路 `CameraInfo`、原始轮速 `/wheel/odom_raw`、IMU 和基线里程计都应有消息，并确认 `/tf_static` 和 `/tf` 已录到。换终端后，将 `$bag_dir` 换成上面打印的完整目录。

```bash
ros2 bag info "$bag_dir"
du -sh "$bag_dir"
```

如需检查回放，先停止终端 A 的实车启动，再在终端 B 执行以下命令。使用录包时间的节点应设置 `use_sim_time:=true`。

```bash
ros2 bag play "$bag_dir" --clock
```

`/odometry/filtered`、`/tf` 和 `/wheel/odom` 用于保留当前融合轨迹和底盘对照轨迹。后续重新运行 EKF 或建图做对比时，使用 `ros2 bag play --topics` 选择原始传感器话题和 `/tf_static`，由实验中的节点重新发布动态 TF 和融合里程计。
