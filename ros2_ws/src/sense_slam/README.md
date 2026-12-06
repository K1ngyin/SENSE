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
