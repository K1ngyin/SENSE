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

EKF 配置在 `config/ekf.yaml`：轮速计只提供前向速度，质量门控节点只在 RTAB-Map 报告未丢失、内点不少于 20 且平面位姿协方差有效时，才将 `/visual/odom` 转发为 `/visual/odom_valid`。EKF 使用该话题的平面位置与航向，并使用 IMU 的 Z 轴角速度。跟踪失效或内点不足时，视觉测量会被丢弃，EKF 暂时依靠轮速计和 IMU 预测。EKF 发布融合里程计 `/odometry/filtered` 和 `odom -> base_link` TF；RTAB-Map 使用 RGB-D 与融合里程计建图，并发布 `map -> odom` TF。IMU 不直接作为 RTAB-Map 的传感器输入。

固定坐标系由 `robot_state_publisher` 发布：

```text
map -> odom -> base_link
                    ├── imu_link
                    └── camera_link -> camera_color_optical_frame -> camera_depth_optical_frame
```

相机临时默认位姿为 `camera_x/y/roll/pitch/yaw=0`、`camera_z=0.10` 米（10 cm）。安装后请测量外参，并在启动时传入实测值。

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
