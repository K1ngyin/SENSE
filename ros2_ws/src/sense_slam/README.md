# sense_slam

## 1. 节点介绍

`sense_slam` 默认启动 Astra RGB-D 相机、底盘驱动、`robot_state_publisher`、RGB-D 视觉里程计、视觉质量门控、`robot_localization` EKF 和 RTAB-Map。RViz2 按第 4 节单独启动。

```mermaid
flowchart TD
    CAMERA["Astra RGB-D + CameraInfo"] --> VO["rgbd_odometry"]
    VO -->|"里程计与跟踪质量"| GATE["visual_odom_gate"]
    GATE -->|"/visual/odom_valid（vx、wz）"| EKF["robot_localization EKF"]
    WHEEL["/wheel/odom_raw（vx）"] --> EKF
    IMU["/imu/data_raw（wz）"] --> EKF
    EKF --> FILTERED["/odometry/filtered"]
    EKF -->|"odom → base_link TF"| RTAB["RTAB-Map"]
    CAMERA --> RTAB
    RTAB --> MAP["/map"]
```

`rgbd_odometry` 用 20 ms 时间窗口配对彩色图、深度图和彩色相机内参。`visual_odom_gate` 检查视觉跟踪、内点数量和比例、时间戳、速度范围和协方差，连续两帧通过才发布 `/visual/odom_valid`。门控参数见 [visual_odometry.yaml](config/visual_odometry.yaml)。

主 EKF 融合轮速提供的前向速度 `vx`、IMU 提供的 Z 轴角速度 `wz`，以及通过质量检查的视觉 `vx` 和 `wz`。视觉丢跟踪时，轮速和 IMU 继续提供里程计。`visual_odometry:=false` 可关闭视觉输入。主 EKF 发布 `/odometry/filtered` 和 `odom → base_link` TF。

RTAB-Map 用图像时刻的 `odom → base_link` TF 放置深度观测。默认建图开启视觉回环和二维位姿图优化，RTAB-Map 通过动态的 `map → odom` 应用回环校正。`loop_closure:=false` 可切换到使用静态 `map → odom` 的纯里程计建图。`localization:=true` 使用含视觉特征的已有数据库，RTAB-Map 通过 `map → odom` 将当前轨迹对齐到旧地图。

建图时，RTAB-Map 即使在车体静止时也会以最高 1 Hz 的频率融合深度栅格。动态物体移开后，相机观测到地面或后方物体时，射线穿过的旧占用格会随着多次有效观测更新为空闲。缺少有效空闲观测时，保留原有占用。可在 RViz 的 `Map` 显示项中查看 `/map` 的变化。

`robot_state_publisher` 发布车体和传感器之间的安装变换。

```text
map -> odom -> base_link
                    ├── imu_link
                    └── camera_link -> camera_color_optical_frame -> camera_depth_optical_frame
```

相机临时默认位姿为 `camera_x/y/roll/pitch/yaw=0`、`camera_z=0.10` 米。安装后用实测相机外参启动。

SLAM 的 RViz 配置用蓝色显示 `/odometry/filtered`，用橙色显示 `/wheel/odom`。`odom_yaw_source:=wheel` 将橙线切换为纯轮式积分。运动测试的蓝线显示单独用轮速和 IMU 计算的 `/chassis_test/imu_odom`。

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

回到之前经过且视角相近的位置后，可用 `ros2 topic echo /info --field loop_closure_id` 检查回环。正值是通过验收的回环所匹配的历史节点编号。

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

## 6. 录制 SLAM rosbag

#### 终端 1

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

ros2 launch sense_slam sense_slam.launch.py
```

#### 终端 2

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

bag_root=/home/ucas/project/SENSE/rosbag
mkdir -p "$bag_root"
df -h "$bag_root"
bag_dir="$bag_root/slam_$(date +%Y%m%d_%H%M%S)"
printf '录制目录 %s\n' "$bag_dir"

ros2 bag record -o "$bag_dir" \
  /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_raw /camera/depth/camera_info \
  /wheel/odom_raw /imu/data_raw \
  /tf_static /tf /odometry/filtered /wheel/odom
```

#### 终端 2 校验

```bash
ros2 bag info "$bag_dir"
du -sh "$bag_dir"
```

## 7. 回放 rosbag

#### 终端 1

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/sense_slam.rviz" \
  --ros-args -p use_sim_time:=true
```

#### 终端 2

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

bag_dir=/home/ucas/project/SENSE/rosbag/slam_baseline_20261206_204504
ros2 bag info "$bag_dir"
ros2 bag play "$bag_dir" --clock --delay 3
```

## 8. 用 rosbag 重建地图

重建时将录制的 `/tf_static` 重映射到 `/sense/replay/tf_static`。SLAM 会转发相机等传感器的静态外参，由本次建图重新生成 `map → odom`。

#### 终端 1

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

ros2 launch sense_slam sense_slam.launch.py replay:=true
```

#### 终端 2

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/sense_slam.rviz" \
  --ros-args -p use_sim_time:=true
```

#### 终端 3

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

bag_dir=/home/ucas/project/SENSE/rosbag/slam_baseline_20261206_204504
ros2 bag play "$bag_dir" --clock --delay 3 --topics \
  /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_raw /camera/depth/camera_info \
  /wheel/odom_raw /imu/data_raw /tf_static \
  --remap /tf_static:=/sense/replay/tf_static
```
