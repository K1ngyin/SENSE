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

## 7. 回放 rosbag

`ros2 bag play "$bag_dir" --clock` 按录制时序重新发布包中的话题，并用 `/clock` 提供回放时间。RViz 和参与回放的算法节点通过 `use_sim_time:=true` 跟随这个时间。命令独占一行时，末尾的 `--clock` 后面直接回车。

先停止第 3 节启动的实车节点，避免它们和播放器同时发布图像、里程计或 TF。在终端 A 设置 `bag_dir` 为录包目录。以下使用已录制的基线包作为例子。

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

bag_dir=/home/ucas/project/SENSE/rosbag/slam_baseline_20261206_204504
ros2 bag info "$bag_dir"
ros2 bag play "$bag_dir" --clock --start-paused
```

在终端 B 启动 RViz，再回到终端 A 按空格开始回放。再次按空格可以暂停。

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/sense_slam.rviz" \
  --ros-args -p use_sim_time:=true
```

在 RViz 中可以看到录制时的 RGB-D 图像、橙色的 `/wheel/odom` 轨迹和蓝色的 `/odometry/filtered` 轨迹。录包中的 `/tf_static` 包含相机安装外参和 `map → odom`，`/tf` 提供随时间变化的 `odom → base_link`。第 6 节的录包列表不含 `/map`，重建地图请继续用第 8 节。

如果图像没有显示，先确认终端 A 已从 `--start-paused` 恢复播放。终端出现 `RELIABILITY_QOS_POLICY` 时，在 RViz 左侧 `Displays` 中展开 `RGB Image` 和 `Depth Image` 的 `Topic`，确认 `Reliability Policy` 为 `Best Effort`。本项目的 RViz 配置已为两路图像设置该值；使用其他配置或新建 Image 显示项时，请检查这一项。

## 8. 用 rosbag 重建地图

保持第 7 节的播放器处于暂停状态，在终端 C 单独启动 RTAB-Map。如果已经播过，先从头启动播放器，并使用 `--start-paused`。RTAB-Map 使用包里的 RGB-D 和当时的 `odom → base_link` TF，按当前默认建图参数重新生成 `/map`。每次运行使用一个新的数据库文件。

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

(
replay_params="$(mktemp --suffix=.yaml)" || exit 1
trap 'rm -f -- "$replay_params"' EXIT
replay_db="/home/ucas/project/SENSE/rosbag/replay_$(date +%Y%m%d_%H%M%S).db"
cat > "$replay_params" <<'YAML'
/rtabmap:
  ros__parameters:
    use_sim_time: true
    frame_id: base_link
    map_frame_id: map
    odom_frame_id: odom
    publish_tf: false
    subscribe_rgb: true
    subscribe_depth: true
    subscribe_rgbd: false
    subscribe_odom: true
    approx_sync: true
    approx_sync_max_interval: 0.02
    sync_queue_size: 30
    qos: 2
    qos_camera_info: 2
    wait_for_transform: 0.2
    Mem/IncrementalMemory: 'true'
    Mem/InitWMWithAllNodes: 'true'
    Grid/Sensor: '1'
    Grid/3D: 'false'
    Grid/CellSize: '0.05'
    Grid/RangeMax: '4.0'
    Rtabmap/DetectionRate: '1.0'
    Kp/MaxFeatures: '-1'
    RGBD/NeighborLinkRefining: 'false'
    RGBD/ProximityBySpace: 'false'
    RGBD/ProximityByTime: 'false'
    Optimizer/Iterations: '0'
YAML

ros2 run rtabmap_slam rtabmap --ros-args \
  --params-file "$replay_params" \
  -p database_path:="$replay_db" \
  -r rgb/image:=/camera/color/image_raw \
  -r depth/image:=/camera/depth/image_raw \
  -r rgb/camera_info:=/camera/color/camera_info \
  -r odom:=/odometry/filtered
)
```

等 RTAB-Map 启动后，在终端 A 按空格播放，在 RViz 查看 `/map`。播放结束后在终端 C 按 `Ctrl+C`，让 RTAB-Map 正常关闭并保存数据库。有效建图帧取决于彩色图、深度图、相机内参和 TF 能否在图像时刻对齐。示例包录到 788 帧彩色图和 1,142 帧深度图，两个计数仅表示各自收到的消息数。

以后对比视觉里程计时，用同一个包回放原始 RGB-D、`/wheel/odom_raw`、`/imu/data_raw` 和所需静态 TF，由实验节点重新发布融合里程计和动态 TF。下面的命令用于实验节点沿用包中的静态 TF 时，执行前先停止全话题回放。若实验节点自己发布静态 TF，去掉末尾的 `/tf_static`，由实验配置提供相机外参。

```bash
ros2 bag play "$bag_dir" --clock --start-paused --topics \
  /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_raw /camera/depth/camera_info \
  /wheel/odom_raw /imu/data_raw /tf_static
```
