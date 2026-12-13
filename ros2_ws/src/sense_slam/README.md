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

## 3. 启动建图节点

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py semantic_map:=true
```

## 4. 一键 RViz2 启动

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/sense_slam.rviz"
```


## 5. 录制 SLAM rosbag

#### 终端 1

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

ros2 launch sense_slam sense_slam.launch.py semantic_map:=true
```

#### 终端 2

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

bag_root=/home/ucas/project/SENSE/save/rosbag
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

## 6. 回放 rosbag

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

bag_dir=/home/ucas/project/SENSE/save/rosbag/slam_baseline_20261206_204504
ros2 bag info "$bag_dir"
ros2 bag play "$bag_dir" --clock --delay 3
```

## 7. 用 rosbag 重建地图

#### 终端 1

```bash
source /opt/ros/humble/setup.bash
source /home/ucas/project/SENSE/ros2_ws/install/setup.bash

ros2 launch sense_slam sense_slam.launch.py replay:=true semantic_map:=true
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

bag_dir=/home/ucas/project/SENSE/save/rosbag/slam_baseline_20261206_204504
ros2 bag play "$bag_dir" --clock --delay 3 --topics \
  /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_raw /camera/depth/camera_info \
  /wheel/odom_raw /imu/data_raw /tf_static \
  --remap /tf_static:=/sense/replay/tf_static
```

## 8. 建图后定位与 RViz 选点导航

[start_navigation.sh](start_navigation.sh) 只读加载已建好的 RTAB-Map 地图，使用实时相机、轮速和 IMU 数据定位，自动启动 Nav2 和 RViz。无需播放 rosbag，也无需单独启动第 3、4 节的程序。

启动前，按 `Ctrl+C` 结束建图并等待地图保存完成。停止探索和遥控程序，确认地图与当前场地一致。

**实车首次运行请现场监护，准备急停。** 默认半径 0.30 m 来自近似模型，相机高度 0.10 m 是临时值。核实车体、轮子和突出部件尺寸，调整 [navigation.yaml](config/navigation.yaml) 的两个 robot_radius，使用和建图一致的实测相机外参。可在地图路径后追加 camera_x、camera_y、camera_z、camera_roll、camera_pitch、camera_yaw 等 ROS 启动参数。前置深度相机有近距离、侧后方盲区，不能可靠检测落差、透明物体等。首次测试在平坦空旷区域选择近距离目标。

### 8.1 使用默认地图一键启动

不带参数时，脚本只读加载 `/home/ucas/project/SENSE/save/maps/20261208_161914_982054` 目录中的 `sense_slam_20261208_161914_982054.db`。

在香橙派终端或 SSH 会话中，从任意目录运行以下命令。

```bash
bash /home/ucas/project/SENSE/ros2_ws/src/sense_slam/start_navigation.sh
```

脚本会自动构建所需软件包。通过 SSH 运行且未设置 `DISPLAY` 时，可在已启动的 VNC 桌面 `:1` 查看 RViz。

在启动命令前加 `NO_RVIZ=1` 可跳过 RViz，加 `SKIP_BUILD=1` 可跳过重复构建。这两项都仍会启动实车驱动。

### 8.2 切换地图

建图时保留默认视觉回环，选择包含视觉特征和栅格数据的 RTAB-Map 数据库。可用以下命令列出已保存的地图。

```bash
find ~/project/SENSE/save/maps -type f -name '*.db' | sort
```

启动时可以传入只含一个 `.db` 文件的建图目录，或直接传入数据库文件。下面两种写法任选其一，请把示例路径换成当前场地的地图。

```bash
cd ~/project/SENSE/ros2_ws/src/sense_slam
./start_navigation.sh ~/project/SENSE/save/maps/20261213_130846_377077
```

```bash
cd ~/project/SENSE/ros2_ws/src/sense_slam
./start_navigation.sh ~/project/SENSE/save/maps/20261213_130846_377077/sense_slam_20261213_130846_377077.db
```

指定路径只对本次启动生效，下次不带参数仍会加载默认地图。

若要长期更换默认地图，请修改 [start_navigation.sh](start_navigation.sh) 开头的 `DEFAULT_MAP`。当前设置为 `DEFAULT_MAP="$ROOT/save/maps/20261208_161914_982054"`。

### 8.3 确认定位并在 RViz 中选点

地图加载后，RTAB-Map 会先使用数据库中保存的上次位置，再将当前 RGB-D 画面与地图关键帧做特征匹配和几何验证。**看到车体模型不代表已经定位成功。** 定位期间小车保持静止，不会自动旋转或搜索。

1. 在 RViz 查看 **Mapping poses**。蓝色小箭头表示建图时的车位和朝向，红色或绿色大箭头表示当前估计的车头朝向。首次定位时，尽量让实车靠近建图时经过的位置，车头方向也与附近蓝色箭头一致。优先选择有门框、家具等稳定特征的区域。
2. 若显示位置不对，先取消已有目标。选择 **2D Pose Estimate**，在地图上对应实车中心的位置按下鼠标，沿实际车头方向拖动后松开。此操作只提供初始位姿，系统会清除旧的匹配状态并等待新画面验证。不要手动按 **Startup**。
3. 等终端显示 `Navigation ready`，确认车头箭头变绿且位置、朝向都正确，再选择 **Nav2 Goal**。在浅色空闲区域按下鼠标，朝期望方向拖动。**松开鼠标后小车会开始导航。** 绿色线条表示规划路径。
4. 在 **Navigation 2** 面板取消当前目标，或在启动终端按 `Ctrl+C` 退出整个脚本。

若持续显示 `Waiting for match`，说明还没有通过视觉验证。候选匹配数表示外观相似的特征数量，内点数表示通过几何检验的数量。若内点一直为 0，请核对地图、相机高度和朝向，确认视野没有遮挡。需要重新摆放实车时，先退出导航，摆好车后再启动。

红色箭头表示导航速度输出受阻，数据恢复后未结束的目标可能继续执行。实时状态以箭头或 `/navigation/ready` 为准。面板上的两个 active 状态只在启动时查询。终端会显示当前正在等待的地图、视觉匹配、点云或轮速数据。

默认地图没有保存视觉词典。启动时若看到 `loadWordsQuery` 报错，随后出现 `Regenerated the dictionary with 36573 missing words`，表示 RTAB-Map 已从地图特征在内存中重建词典。原始数据库保持只读。请继续等待实时视觉匹配成功。

### 8.4 在语义地图上选点

导航启动时会读取所选 `.db` 同目录下的 `semantic_map.json`。RViz 左侧的 **Semantic objects** 默认开启，橙色圆点表示建图时记录的物体坐标，旁边显示类别和编号。可以单独关闭 **Mapping poses** 隐藏蓝色建图箭头。无需另开语义建图或重新运行 YOLO。

默认地图只保存了一个目标 `suitcase #3`（行李箱），地图平面坐标约为 `(1.01, -2.69) m`，识别置信度为 52.43%。类别和位置都需要现场核对。标注不会随物体移动自动更新。

定位成功后，选择 **Nav2 Goal**，在物体旁的浅色可通行区域按下鼠标，朝物体方向拖动后松开。请给车体留出空间，避开橙色物体点、黑色障碍物和未知区域。需要时可开启 **Global costs** 查看障碍物周围的膨胀区域。

语义图层使用 `/navigation/semantic_objects`（`visualization_msgs/MarkerArray`）在 `map` 坐标系显示，不改写占用栅格或代价地图。Nav2 仍使用栅格和实时深度数据规划。若 JSON 缺失、坐标系或数据库文件名不匹配，终端会提示原因，普通导航仍可用。`semantic_map.png` 供离线查看。

### 8.5 接口和配置

`sense_slam.launch.py` 默认仍用于建图。指定 `navigation:=true database_path:=/绝对路径/地图.db nav_rviz:=true` 自动切换到只读视觉定位并启动导航。无需另开 AMCL、map_server 或第二套底盘驱动。

- RTAB-Map 提供 `/map`、`map → odom` 和视觉匹配信息。EKF 提供 `odom → base_link` 和 `/odometry/filtered`。
- NavFn 在已知区域规划，Regulated Pure Pursuit 跟踪路径。前方对齐到彩色相机的深度图生成点云，用于全局及局部代价地图。RViz 可按需勾选 Local obstacles、Global costs 和 Depth cloud。
- 导航输出经 navigation_guard 检查后发送到实车 `/cmd_vel`。最大前进速度 0.15 m/s，角速度上限 0.45 rad/s，不自动倒车。默认 20 秒未匹配地图、4 秒未更新定位信息、0.8 秒未更新点云或 0.5 秒未更新轮速时阻止导航速度。该检查只管理本导航程序的指令。
