# robot_description

使用 `robot_state_publisher` 发布 SENSE 小车的固定传感器 TF，并默认打开 RViz2 加载机器人模型。URDF 中的底盘和车轮是近似示意几何体，适合检查模型和坐标系；用于碰撞检测或路径规划前，请替换为实测尺寸。

## 坐标系

```text
base_link
├── imu_link
└── camera_link
    └── camera_color_optical_frame
        └── camera_depth_optical_frame
```

`base_link` 遵循平面机器人坐标约定：X 轴向前、Y 轴向左、Z 轴向上。其原点暂定义为车体中心在地面上的投影点，因此相机的临时默认高度参数 `camera_z=0.10` 表示离地 10 cm。

小车手册将 IMU 反馈轴定义为 X 向右、Y 向前、Z 向上。默认参数 `imu_yaw=-1.57079632679` 用于将该坐标方向转换到 `base_link`，前提是 STM32 最终发布的数据仍遵循这组轴向。手册也提到固件会校正部分 XY 数据，因此应通过实车 IMU 数据确认轴向。IMU 的安装位置暂设为 `base_link` 原点，测得芯片位置后可通过启动参数调整。

相机尚未安装，当前相机位置和朝向只是临时值，默认水平朝前。安装后应测量外参，并在启动时覆盖相机参数。

## 相机标定

`camera/camera_calibration.txt` 包含相机内参、畸变系数和深度到 RGB 的外参。Astra 驱动配置已使用 640×480 分辨率的内参和畸变系数发布 `CameraInfo`。内参应由 `CameraInfo` 提供，不属于机器人 URDF 中的安装 TF。相机文件里的外参描述深度相机与 RGB 相机之间的关系，不是相机与车体之间的安装关系。

本项目使用的 Orbbec OpenNI SDK 中，`OBCameraParams.r2l_t` 平移单位为毫米。URDF 已将派生的 Depth → RGB 平移 `[25.037195206, 0.174582317, 3.701352119]` mm 换算为米，并将对应旋转写成 RPY，作为 `camera_color_optical_frame → camera_depth_optical_frame` 固定 TF。变换约定为 `point_rgb = R_depth_to_rgb * point_depth + t_depth_to_rgb`。

启用深度配准且设备支持时，驱动会让对齐后的深度图使用 `camera_color_optical_frame`；不支持配准或分辨率不匹配时，原始深度图使用 `camera_depth_optical_frame`。可查看 `/camera/depth/image_raw` 的 `header.frame_id` 确认运行时使用的坐标系。相机相对于车体的安装外参仍由 `camera_x/y/z` 和 `camera_roll/pitch/yaw` 参数设置，与深度到 RGB 的内部标定无关。

## 构建与运行

### 构建工作区

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select robot_description
source install/setup.bash
```

### 只启动机器人描述节点

在已加载 ROS 和工作区环境的终端中运行。此方式适用于无图形桌面的计算板：

```bash
ros2 launch robot_description robot_description.launch.py use_rviz:=false
```

### 单独启动 RViz2

当 `robot_state_publisher` 已在同一 ROS 2 网络中运行时，在另一个已加载 ROS 和工作区环境的终端中运行：

```bash
rviz2 -d "$(ros2 pkg prefix robot_description)/share/robot_description/rviz/robot_description.rviz"
```

RViz 配置将固定坐标系设为 `base_link`，并开启 RobotModel、TF 和地面网格。

### 同时启动节点和 RViz2

在有图形显示的终端中运行以下命令，会启动 `robot_state_publisher` 和 RViz2：

```bash
ros2 launch robot_description robot_description.launch.py
```

启动参数可覆盖临时安装位姿，例如：

```bash
ros2 launch robot_description robot_description.launch.py \
  camera_x:=0.10 camera_y:=0.00 camera_z:=0.20 camera_pitch:=0.0
```

本包只发布固定 TF。动态的 `odom → base_link` 应由一个里程计来源发布；`map → odom` 应由 SLAM 发布。不要将这两条动态变换作为固定关节写入 URDF。
