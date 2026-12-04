# astra_camera_driver

Orbbec Astra Pro Plus 的 ROS 2 C++ 相机驱动。节点通过 V4L2 读取 RGB 图像，通过 OpenNI2 读取深度图，并发布 `sensor_msgs/msg/Image` 和 `sensor_msgs/msg/CameraInfo`。设备支持时启用 OpenNI 深度到彩色图配准；设备不支持时，驱动使用相机内参和 Depth→RGB 外参在软件中将深度图投影到 RGB 坐标系。标定数据缺失或分辨率不匹配时，驱动会报错退出，避免将未配准深度输入 RGB-D 里程计。

## 环境要求

- ROS 2 Humble（或包含下列依赖包的其他 ROS 2 发行版）
- 已运行 `camera/install_astra_openni.sh` 安装 OpenNI2
- OpenCV、`cv_bridge` 和 `camera_info_manager`
- 当前用户有权访问 Astra RGB 对应的 V4L2 设备节点和 Orbbec USB 设备

在 Ubuntu 上安装 ROS 依赖：

```bash
sudo apt update
sudo apt install -y ros-humble-cv-bridge ros-humble-camera-info-manager libopencv-dev
```

## 构建和启动

首次配置相机时，在 Ubuntu ARM64 设备上安装 OpenNI2 SDK 和系统依赖；已经安装过则跳过此步：

```bash
cd /home/ucas/project/SENSE
bash camera/install_astra_openni.sh
```

在项目根目录构建并启动 ROS 2 节点：

首次使用 rosdep 时，先运行 `sudo rosdep init`，再以普通用户运行 `rosdep update`；若已初始化，只需运行 `rosdep update`。

```bash
cd /home/ucas/project/SENSE
source /opt/ros/humble/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select astra_camera_driver robot_description
source install/setup.bash
ros2 launch astra_camera_driver astra_camera.launch.py
```

启动文件默认加载 `astra_camera_driver/config/astra_camera.yaml`。默认 `video_device: "auto"` 会在每次启动时扫描 `/dev/videoN`，选择支持配置中 RGB 格式（默认 `MJPG`）和分辨率（默认 640×480）的采集设备，因此相机重新插拔后 V4L2 序号变化时无需修改配置。节点启动日志会显示实际选中的 `/dev/videoN`。

如需固定某个设备，也可将 `video_device` 设置成 `/dev/videoN` 或 `/dev/v4l/by-id/` 下的稳定符号链接。自动检测失败时，可先检查各节点支持的格式：

```bash
v4l2-ctl --list-devices
for device in /dev/video[0-9]*; do
  v4l2-ctl --list-formats-ext -d "$device"
done
```

自动检测按 `rgb_format`、`width` 和 `height` 参数筛选设备。若修改 `astra_camera.yaml`，需重新执行 `colcon build --packages-select astra_camera_driver robot_description` 并 source `install/setup.bash`，让安装空间使用最新配置。停止节点按 `Ctrl+C`。

相机安装脚本会把 SDK 缓存在 `camera/.sdk_cache/`。缓存压缩包通过 ZIP 校验后，重复运行时会跳过下载。安装脚本也会编译一个单帧采集辅助程序；ROS 节点会自行持续读取 RGB 和深度流，不会逐帧启动该辅助程序。

启动后可检查节点和话题：

```bash
ros2 node list
ros2 topic list
ros2 topic echo /camera/color/camera_info --once
ros2 topic echo /camera/depth/camera_info --once
```

## 发布话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | RGB 图像，编码为 `bgr8` |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | RGB 相机标定信息 |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 16 位毫米深度图，编码为 `16UC1`；0 表示无效深度 |
| `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 深度标定信息；配准后使用 RGB 相机内参 |

设备支持配准且深度图分辨率与 RGB 相同时，`/camera/depth/image_raw` 发布配准后的深度帧，坐标系为 `camera_color_optical_frame`；否则发布原始深度图，坐标系为 `camera_depth_optical_frame`。节点不再单独发布对齐深度话题。

## 分开启动机器人模型与 RGB/深度画面

启动前确保 RViz2 已安装（若系统尚未安装）：

```bash
sudo apt install -y ros-humble-rviz2
```

构建并加载工作区后，分两个终端启动。第一个终端启动相机节点和机器人固定 TF，并关闭 launch 文件内置的 RViz：

```bash
cd /home/ucas/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch astra_camera_driver astra_camera.launch.py use_rviz:=false
```

第二个终端加载同一工作区环境后，单独启动 RViz2：

```bash
cd /home/ucas/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix astra_camera_driver)/share/astra_camera_driver/rviz/astra_camera.rviz"
```

RViz 会自动加载机器人模型，并订阅 RGB 与深度图像话题；不需要在界面中手动添加显示项。先启动第一个终端中的相机与机器人 TF，再启动 RViz。

预置 RViz 配置显示以下内容：

| Image 显示项 | Image Topic | 图像编码 |
|---|---|---|
| RGB Image | `/camera/color/image_raw` | `bgr8` |
| Depth Image | `/camera/depth/image_raw` | `16UC1`，单位为毫米，0 表示无效深度 |

无图形桌面时，只需运行第一个终端中的命令；不要启动第二个终端中的 RViz 命令。

如果 RViz 没有启动，请在第二个终端确认已 source 本工作区并单独运行 `rviz2` 命令。若找不到配置文件，请重新构建并加载安装空间：

```bash
cd /home/ucas/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select astra_camera_driver robot_description
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix astra_camera_driver)/share/astra_camera_driver/rviz/astra_camera.rviz"
```

若画面没有更新，可在另一个已加载工作区环境的终端检查图像话题和频率：

```bash
ros2 topic list -t | grep image_raw
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
```

如果 RViz2 在另一台电脑上运行，请确保两端 ROS 2 版本、`ROS_DOMAIN_ID` 和网络发现设置一致。

## 相机标定

`config/astra_camera.yaml` 已包含从 `camera/camera_calibration.txt` 读取的 Astra 640×480 标定参数。节点使用 `color_camera_matrix`、`depth_camera_matrix`（按行展开的 3×3 K 矩阵）和对应的 `*_distortion_coefficients`（`[k1, k2, p1, p2, k3]`）填充 ROS `CameraInfo` 的 K、D、R、P 字段。

文件中的 `depth_to_color_rotation` 和 `depth_to_color_translation_sdk_units` 是 Depth → RGB 外参。本项目使用的 Orbbec OpenNI SDK 中，`OBCameraParams.r2l_t` 平移单位为毫米，因此 YAML 中原始值仍按毫米保存。相机驱动将它们作为 ROS 参数提供，但不发布 TF；`robot_description` 将平移换算为米并发布 `camera_color_optical_frame → camera_depth_optical_frame` 固定 TF。若改用独立的 ROS 相机标定文件，也可将 `color_camera_info_url` 和 `depth_camera_info_url` 设置为其 URL，例如：

```yaml
color_camera_info_url: "file:///home/ucas/camera_calibration/color.yaml"
depth_camera_info_url: "file:///home/ucas/camera_calibration/depth.yaml"
```

请使用相机厂商提供的标定参数或实际标定结果，不要估算内参。若内联矩阵和 URL 均未配置，节点仍会发布 `CameraInfo`，但 `K[0] = 0`，表示内参尚未标定。配准深度使用 RGB 相机标定参数；未配准深度使用深度/红外相机标定参数。当前配置对应 640×480 图像；更改采集分辨率后请确认该分辨率下的标定是否适用。

## 参数和同步方式

`config/astra_camera.yaml` 可配置视频设备、图像宽高、帧率、RGB 像素格式、深度配准开关、深度镜像开关、同步时间差上限、坐标系名称、话题名称、内联标定矩阵/畸变系数和相机标定文件 URL。

RGB 和深度由独立采集线程持续读取，并在同一主机的单调时钟上记录收到帧的时间。配对器会等 RGB 队列覆盖“深度帧时间 + 容差”的时间窗口，再从未使用的 RGB 帧中选择时间差最小的一帧；超过容差或窗口不完整时丢弃深度帧。RGB 缓冲队列最多保留 12 帧，队列满时丢弃最旧帧并输出诊断。

`sync_tolerance_ms` 默认是 20 ms。节点每 5 秒汇总配对数、未匹配深度帧数、平均和最大接收时间差。RGB 与深度分别保留各自的接收时间戳，CameraInfo 使用对应图像的时间戳；这样下游 `rgbd_odometry` 和 RTAB-Map 的近似同步器也会看到实际接收时间差，超出其 20 ms 上限时不会把该组图像送入算法。这里仍以主机收到帧的时间近似曝光时间，不能证明传感器曝光严格同步；若需严格同步，应使用设备硬件同步或基于同一设备时钟的帧时间戳。快速运动时应检查配对时差和丢帧计数。
