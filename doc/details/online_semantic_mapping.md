# SENSE 在 SLAM 建图时生成语义地图

香橙派 5 Pro 上的 `sense_slam` 负责 RTAB-Map 几何建图。启用 `semantic_map:=true` 后，`/semantic_map` 节点同时用 RK3588S 上的 YOLOv8n INT8 识别物体，并把检测位置叠加到同一个 `map` 坐标系。模型部署细节见 [RK3588S YOLOv8n](rk3588_yolov8n.md)。

## 启动与输出

RKNN 模型和虚拟环境准备好后，在香橙派启动建图。RViz 配置里的 `RGB Image` 显示带框画面，`Semantic objects` 显示地图中的物体点、类别和编号。完整启动、录包和回放命令见 [sense_slam README](../../ros2_ws/src/sense_slam/README.md)。

```bash
source /opt/ros/humble/setup.bash
source ~/project/SENSE/ros2_ws/install/setup.bash
ros2 launch sense_slam sense_slam.launch.py semantic_map:=true
```

在另一个图形终端加载同一套 ROS 环境，然后运行

```bash
rviz2 -d "$(ros2 pkg prefix sense_slam)/share/sense_slam/rviz/sense_slam.rviz"
```

| 话题 | 用途 |
| --- | --- |
| `/camera/color/image_raw` | YOLO 输入的原始 RGB 图。 |
| `/camera/depth/image_raw`、`/camera/color/camera_info` | 已配准深度及彩色相机标定，用于像素反投影。 |
| `/tf`、`/tf_static` | 按深度观测时刻查询相机、`odom` 与 `map` 之间的变换。 |
| `/mapData`、`/map` | RTAB-Map 的关键帧和优化位姿，以及最终叠加图使用的占据栅格。 |
| `/semantic_map/rgb_detections` | 带框 RGB 图，沿用原图的时间戳和光学坐标系。 |
| `/semantic_map/markers`、`/semantic_map/objects` | RViz 标记和结构化 JSON 物体列表。 |

## 一帧图像怎样变成地图上的物体

1. **先做二维检测。** 节点复用 RKNN YOLOv8n。RViz 订阅带框图时，最新 RGB 帧可以独立进入推理，画完框就发布。检测结果的坐标对应原始 RGB 分辨率。
2. **给同一帧配深度。** RGB 和 `CameraInfo` 按时间戳精确配对，再用默认 **20 ms** 的容差匹配配准深度。三维定位按 RGB 原图时间戳关联检测结果与 RGB-D 帧组。深度格式为 `16UC1` 毫米，坐标系为 `camera_color_optical_frame`。
3. **选前景并反投影。** 在框内采样，过滤零值与超出 **0.4–4.0 m** 的点，对框中心附近加权，选择有足够支持的深度簇。使用 (K,D) 去畸变得到归一化射线 `(xn, yn)`，然后以米计算 `(xn × Z, yn × Z, Z)`。有效三维样本的中位数代表物体可见表面的位置。 [深度投影代码](../../ros2_ws/src/sense_slam/semantic/semantic_geometry.py)
4. **变换到 SLAM 地图。** 用深度帧时间戳将点从相机光学坐标变换到 `odom` 再到 `map`。TF 短暂缺失时，地图分支用非阻塞方式重试，约 **180 ms** 后跳过超时观测。取得邻近关键帧后会保存点相对于关键帧的位置，收到优化位姿时重新计算地图坐标。未关联关键帧的观测使用采集时的 TF 投影。 [语义节点](../../ros2_ws/src/sense_slam/semantic/semantic_map_node.py)

## 多帧关联与保存

同一帧按类别做一对一空间匹配，默认距离门限 **0.20 m**，检测分数门限 **0.40**。找不到匹配时，从 1 开始为候选分配新的物体 ID。默认累计 **3 次**有效观测后写入地图并显示，人员等动态类别跳过入图。物体 ID 在该次运行内使用，`keyframe_ids` 是 RTAB-Map 的关联关键帧编号。

默认每次启动生成一个运行目录 `save/maps/<运行时间>/`。其中 `.db` 保存 RTAB-Map 建图结果，`semantic_map.json` 在运行期间持续更新，记录对象类别、位置、置信度、观测次数与关键帧编号。正常退出时用最近收到的 `/map` 栅格生成 `semantic_map.png`。绿点为小车起点，蓝线为优化后的机器人轨迹，橙点为语义物体。

已有运行的数据库保存了优化栅格和位姿时，可以从同一份数据库补生成 PNG。以下命令只读取该次建图保存的数据库和语义 JSON。 [导图代码](../../ros2_ws/src/sense_slam/semantic/semantic_overlay.py)

```bash
ros2 run sense_slam semantic_map_export /home/ucas/project/SENSE/save/maps/20261207_210408_985133
```

## RViz 刷新与板端验证

检测预览和三维定位分别调度。预览无需等待深度配对或 TF，三维定位仍使用与检测严格对应的 RGB 帧。队列保留最新待处理帧，避免高负载时一直播放旧画面。语义推理默认上限 **8 Hz**，可用 `semantic_inference_hz` 调整。RViz 配置的渲染上限设为 **15 FPS**，相机话题的实际帧率由驱动和输入决定。旧的 RViz 窗口需要重新打开配置。 [SLAM 启动文件](../../ros2_ws/src/sense_slam/launch/sense_slam.launch.py) · [RViz 配置](../../ros2_ws/src/sense_slam/rviz/sense_slam.rviz)

- **建图回放和导图。** 在香橙派上用 `slam_baseline_20261206_204504` 回放，通过 RViz 查看同一坐标系中的占据栅格和物体标记。已为运行 `20261207_210408_985133` 从数据库导出优化栅格，叠加 **115 个机器人位姿**和 `suitcase #6`。
- **预览与定位分离验证。** 在香橙派以约 15 Hz 重发同一组录包实拍帧。仅 RGB 时带框图约 **5.39 FPS**，RGB-D 齐全而 TF 暂缺时约 **5.21 FPS**，补齐测试 TF 后约 **4.64 FPS**，三维物体重新生成，退出时 JSON 和 PNG 正常保存。这组测试期间已有 RViz 窗口在运行，测到约 **420% 进程 CPU**，最高 CPU 温区约 **86°C**。这些数字记录的是该负载下的测试表现。更新配置后实车与 SLAM 并行的帧率仍待实测。
