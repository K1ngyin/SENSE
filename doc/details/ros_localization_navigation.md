# SENSE 的 ROS 2 定位与导航实现

SENSE 使用已保存的 RTAB-Map 数据库做视觉定位，并用 Nav2 规划和跟踪路径。网页手动导航在计算板的 RViz 中选点。自然语言导航先匹配地图中的物体，再在其附近生成可达的停靠点。两种入口共用实时传感器、定位、代价地图、导航守卫和底盘驱动。

## 1. 启动链路和地图

网页启动导航时，`BagSessions` 先在 `ros2_ws/` 执行 `colcon build --packages-up-to sense_slam`，成功后加载本次生成的 `install/local_setup.bash`。随后启动 `sense_slam.launch.py`，传入 `navigation:=true`、`nav_rviz:=true` 和所选 `database_path`。导航启动分支将 `localization` 设为 `true`，并包含 `navigation.launch.py`。网页建图、录制、回放和导航共用板端会话，同一时间只能运行一项。 [网页会话管理](../../web/backend/bag_sessions.py) · [SLAM 启动文件](../../ros2_ws/src/sense_slam/launch/sense_slam.launch.py) · [导航启动文件](../../ros2_ws/src/sense_slam/launch/navigation.launch.py)

| 文件 | 导航中的用途 |
| --- | --- |
| `save/maps/<建图时间>/sense_slam_<建图时间>.db` | RTAB-Map 地图数据库。启动前以 SQLite 只读方式检查 `Feature` 表有记录，且 `Data` 表有有效的栅格数据。随后以只读定位模式打开数据库。 |
| 同目录的 `semantic_map.json` | 记录 `map` 坐标系下的物体编号、类别、坐标和置信度。手动导航可以在 RViz 中显示这些物体，自然语言导航用它做目标匹配。读取时校验其关联的数据库文件名。 |
| 同目录的 `semantic_map.png` | 网页使用的已保存语义地图预览图。 |

普通选点导航所需的地图数据来自 `.db`，语义标注可以缺省。自然语言导航要求所选地图有可用且对应的语义 JSON。网页地图列表和 ROS 启动前校验复用同一个数据库检查函数。 [地图检查](../../ros2_ws/src/sense_slam/sense_slam/navigation_map.py) · [历史语义标注发布](../../ros2_ws/src/sense_slam/semantic/saved_markers.py) · [网页语义匹配](../../web/backend/language_match.py)

也可从板端终端直接启动导航。命令行脚本支持传入地图目录或单个 `.db` 文件。 [命令行启动脚本](../../ros2_ws/src/sense_slam/start_navigation.sh)

## 2. 定位数据流与 TF

```mermaid
flowchart LR
    Camera["Astra RGB-D"] --> VO["RGB-D 视觉里程计"]
    VO --> Filter["视觉里程计筛选"]
    Wheels["底盘轮速与 IMU"] --> EKF["robot_localization EKF"]
    Filter --> EKF
    EKF -->|"融合里程计与 odom → base_link"| RTAB["RTAB-Map 只读定位"]
    Camera --> RTAB
    DB["已保存的 RTAB-Map 数据库"] --> RTAB
    RTAB -->|"栅格地图与视觉匹配信息"| Guard["navigation_guard"]
    RTAB -->|"栅格静态层"| Nav2
    Camera --> Cloud["深度点云"]
    Cloud --> Guard
    Wheels --> Guard
    Guard -->|"满足定位和传感器条件后激活"| Nav2["Nav2 规划与控制"]
    Cloud --> Nav2
    Nav2 -->|"待检查的速度"| Guard
    Guard -->|"通过检查的速度"| Driver["底盘驱动"]
```

| 节点 | 主要输入 | 输出与职责 |
| --- | --- | --- |
| `astra_camera_node` | Astra 相机 | 发布 `/camera/color/image_raw`、`/camera/depth/image_raw` 和相机内参。 |
| `chassis_driver` | STM32 底盘反馈 | 发布 `/wheel/odom_raw` 和 `/imu/data_raw`。 |
| `rgbd_odometry` 和 `visual_odom_gate` | 彩色图、深度图、彩色相机内参 | 视觉里程计输出 `/visual/odom` 和质量信息。筛选节点检查内点、时间戳和速度，连续两帧合格后经 `/visual/odom_valid` 提供视觉速度。 |
| `ekf_filter_node` | 轮速前向速度、IMU Z 轴角速度、可用的视觉前向速度和角速度 | 发布 `/odometry/filtered` 和 `odom → base_link`。默认以二维模式、30 Hz 运行。 |
| `rtabmap` | 实时 RGB-D、融合里程计、已保存的地图数据库 | 用当前画面匹配历史关键帧。发布 `/map`、`map → odom`、`/info` 和 `/mapGraph`。 |
| `robot_state_publisher` | 车体 URDF 与相机安装外参 | 提供车体到相机等传感器的固定 TF。 |
| `depth_cloud` | 深度图和彩色相机内参 | 由 `rtabmap_util/point_cloud_xyz` 发布 `/navigation/depth_cloud`，供定位守卫和 Nav2 障碍层使用。 |

主 TF 链为 `map → odom → base_link → 传感器坐标系`。EKF 提供连续的本地里程计，RTAB-Map 用视觉匹配把它对齐到已有地图。导航模式设置 `Mem/IncrementalMemory=false` 和 `Mem/LocalizationReadOnly=true`，使用已有数据库的关键帧与栅格。 [里程计参数](../../ros2_ws/src/sense_slam/config/visual_odometry.yaml) · [EKF 基础参数](../../ros2_ws/src/chassis_driver/config/ekf.yaml) · [定位启动参数](../../ros2_ws/src/sense_slam/launch/sense_slam.launch.py)

## 3. 定位就绪与速度检查

`navigation_guard` 负责判断定位是否可用。加载保存位姿后，RViz 可能已能显示车体和 `map → odom`。守卫还要求实时图像在 `/info` 中报告一次被接受的视觉匹配。代码以 `loop_closure_id > 0` 或 `proximity_detection_id > 0` 作为匹配成功的依据。RViz 的 **2D Pose Estimate** 通过 `/initialpose` 提供搜索提示。守卫收到提示会清除旧匹配，并忽略时间戳早于或等于重设时刻的匹配结果。 [定位守卫源码](../../ros2_ws/src/sense_slam/sense_slam/navigation_guard.py)

| 就绪条件 | 当前代码检查 |
| --- | --- |
| 栅格地图 | `/map` 坐标系为 `map` 且栅格数据非空。 |
| RTAB-Map 定位信息 | `/info` 的时间戳距当前不超过 4 秒。 |
| 最近一次视觉匹配 | 已接受匹配的时间戳距当前不超过 20 秒。 |
| 深度点云 | 非空点云的时间戳距当前不超过 0.8 秒。 |
| 底盘反馈 | 原始轮速的时间戳距当前不超过 0.5 秒。 |

`lifecycle_manager_navigation` 的 `autostart` 为 `false`。条件齐备时，守卫调用 `/lifecycle_manager_navigation/manage_nodes` 的 `STARTUP`，激活 `controller_server`、`planner_server` 和 `bt_navigator`。启动成功且条件持续有效时，`/navigation/ready` 变为 `true`，RViz 的车头箭头变绿。守卫按 0.1 秒周期检查条件。运动中如果条件失效，会发零速并把就绪状态改为 `false`。 [生命周期配置](../../ros2_ws/src/sense_slam/launch/navigation.launch.py) · [超时配置](../../ros2_ws/src/sense_slam/config/navigation.yaml)

网页导航的速度链路为 `Nav2 → /navigation/cmd_vel → navigation_guard → /sense/web_navigation/cmd_vel → chassis_driver`。守卫限制前向速度为 0 至 0.15 m/s、角速度为 −0.45 至 0.45 rad/s，并在条件不满足或输入含非有限值时输出零速。底盘驱动的速度指令超时为 0.5 秒。独立命令行启动时，守卫与底盘的默认连接话题是 `/cmd_vel`。网页会话使用板端本地 DDS 域，默认域 ID 为 71，网关配置已使用 71 时改用 72。 [网页话题重映射](../../web/backend/bag_sessions.py) · [底盘超时配置](../../ros2_ws/src/chassis_driver/config/chassis_driver.yaml)

判断实时就绪状态时，以 `/navigation/ready` 或 RViz 的车头箭头为准。RViz 的 Navigation 2 面板可能只保留启动时查询的状态。

## 4. Nav2 规划和控制

| 组件 | 当前配置 |
| --- | --- |
| `planner_server` | 使用 NavFn 的 A* 模式。禁止穿越未知栅格，规划容差 0.10 m。 |
| `controller_server` | 用 Regulated Pure Pursuit 跟踪路径，控制频率 10 Hz，配置前进速度 0.15 m/s。开启碰撞检测，关闭倒车。 |
| `bt_navigator` | 接收导航 Action。单目标行为树周期性重新规划，多目标行为树执行路径规划与跟踪。 |
| 全局代价地图 | 固定于 `map`，静态层来自 `/map`，跟踪未知空间。 |
| 局部代价地图 | 固定于 `odom`，使用 6 m × 6 m 滚动窗口。 |
| 障碍层与膨胀层 | 两张代价地图使用静态层、实时深度障碍层和膨胀层。分辨率 0.05 m，车体近似半径 0.30 m，膨胀半径 0.55 m。 |

上述尺寸是当前配置值。变更车体尺寸或相机安装位置时，需同步核对代价地图参数和 URDF 外参。 [Nav2 参数](../../ros2_ws/src/sense_slam/config/navigation.yaml) · [多目标行为树](../../ros2_ws/src/sense_slam/config/through_poses.xml)

## 5. 手动导航与自然语言导航

### 手动导航

在网页选择 SLAM 地图，点击「启动导航」。在板端 RViz 等车头箭头变绿并核对实际位置与朝向。定位初值偏差较大时，用 **2D Pose Estimate** 标出当前位置与车头方向，等待新画面通过视觉匹配。随后用 **Nav2 Goal** 在空闲区按下并拖动，设置目标位置与朝向。可在 RViz 的 **Navigation 2** 面板取消目标，或在网页点击「结束」关闭会话。 [手动操作说明](../../ros2_ws/src/sense_slam/README.md#83-确认定位并在-rviz-中选点) · [RViz 导航配置](../../ros2_ws/src/sense_slam/rviz/navigation.rviz)

### 自然语言导航

1. 网页提交命令和所选地图。DeepSeek 提取意图、物体和区域，板端从语义 JSON 匹配类别、别名、区域或明确指定的编号。仅查询、无匹配和待选候选阶段都停留在网页。多项匹配时，用户从候选列表确认前往哪个物体。
2. 唯一匹配或确认候选后，Web 启动同一套定位与导航节点，并将目标编号交给历史语义标注节点。RViz 从独立的 `/navigation/semantic_target` 图层显示带编号的洋红色目标圆环。在同一 DDS 域运行 `sense_semantic_goal`，等待 `/navigation/ready`、`map → base_link` 和 Nav2 服务与 Action 就绪。定位等待上限为 55 秒。
3. 目标节点调用 `/global_costmap/get_costmap`，在物体周围 0.65 m、0.85 m 和 1.05 m 三个半径上分别采样 16 个点。它过滤越界或代价值大于等于 253 的点，并检查距中心 0.12 m 的四个近邻采样点。按距离和代价排序后，最多用 `ComputePathToPose` 试算 12 个候选。路径必须成功返回且终点距候选点不超过 0.15 m。
4. 目标节点把通过检查的停靠位姿交给 `NavigateToPose`，并在 `/navigation/semantic_goal` 发布蓝色停靠点箭头。RViz 仍显示历史语义物体与 `/plan` 路径。网页从 Nav2 反馈显示剩余距离，收到成功终态后更新为「导航成功」。
5. 网页「取消」会请求取消导航并结束会话。导航成功后保留板端 RViz，直到用户点击「结束导航会话」或关闭 RViz。自然语言会话中保留初始位姿工具，选点工具由会话配置隐藏。

匹配对象的坐标用于生成周边候选，实际发送给 Nav2 的是试算通过的停靠位姿。网页分别保存查询和导航状态，便于区分目标查询失败、定位等待和路径不可达。 [Web 任务状态与取消](../../web/backend/language_navigation.py) · [ROS 目标节点](../../web/backend/semantic_goal.py)

## 6. 日志与排查

用 `./start_all.sh` 启动网页服务时，终端同步显示网页操作、构建和 ROS/RViz 输出。服务已运行时可执行 `./start_all.sh logs`。 [网页部署与日志](../../web/docs/deployment.md)

| 位置 | 内容 |
| --- | --- |
| `save/agent_logs/YYYY-MM-DD.jsonl` | 网页操作、任务匹配结果、候选选择和状态变化。自然语言任务会记录 `task_id` 与 ROS 会话的 `run_id`。 |
| `save/agent_logs/runs/<run_id>/build.log` | 本次 ROS 工作区构建和加载环境的输出。 |
| `save/agent_logs/runs/<run_id>/ros.log` | 定位、Nav2、RViz 和自然语言目标节点的运行输出。 |

以下命令在计算板终端执行。示例使用网页默认的 DDS 域 71，运行时应与实际会话的 DDS 域一致。

```bash
cd /home/ucas/project/SENSE
source /opt/ros/humble/setup.bash
source ros2_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71

ros2 topic echo /navigation/ready --qos-durability transient_local
ros2 run tf2_ros tf2_echo map base_link
ros2 topic hz /navigation/depth_cloud
ros2 topic hz /wheel/odom_raw
ros2 action list
```

| 现象 | 先检查 |
| --- | --- |
| 地图在列表中不可用于导航 | `.db` 是否含视觉特征和栅格记录，是否由启用视觉回环的建图流程生成。 |
| 显示 `Waiting for match` 或红色箭头 | 相机视角、场地、初始位姿和 `/info`。查看日志里的候选匹配数和内点数。 |
| 显示 `Waiting for cloud` 或 `Waiting for wheel` | 点云或轮速是否在发布，消息时间戳和 DDS 域是否正确。 |
| 能匹配语义对象但提示目标不可达 | 在 RViz 查看全局代价地图，核对物体周边的已知空闲区域、膨胀范围和视角。 |
| 启动时找不到 `sense_slam` | 查看当次 `build.log`；在板端核对工作区是否成功生成 `install/local_setup.bash`，以及启动进程是否加载本次环境。 |

现有测试覆盖保存位姿、旧匹配失效、输入超时、速度限制和历史语义标注校验。 [定位守卫测试](../../ros2_ws/src/sense_slam/test/test_navigation_guard.py) · [语义标注测试](../../ros2_ws/src/sense_slam/test/test_saved_markers.py)
