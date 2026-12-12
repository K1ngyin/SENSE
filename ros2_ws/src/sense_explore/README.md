# sense_explore 自主探索建图

`sense_explore` 根据 RTAB-Map 的二维地图选择新的观察位置，用前置 Astra 深度相机检查行驶空间。节点只规划前进直线和转弯弧线，不倒车、不原地旋转。地图由 [sense_slam](../sense_slam/README.md) 生成和保存。

**首次使用先预览路径。** 当前版本已做单元测试和 rosbag 回放，尚未实车验证。实车运行前请核对相机安装外参和底盘转向，在平坦、空旷、远离台阶的区域现场监护。前置相机有近距和侧后方盲区。

## 1. 构建

香橙派上已构建过此包时可直接跳到第 2 节。首次部署或修改代码后，在香橙派执行以下命令。

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to sense_explore
source install/setup.bash
ros2 pkg executables sense_explore
```

最后一条命令应输出 `sense_explore explore`。

## 2. 启动

### 一键启动实车探索

在香橙派图形桌面的终端执行（RViz 需要图形环境）：

```bash
bash ~/project/SENSE/ros2_ws/src/sense_explore/start_explore.sh
```

脚本先构建 sense_explore 及其依赖，再依次启动 RViz 和 SLAM，等待 `/map` 第一条消息后启动实车探索；日志会交错显示。实车探索使用 `move:=true` 和 `speed:=0.09`，输入就绪后小车会自动移动。按 `Ctrl+C` 先关闭探索，再关闭 RViz 和 SLAM；关闭终端也会触发清理，建议优先使用 `Ctrl+C` 并等待关闭完成。需要单独查看日志或预览路径时，使用下面的分终端步骤。


终端 1 和 2 都在香橙派上运行。远程操作时，在电脑上打开两个终端，分别执行 `ssh ucas@100.84.21.48` 登录。

### 终端 1｜启动 SLAM

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sense_slam sense_slam.launch.py semantic_map:=true
```

该启动文件已包含相机和底盘驱动，无需重复启动。只需栅格地图时可改用 `semantic_map:=false`。等待 `/map` 开始更新后再启动探索。

### 终端 2｜预览路径

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run sense_explore explore
```

默认只发布规划路径，不发布 `/cmd_vel`。可在终端 3 查看路径。确认后在终端 2 按 `Ctrl+C` 退出预览。

### 终端 2｜启动实车探索

保持终端 1 运行，关闭键盘遥控、底盘运动测试及其他速度发布节点。在刚才的终端 2 执行以下命令，输入就绪后小车会自动移动。

```bash
ros2 run sense_explore explore --ros-args -p move:=true -p speed:=0.09
```

### 终端 3｜查看地图和路径（可选）

在香橙派图形桌面打开终端。

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d "$(ros2 pkg prefix sense_explore)/share/sense_explore/rviz/sense_explore.rviz"
```

[探索专用 RViz 配置](rviz/sense_explore.rviz) 已将固定坐标系设为 `map`，俯视视图跟随小车。启动后自动显示栅格地图、车体模型、坐标轴和深度图。开启语义建图时，还会显示语义标记和带检测框的彩色图。

| 颜色 | 话题 | 含义 |
| --- | --- | --- |
| 绿色 | `/explore/path` | 当前规划路径，找到可行路线后显示，随重新规划更新 |
| 蓝色 | `/odometry/filtered` | EKF 融合里程计轨迹 |
| 橙色 | `/wheel/odom` | 底盘里程计轨迹 |

## 3. 停车和保存地图

1. 先在终端 2 按 `Ctrl+C` 结束探索，确认小车停稳。
2. 再在终端 1 按 `Ctrl+C` 关闭 SLAM，等待 RTAB-Map 完成数据库写入。
3. 在终端 1 查看最近一次默认建图目录。

```bash
ls -dt ~/project/SENSE/maps/20*/ | head -n 1
```

默认数据库为 `~/project/SENSE/maps/<时间戳>/sense_slam_<时间戳>.db`。开启语义建图时，语义地图文件也保存在该次建图目录。

### 每次运行的运动日志

启动探索节点时自动创建独立的 CSV 文件，终端 2 会打印 `Motion log:` 和完整路径。默认目录为 `~/project/SENSE/maps/sense_explore/`。设置了 `SENSE_PROJECT_ROOT` 时，目录改为该项目根目录下的 `maps/sense_explore/`。

- 实车模式使用 `sense_explore_drive_<时间戳>_<进程号>.csv`，记录节点发布的速度指令，正常退出时最后一行是 `shutdown` 和零速度。
- 预览模式使用 `sense_explore_preview_<时间戳>_<进程号>.csv`，速度指令列留空。

在香橙派另一个终端查看最近一次实车日志。按 `Ctrl+C` 只退出查看。

```bash
cd "${SENSE_PROJECT_ROOT:-$HOME/project/SENSE}/maps/sense_explore" &&
latest=$(ls -t sense_explore_drive_*.csv | head -n 1) &&
test -n "$latest" && head -n 1 "$latest" && tail -n 10 -f "$latest"
```

节点每个控制周期记录一行，约 10 Hz。位置单位为米，航向为弧度，速度单位为 m/s 和 rad/s。

| 列名 | 含义 |
| --- | --- |
| `timestamp`、`elapsed_s`、`ros_time_ns` | 带时区的本地时间、启动后经过的秒数和 ROS 时钟时间 |
| `mode`、`state` | 运行模式及当前动作、等待或停车原因 |
| `cmd_*`、`wheel_*`、`ekf_*` 的速度列 | 下发指令、原始轮速反馈和 EKF 融合速度 |
| `odom_*`、`map_*` 的位置和航向列 | 当前周期的融合里程计位姿和地图位姿，未取得时留空 |
| `wheel_age_s`、`ekf_age_s`、`map_age_s`、`depth_age_s` | 距最近一次收到对应消息的秒数。反馈速度取最近一次收到的值，排查超时时需同时查看这几列 |

日志在后台写入。磁盘写入失败或队列满时，终端 2 会提示日志中断或丢样，运动控制继续运行。

## 4. 探索方式与参数

规划器沿已知空闲区域搜索路线，优先选择能看到更多未知区域边界的位置，并记录已观察过的位置和朝向。每次只执行当前路线的第一段，再根据新观测重新规划。启动时、相对上次停留点位移达到 0.8 m 或航向变化达到约 36° 时，小车会停留至少 1.3 秒，等待地图更新。

| 启动参数 | 默认值 | 说明 |
| --- | --- | --- |
| `move` | `false` | 设为 `true` 后才会向底盘发布速度 |
| `speed` | `0.09` | 前进速度，单位 m/s，允许范围为 `0 < speed ≤ 0.10` |
| `right_turn_positive` | `true` | 沿用项目底盘测试的约定，正角速度指令对应右转。若实车确认正值左转，启动时加 `-p right_turn_positive:=false` |

以上参数在启动时读取，修改后需重启探索节点。探索范围受转弯空间和相机视场限制。找不到新视角时节点会停车并继续搜索，不会自动判定全图已覆盖或自动退出。

## 5. ROS 2 接口

| 方向 | 话题 | 消息类型 | 用途 |
| --- | --- | --- | --- |
| 订阅 | `/map` | `nav_msgs/msg/OccupancyGrid` | 判断空闲区域、障碍物和未知区域边界 |
| 订阅 | `/odometry/filtered` | `nav_msgs/msg/Odometry` | 检查位移、转角和行驶进度 |
| 订阅 | `/wheel/odom_raw` | `nav_msgs/msg/Odometry` | 检查轮速并估算制动距离 |
| 订阅 | `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | 检查近距离障碍和可见空间 |
| 订阅 | `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 深度图投影 |
| 发布 | `/explore/path` | `nav_msgs/msg/Path` | 在 `map` 坐标系下预览规划路径 |
| 发布 | `/cmd_vel` | `geometry_msgs/msg/Twist` | 仅在 `move:=true` 时发布底盘速度 |

TF 需要连通 `map → odom → base_link`，并能从 `base_link` 查询深度图消息中指定的相机坐标系。

## 6. 停车排查

| 终端 2 日志 | 含义和处理 |
| --- | --- |
| `preview only` | 当前为预览模式。需要行驶时按第 2 节重启为实车模式 |
| `scanning: waiting for map update` | 正在停留采集。若持续等待，检查终端 1 的 RTAB-Map 输出 |
| `waiting for fresh ...` | 指定话题缺失或超时，检查数据频率及时间戳 |
| `insufficient depth clearance` | 前方空间不足或有效深度不足，检查障碍物和相机遮挡 |
| `searching for a reachable new view` 或 `map blocks current arc` | 正在重新规划或没有可行路线。若持续停车，查看地图、车头两侧空间和路径 |
| `another velocity publisher detected` | 存在其他速度发布者。停止所有冲突的控制节点后再重启探索 |
| `no odometry progress` 或 `steering did not match odometry` | 车体未按指令移动或转向。停车检查底盘、里程计和转向符号，排除问题后重启探索 |

临时缺少数据或可行路径时，条件恢复后小车可能自行继续行驶。**靠近或挪动车辆前，先退出探索并确认停车。**

在已加载 ROS 2 环境的空闲终端中，按需逐条执行。持续输出的命令用 `Ctrl+C` 结束。

```bash
ros2 topic hz /map
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /odometry/filtered
ros2 topic info /cmd_vel --verbose
ros2 run tf2_ros tf2_echo map base_link
```

## 7. 单元测试

```bash
cd ~/project/SENSE/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select sense_explore --return-code-on-test-failure
colcon test-result --test-result-base build/sense_explore --verbose
```
