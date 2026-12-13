# sense_explore 自主探索建图

`sense_explore` 根据 RTAB-Map 的二维地图选择新的观察位置，用前置 Astra 深度相机检查行驶空间。正常探索沿直线或弧线前进。前方深度持续受阻时可短距离直线倒车，重新获取深度帧后再规划。地图由 [sense_slam](../sense_slam/README.md) 生成和保存。

**首次使用先预览路径。** 当前版本已做单元测试和 rosbag 回放，尚未实车验证。实车运行前请核对相机安装外参和底盘转向，在平坦、空旷、远离台阶的区域现场监护。前置相机有近距和侧后方盲区。**倒车依据近期行驶轨迹和地图，无法检测刚进入车后的行人或物体。实车探索时请始终保持车后空旷。**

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
ls -dt ~/project/SENSE/save/maps/20*/ | head -n 1
```

默认数据库为 `~/project/SENSE/save/maps/<时间戳>/sense_slam_<时间戳>.db`。开启语义建图时，语义地图文件也保存在该次建图目录。

### 每次运行的运动日志

启动探索节点时自动创建独立的 CSV 文件，终端 2 会打印 `Motion log:` 和完整路径。默认目录为 `~/project/SENSE/save/sense_explore/`。设置了 `SENSE_PROJECT_ROOT` 时，目录改为该项目根目录下的 `save/sense_explore/`。

- 实车模式使用 `sense_explore_drive_<时间戳>_<进程号>.csv`，记录节点发布的速度指令，正常退出时最后一行是 `shutdown` 和零速度。
- 底盘驱动每次启动还会在项目根目录的 `save/stm32_commands/` 下创建 `stm32_commands_<时间戳>_<进程号>.csv`，每次串口写入尝试单独记录一行。驱动和探索节点的启动时间及进程号不同，按 `timestamp` 对齐。详见 [底盘驱动日志](../chassis_driver/README.md#控制帧日志)。
- 预览模式使用 `sense_explore_preview_<时间戳>_<进程号>.csv`，速度指令列留空。

在香橙派另一个终端查看最近一次实车日志。按 `Ctrl+C` 只退出查看。

```bash
cd "${SENSE_PROJECT_ROOT:-$HOME/project/SENSE}/save/sense_explore" &&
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

底盘诊断列约每秒更新一次。`chassis_diag_age_s` 表示诊断接收间隔，`connected` 和 `motor_state` 表示串口连接和电机状态。`valid_frame_count` 为底盘有效反馈帧数，`cmd_vel_received_count` 为驱动收到的速度消息数，`command_frame_sent_count` 和 `nonzero_command_frame_sent_count` 为写入串口的全部和非零指令帧数。写入成功不能证明底盘已经执行，请对照轮速和里程计。

日志在后台写入。磁盘写入失败或队列满时，终端 2 会提示日志中断或丢样，运动控制继续运行。

## 4. 探索方式与参数

规划器沿已知空闲区域搜索路线，优先选择能看到更多未知区域边界的位置，并记录已观察过的位置和朝向。每次只执行当前路线的第一段，再根据新观测重新规划。规划时最小后轴转弯半径约 31 cm，相邻 20 cm 路段最多改变一档转向。行驶时每次改变转向后保持该档至少 0.5 秒，若该方向不再安全则先停车。底盘常规控制帧按 5 Hz 发送，停车帧优先。启动时、相对上次停留点位移达到 0.8 m 或航向变化达到约 36° 时，小车会停留至少 1.3 秒，等待地图更新。

| 启动参数 | 默认值 | 说明 |
| --- | --- | --- |
| `move` | `false` | 设为 `true` 后才会向底盘发布速度 |
| `speed` | `0.09` | 前进速度，单位 m/s，允许范围为 `0 < speed ≤ 0.10` |
| `reverse_distance` | `0.20` | 倒车目标距离，单位 m，范围 0.0 至 0.20。设为 `0.0` 关闭自动倒车 |
| `right_turn_positive` | `true` | 沿用项目底盘测试的约定，正角速度指令对应右转。若实车确认正值左转，启动时加 `-p right_turn_positive:=false` |

以上参数在启动时读取，修改后需重启探索节点。探索范围受转弯空间和相机视场限制。找不到新视角达 3 秒后，允许通过已观察过的区域寻找出路。若连续 2 秒都找不到路线且当前所有前进弧线都被拦截，节点也会检查是否可以短距离倒车。没有安全路线时持续检查，不自动退出。

### 前方受阻或转向困难时的恢复动作

当可行的前进弧线都需要跳过转向档位、允许重访后仍找不到连续可行路线，或转向反馈不符且底盘反馈已恢复时，优先尝试短距离倒车。节点会重新检查后方，再开始倒车。

- 实车模式下，车轮停稳且不同时间戳的深度帧持续至少 0.4 秒显示所有前进方向均不可走，并有近距离有效回波时，节点检查过去 12 秒内的前进轨迹。短暂丢帧期间下发零速，受阻观测间隔超过 0.8 秒则重新确认。弯道停车时按近期轨迹中与倒车直线横向偏差不超过 8 cm 的可用长度缩短目标，默认允许退 6 至 20 cm。倒车仍需确认车体扫过的区域和制动余量均在地图已知空闲区内。没有行驶历史或深度帧超时时不会启动倒车。
- 时间戳持续更新但全部像素为零的深度帧也会触发倒车检查。确认至少 0.4 秒、车轮和融合速度回落且有近期前进轨迹时，沿当前方向直退，目标最多 10 cm。此时地图中车头下的栅格可能已失效，检查范围从车尾物理边缘向后覆盖全部新进入区域、车宽余量和制动余量。后方有障碍、未知或越界时禁止倒车。完成后若深度仍全零，保持零速等待有效帧。
- 发出零速后，轮速和融合速度仍显示前进时继续记录实际轨迹。零速持续超过 0.8 秒且轮速绝对值仍超过 0.03 m/s 时，节点暂停发出运动指令，等反馈稳定并更新地图。
- 倒车速度取前进设定速度和 0.06 m/s 中较小者。每个控制周期用融合里程计检查后退距离、方向和偏移，同时复查后方地图。达到目标距离或 5 秒上限即下发零速。短暂深度超时期间发零速，恢复时沿用原起点和计时。
- 轮速回落后，使用倒车结束后采集的新深度帧重新规划。若仍没有安全路线，保持停车并继续检查。小车需在前进探索中离开倒车起点超过 0.30 m，才能再次触发，避免原地反复进退。
- 一键启动脚本使用默认距离。分终端启动时可在实车命令末尾加 `-p reverse_distance:=0.12`，将目标距离改为 12 cm。预览模式不会执行倒车。

### 底盘复位后继续探索

- 发生前进或倒车无位移、转向不符、倒车超时、底盘通信异常或存在其他速度发布者时，节点发零速、丢弃旧路径并继续订阅地图与传感器。底盘驱动负责串口断开后的重连，探索节点不主动复位硬件。
- 收到过底盘诊断后，节点要求串口已连接、电机已使能、反馈和指令收发计数持续增长、驱动最近写入的是零速。控制板或驱动重启导致计数回零时，节点会重新建立计数基准。没有底盘诊断的回放依靠轮速和里程计检查。
- 轮速和融合速度稳定至少 0.4 秒，且收到异常后的新地图、深度和里程计数据后，节点从当前位姿重新规划。连续运动失败时按 2、4、8、16 秒间隔重试，最长间隔 16 秒。实际移动超过 5 cm 后重置间隔。未恢复的通信、仍被禁用的电机和不安全的路线会继续阻止运动。
- 倒车无进度、超时或输入中断后，若仍受阻，重新检查原倒车方向和后方地图，只重试本次已选目标的剩余距离。倒车方向异常或车身偏离原路径时放弃该次倒车。
- **需要持续停车时，请在启动终端按 Ctrl+C 结束探索并确认车辆停稳。** 仅复位底盘或恢复电机使能后，探索可能自动继续。

## 5. ROS 2 接口

| 方向 | 话题 | 消息类型 | 用途 |
| --- | --- | --- | --- |
| 订阅 | `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 实车模式检查底盘收发状态和电机使能 |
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
| `waiting for chassis feedback` | 等待串口、电机使能或底盘收发计数恢复 |
| `waiting for stable feedback and new map` | 等待车轮停稳、新地图和传感器数据及重试间隔结束 |
| `waiting for fresh ...` | 指定话题缺失或超时，检查数据频率及时间戳 |
| `wheel motion after zero command` | 下发零速后轮速仍非零，请退出探索并架空检查停车响应 |
| `confirming all-zero depth` 或 `reversing after all-zero depth` | 正在确认全零帧或执行限距直退 |
| `all-zero depth after reverse` | 已结束倒车，等待有效深度和安全路线 |
| `recovering: reversing for new depth` | 正在直线倒车，CSV 中 `cmd_vx_mps` 为负值 |
| `waiting for new depth after reverse` | 已停止倒车，等待轮速回落及新深度帧 |
| `no recent reverse path` 或 `rear corridor blocked or unknown` | 近期轨迹不足、后方空间受阻或未建图，停止倒车 |
| `reverse motion mismatch` 或 `no reverse progress` | 倒车方向、姿态或位移反馈异常。等待反馈稳定后重新规划 |
| `insufficient depth clearance` | 前方空间不足或有效深度不足，检查障碍物和相机遮挡 |
| `searching for a reachable new view` 或 `map blocks current arc` | 正在重新规划或没有可行路线。若持续停车，查看地图、车头两侧空间和路径 |
| `another velocity publisher detected` | 存在其他速度发布者。冲突解除且反馈稳定后自动重新规划 |
| `no odometry progress` 或 `steering did not match odometry` | 车体未按指令移动或转向，节点将等待反馈恢复并重新规划。反复出现时退出探索并检查底盘 |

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
