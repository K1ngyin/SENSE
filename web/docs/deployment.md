# SENSE Rosbag 控制台

计算板运行网页和 ROS 2 工具。登录计算板桌面后，在同一 tailnet 打开 [控制台](http://100.84.21.48:8765/)。

- **手动建图与录制**在板端打开 RViz、启动实时栅格与语义建图，并录制 RGB-D、底盘反馈、TF 和地图话题。操作者用原有方式驾驶小车。底盘驱动在此模式只读取反馈。点击「结束」保存地图和 `save/rosbag/slam_<运行时间>/`，新录制会出现在回放列表中。
- **自主探索建图与录制**由板端 `sense_explore` 控制小车，同时录制传感器、地图和探索路径。板端 RViz 显示规划路径及实时栅格和语义地图。将 `~/.config/sense-agent/gateway.env` 中的 `SENSE_MOTION_ENABLED` 设为 `1` 后请在现场点击「启动探索」。网页模式关闭自动倒车。点击「结束」会先退出探索控制，再保存录制和地图。
- **Rosbag 回放**读取 `save/rosbag/` 下带 `metadata.yaml` 的 ROS 2 数据目录，在板端桌面打开 RViz 并播放记录的话题。
- **Rosbag 重建地图**只列出包含 RGB-D、轮速、IMU 和静态 TF 的数据。它用 RTAB-Map 重建栅格地图，并用板端 YOLOv8n RKNN 模型构建语义地图。RViz 显示识别画面与物体标记。数据库和 `semantic_map.json` 保存到 `save/maps/<运行时间>/`，有栅格数据时也保存语义叠加图 `semantic_map.png`。
- 四项操作每次运行一项。回放完成后可以继续在 RViz 查看结果，点击「结束」关闭本次会话。重建中提前结束时，已生成的地图也会保存。
- 操作记录在 `save/agent_logs/YYYY-MM-DD.jsonl`，ROS 和 RViz 的运行输出在 `save/agent_logs/runs/<运行时间>/ros.log`。
- `./start_all.sh` 启动后会在终端实时显示网页操作、构建和 ROS/RViz 输出。服务已启动时可运行 `./start_all.sh logs` 跟看日志。

网页顶部还提供两个导航页面。

- **手动导航**从 `save/maps/` 选取含视觉特征和栅格数据的 SLAM 地图。点击「启动导航」在板端打开 RViz。按 [定位与 RViz 选点流程](../../ros2_ws/src/sense_slam/README.md#83-确认定位并在-rviz-中选点)确认定位后，用 Nav2 Goal 选点。此操作与建图、录制和回放共用会话，运动权限沿用 `SENSE_MOTION_ENABLED`。
- **自然语言导航**使用板端 `DEEPSEEK_API_KEY` 解析命令并匹配所选地图的语义标注。明确的单目标导航命令会启动板端定位与 RViz；多个目标需先选择。查询命令只显示匹配结果。导航成功后可继续在 RViz 查看，点击「结束导航会话」释放板端导航服务。

会话使用独立的本地 DDS 域。每次启动 ROS 会话都会运行 `colcon build --packages-up-to` 构建所需工作区，并使用本次构建的环境启动节点和 RViz。构建输出在对应运行目录的 `build.log`。地图重建采用 `sense_slam` 的 `replay:=true` 模式，手动建图采用 `chassis_feedback_only:=true`。详见 [sense_slam 用法](../../ros2_ws/src/sense_slam/README.md)。

## 启动

```bash
cd ~/project/SENSE
./start_all.sh
```

使用 `./start_all.sh status` 检查服务。关闭前台脚本或运行 `./start_all.sh stop` 会结束网关和它启动的会话。首次部署时将 `web/deploy/sense-agent.service` 安装到 `~/.config/systemd/user/` 并运行 `systemctl --user daemon-reload`。网关地址和端口仍从 `~/.config/sense-agent/gateway.env` 的 `SENSE_AGENT_BIND`、`SENSE_AGENT_PORT` 读取。
