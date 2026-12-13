# SENSE 板端 Agent 控制台

计算板同时运行网页、FastAPI 和 ROS 2 网关。主机浏览器通过同一 tailnet 直接打开 [控制台](http://100.84.21.48:8765/)。DeepSeek 密钥仅从板端 `~/.config/sense-agent/gateway.env` 读取，配置文件权限为 0600。服务当前绑定板端 Tailscale IPv4，同一 tailnet 内能访问此地址的设备可以提交任务。

- 「查看小车状态」读取 ROS 状态。「地图上有哪些马桶？」查询板上的语义对象。如果 SLAM 离线，查询使用配置的存档，页面显示数据来源。
- 「探索当前地图」在收到确认后执行一轮最多 30 秒的本地探索。「寻找椅子」先查已有地图，在实时地图上无结果时可提议执行一轮探索，然后重新查询。「寻找椅子并到椅子旁」在存在标注停靠点时提供导航确认。
- 「前往第三排左侧过道」按当前地图版本匹配人工配置的停靠点。存在多个匹配项时，每项都要由操作员选择。导航发送前先向 Nav2 请求路径。
- 「取消全部任务」清除待执行确认并取消当前 Agent Action。正在执行的任务会等待 Action 终态和新鲜车轮里程计确认。实车紧急停车使用现场独立急停。动作状态不明时会保留 `$SENSE_AGENT_STATE/motion.lock`，默认目录为 `~/.config/sense-agent`。现场确认控制器、Action 和车轮状态后，由板端操作员清除这份互锁文件。
- 当前任务列表保存在单个服务进程中，服务重启后清空。运行中的运动互锁保存在磁盘上。

## 一键启动计算板

在计算板上执行 `cd /home/ucas/project/SENSE && ./start_all.sh`。脚本启动网页网关、相机和底盘驱动、RTAB-Map、实时语义地图及探索 Action。有默认地图时同时启动 Nav2 视觉定位，不打开 RViz。启动命令保持在前台。按 `Ctrl+C`、关闭终端或退出对应的 SSH 终端会依次停止网页网关和 ROS 2 栈。

| 命令 | 用途 |
| --- | --- |
| `./start_all.sh status` | 检查网关和 ROS 2 服务 |
| `./start_all.sh logs` | 同时跟踪两个服务的日志 |
| `./start_all.sh stop` | 先停止网关，再关闭本脚本启动的 ROS 2 节点 |
| `./start_all.sh start --mapping` | 新建地图，启动实时语义建图 |
| `./start_all.sh start --navigation /绝对路径/地图.db` | 指定地图，启动视觉定位和 Nav2 |

在 `~/.config/sense-agent/navigation-map` 写入一行 `save/maps/` 下地图数据库的绝对路径即可设置默认地图。没有该配置时默认实时建图。切换模式前先执行 stop。已有的独立 SLAM、导航、遥控或探索程序应先退出，避免硬件和控制冲突。

一键启动时，导航保护节点和探索 Action 分别输出到 `/sense/control/nav_input`、`/sense/control/explore_input`，底盘驱动只订阅本地安全仲裁输出 `/sense/safety/cmd_vel`。本地安全仲裁和运动许可接入后，仍需通过网关里的运动开关和网页确认才能下发 Agent 动作。启动脚本不修改运动开关。Nav2 只有在相机匹配地图并达到原有导航保护条件后才会激活。

## 闭环接口

`backend/contracts.py` 校验用户请求、模型意图、地图和停靠点。`backend/model.py` 通过 [DeepSeek Chat Completions](https://api-docs.deepseek.com/api/create-chat-completion/) 请求结构化意图。`backend/workflow.py` 使用 LangGraph 编排查询、确认、执行、限时探索后的复查及故障回报。`backend/ros/ros_bridge.py` 订阅板端 ROS 2 数据，通过 Action 启动和取消任务。`backend/ros/explore_server.py` 用 Action 封装现有的 `sense_explore` 控制器。现有模拟、视觉和拉取协议入口仍可分别运行。

| 方法 | 接口 | 请求或用途 |
| --- | --- | --- |
| GET | `/health` | 服务存活 |
| GET | `/api/status` | 地图版本、TF、运动开关及 ROS readiness |
| GET | `/api/map.png` | 实时栅格 |
| POST | `/api/tasks` | `{"instruction":"地图上有哪些椅子？"}` |
| GET | `/api/tasks`、`/api/tasks/{id}` | 列表或单任务状态 |
| POST | `/api/tasks/{id}/confirm` | `{"target_id":"从候选列表选择的ID"}` |
| POST | `/api/tasks/{id}/cancel`、`/api/stop` | 空 JSON 对象 |

`/api/` 接口直接访问，写入请求使用 `application/json`。模型只选择预定义的意图，坐标来自人工标注。查询可使用 ROS 话题 `/semantic_map/objects` 或存档。执行要求实时语义版本、地图、TF 和本地安全许可同时有效，进行中持续检查。失败后给出原因，不自动再次启动运动。

## 板端运行

Ubuntu 22.04、ROS 2 Humble、Python 3.10。

```bash
cd ~/project/SENSE
source /opt/ros/humble/setup.bash
(cd ros2_ws && colcon build --packages-select sense_agent_interfaces)
python3 -m venv --system-site-packages ~/.local/share/sense-agent/venv
~/.local/share/sense-agent/venv/bin/python -m pip install -r cloud_agent/backend/requirements.txt
systemctl --user status sense-agent.service
journalctl --user -u sense-agent.service -n 30
```

首次部署把 `cloud_agent/deploy/sense-agent.service` 安装到 `~/.config/systemd/user/`，配置 0600 环境文件，再执行 `systemctl --user daemon-reload`，通过 `./start_all.sh` 启动。常用环境参数如下。

| 参数 | 用途 |
| --- | --- |
| `DEEPSEEK_API_KEY` | 板端密钥 |
| `SENSE_DEEPSEEK_MODEL` | 默认 `deepseek-flash` |
| `SENSE_AGENT_BIND`、`SENSE_AGENT_PORT` | 默认 127.0.0.1 和 8765 |
| `SENSE_SAVED_MAP` | 可选 `save/maps/` 下的 `semantic_map.json` 路径，作为只读存档 |
| `SENSE_WAYPOINTS` | 默认为 `~/.config/sense-agent/waypoints.json` |
| `ROS_DOMAIN_ID` | 与板端运行的 SLAM、安全控制及 Nav2 一致 |
| `SENSE_MOTION_ENABLED` | 默认为关闭，现场联调时配置为 `1` |

## 实车接入

1. 启动现有 SENSE SLAM 的语义地图发布，核对 `/map`、`/semantic_map/objects`、`map → base_link` 和 `/wheel/odom_raw`。用板端实际地图版本配置停靠点。每个停靠点须在现场确认可停靠，可选 `aliases`、`region` 和同版地图的 `object_id`。示意格式为 `{"map_version":"实际版本","waypoints":[{"id":"row-3-left","label":"第三排左侧过道","region":"教室","x":1.0,"y":0.5,"yaw":0.0}]}`。示意坐标仅用于说明格式。
2. 连接板端独立安全监督与命令仲裁。安全节点使用 `std_msgs/msg/Bool` 在 `/sense/safety_ready` 持续发布有效许可，推荐 5 Hz，许可超过 1 秒视为失效。由本地安全节点控制发往底盘的唯一最终速度通道。完成底盘运动学、速度限制、障碍物、断流和物理急停验证。
3. 用适配实际底盘的 Nav2 参数运行 `/compute_path_to_pose` 和 `/navigate_to_pose`。Nav2 的速度出口进入本地安全仲裁。启用探索时，单独运行下列 Action 节点，按现场仲裁配置替换话题。它复用原探索控制器，等待 Action 才运行。现场不得并行启动会直接发布到底盘的独立探索脚本。

```bash
cd ~/project/SENSE
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
SENSE_EXPLORE_ENABLED=1 ~/.local/share/sense-agent/venv/bin/python \
  -m cloud_agent.backend.ros.explore_server \
  --ros-args -p move:=true -r /cmd_vel:=/sense/control/explore_input
```

4. 确认双方 ROS domain、所有安全回路及车旁操作员就绪后，修改板端环境文件的开关并重启 Gateway。分别先验证取消与超时，再验证到点和动作终态。

