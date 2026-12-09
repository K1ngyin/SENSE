# SENSE 云端 Agent 与三人联调

## 机器人云端 Agent 工作台

在电脑上启动工作台，就可以用香橙派已有的建图记录回答“这次地图里有什么”“椅子在哪里”。默认的「实测记录」模式按地图或同帧 YOLO 检测清单查询，离线可用。选择「模拟演练」可以独立演练多步任务。图像识别页可用所选模型分析照片，给出物体、数量和识别依据。

在 **Windows 本机**的 SENSE 仓库根目录执行以下命令。已有 Pillow 的电脑可以直接执行第二行。

```powershell
python -m pip install -r cloud_agent/requirements-vision.txt
python -m cloud_agent.vision --semantic-map cloud_agent/samples/semantic_map.json --open
```

打开[本机工作台](http://127.0.0.1:8765/)，在「任务总览」输入 **椅子在哪里**，点「查询记录」。回执会列出两把椅子，可分别点选查看编号和地图坐标。内置样本来自香橙派在 2026-12-09 保存的语义地图，版本为 `20261209_135553_251469`，含 206 个 SLAM 关键帧和 6 个合并后的物体（椅子 2 个、行李箱 3 个、瓶子 1 个）。导入随时可以重复，服务重启后需要重新加载数据或传入启动参数。

### 用自己的数据演示

| 想演示的功能 | 操作 | 如何核对 |
|---|---|---|
| 教室有哪些物体 | 点「导入语义地图」，选择视觉建图端导出的 `semantic_map.json`，查询“这次地图里有什么” | 统计单位是地图物体，同一个物体可有多次观测。查询黑板、桌子等未记录类别时，回执会显示匹配数为零。 |
| 在平面图上找物体 | 在「教室地图」导入同次建图的占据栅格 JSON，再点椅子编号 | 同版本且同坐标系时才叠加。单独加载语义数据时可以按米查看物体相对位置，墙体和可走区域须由栅格提供。 |
| 查看某一帧识别了什么 | 从「相机画面」同时选中同名的 `*.detected.jpg` 和 `*.detections.json`，查询“镜头里有几把椅子” | 核对这一帧的检测数、类别、置信度和框。只有图像时可查看画面，补入对应检测清单后才可统计。 |
| 用视觉模型分析照片 | 在回放卡片点「用此帧进行图像识别」，或在「图像识别」选择 JPEG/PNG（最大 8 MiB）。输入问题，选择模型，点击「开始识别」 | 选择文件和浏览历史记录都在本机完成，开始识别时才提交图像和问题。 |
| 预览去第三排的目标 | 导入对应版本的语义地图，再点「导入过道停靠点 JSON」，输入“去第三排左侧过道” | 回执列出已标注的停靠点，点击可查看位置。实车到达须另验导航与动作回执。 |

停靠点由建图/导航同学现场确认。以下仅为文件格式示例，请把版本、编号、位置、朝向换为实测值。位置单位为米，朝向单位为弧度，`side` 取 `left`、`right` 或 `center`。切换语义地图版本时旧停靠点会清空。

```json
{"map_version":"example-classroom","frame_id":"map","stops":[{"stop_id":"row3-left","label":"第三排左侧过道","row":3,"side":"left","x":1.2,"y":2.1,"yaw":0.0}]}
```

### 从归档建图生成网页栅格

向建图同学取得同一次、已关闭的运行目录，包括原始 `semantic_map.json` 及其 `slam_database` 所指的 RTAB-Map 数据库。将副本放在电脑上，执行下列命令，再从「教室地图」导入生成的 JSON。输出使用新文件名。仓库内的语义样本只含物体和观测信息。

```powershell
python -m cloud_agent.saved_grid "D:/SENSE-data/run" "D:/SENSE-data/classroom-grid.json"
```

工具读取数据库已保存的二维占据栅格、分辨率和原点，默认采用该次运行最后关键帧的采集时间。有明确的 ROS 采集时间时可加 `--stamp 2026-12-09T05:55:00Z`。网页会标记归档来源。[RTAB-Map 数据库格式](https://github.com/introlab/rtabmap/blob/master/corelib/src/DBDriverSqlite3.cpp) · [栅格压缩格式](https://github.com/introlab/rtabmap/blob/master/corelib/src/Compression.cpp)

### 图像识别服务

| 识别方式 | 本机准备 | 使用场景 |
|---|---|---|
| Codex 本机登录 | 安装支持图片输入的 Codex CLI，并完成 `codex login`。如果终端找不到 CLI，可在启动服务前用 `SENSE_CODEX_PATH` 指定 codex.exe 完整路径。 | 用 Codex 已有登录进行单机课程演示。 |
| OpenAI Responses API | 在服务进程环境中配置 `OPENAI_API_KEY`；可选 `SENSE_VISION_MODEL` 指定支持图片与结构化输出的 OpenAI 模型。 | 独立应用使用开发者 API；密钥保存在服务端。 |

在已安装 Codex 桌面版的 Windows 上，可以用下面的命令获得随附的 CLI 路径：

```powershell
$env:SENSE_CODEX_PATH = Join-Path (Get-AppxPackage OpenAI.Codex).InstallLocation 'app\resources\codex.exe'
```

本组开发电脑保存了一张板端 RGB 样片、这张样片的 Codex 识别回执，以及一份 12 月 2 日的 ROS 2 巡检。用下面的命令可同时加载这些资料。查看样片的已有回执无需重新调用模型，服务会核对原图的 SHA-256。巡检时间、节点名称及采样消息数都取自当时的记录。这些本地文件位于 Git 忽略的目录中。其他电脑可以省略三个文件参数，再从页面选择自己的图片。按 `Ctrl+C` 结束前台服务。

```powershell
python -m cloud_agent.vision --sample "doc/tmp/scene-vision/board-rgb-20261124.png" --snapshot "doc/tmp/scene-vision/ros-inventory-20261202-140037.json" --sample-report "doc/tmp/scene-vision/sample-report.json" --open
```

离线自动化测试使用测试回执；在页面中发起的识别使用所选模型实际返回的数据。[Codex 非交互运行](https://developers.openai.com/codex/noninteractive/) · [OpenAI 图像输入](https://developers.openai.com/api/docs/guides/images-vision/)

### 只看相机实时画面

已有相机节点发布彩色图时，可以直接预览，SLAM 和 YOLO 均可稍后接入。在 **Windows 本机**的 SENSE 仓库根目录运行下面的命令，替换为组内已核验的 SSH 地址。示例使用本机已启动的 8771 端口。若按本文开头的默认命令启动工作台，请改成 8765。

```powershell
python -m cloud_agent.camera_link 用户名@板子地址 --port 8771
```

SSH 提示密码时在本机终端输入，保持该窗口打开。进入工作台的「任务总览 → 相机画面」，观察画面与采集时间是否连续更新。默认订阅 `/camera/color/image_raw`，每秒最多转发两帧。需要 YOLO 叠框时，按 Ctrl+C 结束本次预览，再在原命令末尾加 `--topic /semantic_map/rgb_detections`。实时预览只在电脑和板子之间传输，图片问答由操作者在「图像识别」中单独发起。

连接使用已核验的 SSH 主机密钥，脚本在板端内存中运行。板端需要 ROS 2 Humble 和 Pillow 或 OpenCV + NumPy。若窗口显示等待相机数据，可在已连接板子的 ROS 终端先查看发布者：

```bash
source /opt/ros/humble/setup.bash
ros2 topic info /camera/color/image_raw
```

若该话题没有发布者，由相机负责人启动已有驱动即可。若已有发布者但未收到帧，核对驱动和订阅者的 ROS 域设置，以及相机是否持续输出。关闭预览窗口或按 Ctrl+C 后，网页会保留最后一帧并显示其状态。[相机驱动运行说明](../ros2_ws/src/astra_camera_driver/README.md)

### 接入实时建图

任务总览的「教室地图」支持二维占据栅格，点「展开视图」可放大查看。浏览器在页面可见时轮询最新状态，栅格图只在修订号变化时重新获取。地图采集时间超过 30 秒会标为「上次地图」，位姿超过 10 秒或落在地图外会隐藏车头箭头。显示时间以采集设备与浏览器时钟已同步为前提。

转发程序需能访问工作台的回环地址。若程序运行在 Windows 本机，目标为 `http://127.0.0.1:8765`。若程序运行在香橙派，可在 Windows 通过组内已核验的 SSH 连接建立反向端口转发，例如 `ssh -N -o ExitOnForwardFailure=yes -R 127.0.0.1:18765:127.0.0.1:8765 用户名@香橙派地址`。此时板端转发程序向 `http://127.0.0.1:18765` 提交数据。

团队具备 ROS 2 Humble、Pillow、此分支代码和可访问的 ROS 话题后，在 ROS 终端的仓库根目录运行下面的只读转发器。将 `RUN_VERSION` 替换为本次语义发布中的真实版本。转发器订阅 `/semantic_map/objects`、`/map` 和 `/semantic_map/rgb_detections`。加 `--with-pose` 后尝试读取栅格采集时刻从 map 到 base_link 的 TF。带框图像能在网页显示，逐帧数量需另提供同帧结构化检测。若本机工作台使用其他端口，调整 SSH 转发目的端口及 `--workbench-port`。

```bash
python3 -m cloud_agent.ros_scene_bridge --map-version RUN_VERSION --port 18765 --workbench-port 8765 --with-pose
```

| 方向 | 接口 | 内容 |
|---|---|---|
| 建图程序 → 工作台 | `POST /api/map` | 每次提交完整栅格，含 `map_version, frame_id, stamp, width, height, resolution, origin, data` |
| 归档 → 工作台 | `POST /api/map/archive` | 同一栅格格式，保留原始采集时间，按归档展示 |
| 语义建图 → 工作台 | `POST /api/scene/semantic` | 板端导出的语义地图对象，含 `map_version, frame_id, objects` |
| 感知 → 工作台 | `POST /api/scene/frame` | `image` 为图片 data URL，可搭配 `image_name, report_name, report`（同帧检测 JSON） |
| 导航 → 工作台 | `POST /api/scene/waypoints` | 上述按地图版本标注的过道停靠点 JSON |
| 网页读取 | `GET /api/scene`、`GET /api/scene/version` | 读取当前语义记录、帧、停靠点，或只检查修订号 |
| 定位程序 → 工作台 | `POST /api/map/pose` | 可选，含 `map_version, frame_id, stamp, x, y, yaw`。只发送定位有效且已变换到地图坐标系的位姿 |
| 网页读取 | `GET /api/map` | 返回 `grid` 和 `pose`，缺失项为 `null`。地图元数据中的 `revision` 标识当前栅格图 |
| 网页读取 | `GET /api/map/image?revision=…` | 返回对应版本 PNG。如果版本刚刚变化，返回 HTTP 409，网页重新取得当前版本 |

建图同学可从 ROS 2 的 `/map` 消息读取 `header.frame_id`、`header.stamp`、`info.width`、`info.height`、`info.resolution`、`info.origin` 和 `data`。原点取第一个栅格左下角位置，`data` 沿 x 方向依次排列后换行。工作台约定 `-1` 为未知，`0` 为空闲，`100` 为占据，中间值按占据程度绘制。如果上游使用其他编码，请先换算。长度须等于宽乘高，最多 1,048,576 格、单边最多 4096 格。[ROS 2 栅格消息](https://github.com/ros2/common_interfaces/blob/humble/nav_msgs/msg/OccupancyGrid.msg) · [地图元数据](https://github.com/ros2/common_interfaces/blob/humble/nav_msgs/msg/MapMetaData.msg)

下面是两种请求体的格式示例，提交时使用 `Content-Type: application/json`。长度单位为米，`resolution` 为米/格，`yaw` 为绕 z 轴逆时针的弧度。时间戳取带时区的采集时间。`map_version` 由组内约定，同一地图连续更新时保持一致，更换地图或重置坐标基准时换用新版本。位姿与当前地图须使用相同的版本和坐标系。若 `/odometry/filtered` 位于 `odom`，先用采集时刻的 TF 变换到 `map`。

```json
{"map_version":"classroom-A","frame_id":"map","stamp":"2026-12-02T14:00:00+08:00","width":3,"height":2,"resolution":0.1,"origin":{"x":0,"y":0,"yaw":0},"data":[0,0,100,-1,0,100]}
```

```json
{"map_version":"classroom-A","frame_id":"map","stamp":"2026-12-02T14:00:01+08:00","x":0.15,"y":0.05,"yaw":1.57}
```

首次联调先发地图，再发位姿。对照 RViz 检查门口所在位置及车头方向。更新同一地图时使用新的采集时间；换地图后应看见旧车位消失。无效输入返回 HTTP 400，过时或地图不匹配的数据返回 HTTP 409。以上两个写入口只更新网页显示。

### 队友交付后如何联调

| 页面数据 | 队友需要交付 | 首次联调怎样验收 |
|---|---|---|
| 地图与车位 | 建图同学提供地图栅格、分辨率、原点、地图版本，以及同一地图下的小车位姿和时间 | 对照 RViz，用同一时刻的位姿检查网页上的位置和方向 |
| 实时画面与 YOLO | 感知同学提供带帧标识的 RGB 缩略图、同帧检测框、类别、置信度和标注坐标约定 | 用一帧实拍图核对框的位置，另外测试空检测和过期帧 |
| 物体与排号 | 两人共同确认教室前方、排号来源、物体 ID 和过道停靠点，全部绑定地图版本 | 查询“第三排左侧”时能返回现场可指认的唯一目标，或列出候选 |
| 真实任务和进度 | 板端 Gateway 接好本地导航，提供接受、途中、到达、阻塞、取消及停止回执 | 先独立验证实车，再接入网页，按同一任务编号核对全过程 |

网页的 `GET /api/workspace` 提供历史巡检摘要、接入清单和模拟预设。`POST /api/task` 发送 `{"mode":"recorded","instruction":"椅子在哪里"}` 可查询已导入的证据。指定 `"mode":"simulation"` 可查看模拟工具调用记录，旧客户端省略模式时沿用模拟接口。板端的 `/v1/poll`、`/v1/result` 由下文的 Gateway 配合独立运行。

课程把 **12 月 16 日的检查点**定为“云端任务请求与机器人端的基础交互”。建议先展示一句“查询小车状态”取得带时间的实机回执，再展示“探索会议室，找到会议桌并到桌旁”的多步任务。验收记录要写明回执来自香橙派、软件模拟器，还是开发电脑。项目方案另列完整语义导航、安全降级等五个实施阶段。[第一周概要](../doc/课程文档/第一周.md) · [项目方案](../doc/plan.md) · [硬件接入步骤](../doc/流程记录.md)

## 项目从接线到验收

课程文档保留了三名成员的姓名，端侧两人的具体职责待组内确认。下表按底盘/定位、视觉/语义、云端三块安排交接。

| 检查点 | 怎么做 | 这一关交出什么 |
|---|---|---|
| 11/25，环境 | 板端负责人核对 Orange Pi 5 Pro 16GB 镜像及供电，准备 Ubuntu 22.04、Tailscale、SSH 和 ROS 2 Humble。Windows 与板子加入同一 tailnet，核对设备名、登录用户和 SSH 主机指纹。 | 板端登录结果、系统和 ROS 版本、一次带日期的检查记录。 |
| 11/25，底盘 | STM32 接板，先核验反馈帧、单位及轴向，再由底盘负责人架空车轮验证超时停车、急停与运动方向。一个驱动节点独占串口。 | 一段含 /odom、/imu/data_raw、/battery_state、/diagnostics 的录包、时间来源与异常说明。 |
| 11/25，相机 | Astra Pro Plus 接 USB，运行相机驱动，核对彩色与深度分辨率、内参、无效深度、配准状态及时间差。 | 同一时段 RGB、深度、CameraInfo 样本及实际 frame_id。 |
| 12/2，SLAM | 对齐 RGB-D、IMU、里程计时间和 TF；在室内走一圈，回放并检查占据地图、位姿和定位丢失反馈。实现导航前还需端侧验证避障、急停和目标可达性。 | 地图版本、map → odom → base_link 的责任节点与坐标约定、有效/失定位两个机器人状态样例。 |
| 12/9，YOLO | 在板端识别物体，结合有效深度、标定和定位投影到地图；多帧合并同一物体，再赋稳定 object_id。 | 类别/区域词表、同类多目标样本、空结果样本、目标消失或旧地图样本。 |
| 12/16，云端基础交互 | 云端启动 Agent，板端 Gateway 主动领取高层请求，调用本地能力并回传状态。先验状态查询。运动工具须等端侧实现了对应 Action、安全监督和物理急停，并经现场验证后再接入。 | 一条真实 request_id 的请求、板端回执、云端任务结果；故障案例留存实际返回。 |
| 完整系统联调 | 语义查询 → 必要时 Frontier 探索 → 查询目标 → 端侧生成可达目标引用 → 本地导航 → 回报结果。分开验证多目标、地图变更、网络中断、定位丢失和导航阻塞。 | 对照日志、地图版本、最终任务状态和车端停止/降级记录。 |

仓库已有 [底盘驱动](../ros2_ws/src/chassis_driver/README.md) 和 [相机驱动](../ros2_ws/src/astra_camera_driver/README.md)。底盘驱动的 /odom 是积分里程计，驱动不广播 TF，电池话题已知量为电压。相机深度为 16UC1、单位毫米、0 为无效；实际配准情况决定 frame_id。这些区别会直接影响是否能把“会议桌”定位到正确地图。仓库内的驱动定义不能替代当天的实机测量。

## 你向两位队友要什么

**底盘、SLAM 与本地导航负责人**请提供板子在线时间、Tailscale 地址、SSH 用户和独立核验的主机指纹；一次已脱敏的状态回包；坐标系、定位有效与安全就绪的判断依据；Gateway 对应的 ROS 服务/Action 名称、类型、任务编号、取消与停止语义。运动联调前还需提供不可达、阻塞、失定位、断网及急停的实际反馈，并说明谁在车旁负责急停。电量百分比未知时传 null。

**相机、YOLO 与语义地图负责人**请提供相机标定与配准记录、坐标和单位说明、支持的类别和区域别名，以及带 object_id、category、region、confidence、frame、observed_at、map_version 的语义查询样本。至少包括无匹配、单个、多个、移动或消失四种情况。请约定 generate_navigation_goal 由哪个端侧节点为当前对象生成可达位置，并在执行前复核。云端日常对接使用摘要，调试图像或录包按需另交。

**你交回给队友**的是两个 HTTP 路径、请求/结果字段、12 个工具约定和验收命令。请组内指定一人负责板端 Gateway 的 ROS 适配。日常调试可通过 Tailscale SSH；正式通信由设备向云端发起 HTTPS 请求。

## 在本机运行你的部分

从仓库根目录执行。命令行 Agent 使用 Python 3.10 及以上版本的标准库；完整工作台及其图片测试还需要安装上面的 Pillow 依赖。

```powershell
python -m unittest discover -s cloud_agent -p "test_*.py" -v
python -m cloud_agent --example
```

示例用显式意图驱动内存中的会议室地图。输出 mode=simulation、按顺序调用的工具、参数及最终状态。要测试自然语言理解，将服务商支持工具调用的 Chat Completions **完整地址**设为 SENSE_MODEL_URL，设置 SENSE_MODEL 为模型名、SENSE_MODEL_KEY 为服务商密钥。可从已有环境变量注入密钥；日志只需保存任务、参数和结果。

```powershell
$env:SENSE_MODEL_URL = "https://你的服务商域名/v1/chat/completions"
$env:SENSE_MODEL = "你的模型名"
$env:SENSE_MODEL_KEY = $env:TEAM_MODEL_KEY
python -m cloud_agent "探索会议室，找到会议桌并到桌旁"
```

有模型时上述命令测试“真实模型 + 模拟 Gateway”；--example 完全离线。模型只返回 select_task 的受限字段，确定性编排负责查状态、选择允许的工具、检查回执和报告结果。可用 --task state 等显式意图独立测试 Gateway。默认 Gateway 为模拟器，接真实服务须加 --gateway。

## 在香橙派上验证一次真实状态查询

先通过 Tailscale 确认板子在线并核验 SSH 主机指纹，使用本人获准的 SSH 登录方式。以下探针在 SSH 会话中用板上已有的 python3 从标准输入执行，退出即结束。它只读取主机名、架构、内核、采样时间及 ROS 环境文件是否存在。定位和安全监督返回 null。此步骤能验证基础请求往返，ROS 话题状态和运动能力要由正式 Gateway 证明。

本组于 2026-11-25 14:27（北京时间）完成一次实机只读验收。云端侧程序运行在 Windows 电脑，使用结构化 state 意图。香橙派返回 SUCCESS，请求编号 7f5fb451-c6b7-46ab-98fc-e772a693914e，系统 Ubuntu 22.04.5 LTS、架构 aarch64。探针确认 Humble 环境文件以及 chassis_driver、astra_camera_driver 两个源码目录存在。定位有效性与安全就绪状态均为 null。本次验收范围是端云通信与状态读取，后续另验模型服务和车端运动闭环。

单窗口验收可以在 Windows PowerShell 的仓库根目录运行下面一条命令。它会启动本机临时 Agent，打开经过主机密钥校验的 SSH 连接，自动发起 get_robot_state，在本机保存带 request_id 的真实回执。文件名须是尚未使用的路径；把 SSH 目标换成组内核验的值。

```powershell
python -m cloud_agent.readonly_link 用户名@板子的Tailscale地址 --check --output ../board-check.json
```

要展示自己输入指令的过程，可按以下步骤打开两个窗口。

1. 在 Windows PowerShell 的仓库根目录运行下面三行。第二行打开继承临时令牌的窗口 B，当前窗口 A 留给 Agent。

   ```powershell
   $env:SENSE_GATEWAY_TOKEN = python -c "import secrets; print(secrets.token_urlsafe(32))"
   Start-Process powershell -WorkingDirectory (Get-Location).Path
   python -m cloud_agent --gateway
   ```

2. 在窗口 B 运行以下命令，把参数换成组内核验过的 SSH 目标。SSH 将板端回环端口 18787 转发到电脑回环端口 8787。两端口均可用 CLI 参数调整。

   ```powershell
   python -m cloud_agent.readonly_link 用户名@板子的Tailscale地址
   ```

3. 在窗口 A 的提示符输入 /state。如果配置了模型，也可以输入“查看小车现在的状态”。确认 mode=gateway、status=SUCCESS、source=readonly_host_probe，核对 hostname 与 observed_at。探针处理一次请求就退出。若超时，请依次核对 board 在线状态、SSH 主机指纹和登录结果、反向端口转发权限、两窗口令牌，以及 A 是否在 B 启动前开始监听。

## 完整 Gateway 怎么对接

在有证书的云主机运行下列命令。环境变量配置和本机一致。板端验证云端证书，使用同一个单设备令牌。另一个部署办法是让 Agent 监听回环，由同机 HTTPS 反向代理转发这两个路径。

```bash
python3 -m cloud_agent --gateway --host 0.0.0.0 --port 8787 --certfile /path/fullchain.pem --keyfile /path/privkey.pem --wait-seconds 180
```

1. 板端发送 POST /v1/poll，JSON 为 {}。两个接口都带 Content-Type: application/json 和 Authorization: Bearer 加令牌。空闲时收到 {"command":null}，间隔一段时间再轮询。
2. 有请求时，command 包含 request_id、tool、arguments、expires_at（含时区）。板端核验白名单、参数、有效期、处理过的 ID、当前地图和本地安全状态。运动前由 Safety Supervisor 最终准入。
3. 板端向 POST /v1/result 提交同一 request_id、status 和 data 对象。同步查询直接返回 SUCCESS。长任务接受后返回 RUNNING 和 data.task_id；下次进度查询以 task_id 对应同一个本地 Action。
4. HTTP 200 加 accepted=true 表示回执收到。相同回执可重发；冲突回执为 409，已过期的在保留窗口内为 410。一次请求只交付一次，已领取而回执丢失时云端报告 TIMEOUT 和 execution_unknown=true，由板端核实执行状态。服务内存保存单设备进行中的请求与最近回执；重启后的任务恢复依赖板端任务记录。

| 工具 | 云端参数 | 板端 SUCCESS 或 RUNNING 的关键数据 |
|---|---|---|
| get_robot_state | {} | 实测状态、safety_ready、localization_valid；只有两者均为 true 才接受云端运动流程 |
| get_map_summary | {} | map_version、覆盖摘要 |
| query_semantic_map | category、region 可选 | objects 列表和 map_version；每个对象含唯一 object_id |
| detect_objects | region 可选 | 当前观测的目标摘要 |
| request_reobservation | region | 重观测结果或实际状态 |
| start_exploration | region 可选 | 完成返回 SUCCESS；进行中返回 RUNNING 与 task_id |
| get_exploration_status | task_id 可选 | 公开查询可给总体进度；指定任务时回显同一 task_id |
| pause_exploration | {} | 端侧实际暂停结果 |
| generate_navigation_goal | object_id、map_version | goal_id、frame、带时区 timestamp、map_version、reachable；本地保管位姿 |
| navigate_to_pose | 上述 goal_id、frame、timestamp、map_version | 本地复核地图、有效期和可达性后执行，返回结果或 task_id |
| get_navigation_status | task_id | 同一 task_id 的 RUNNING、SUCCESS 或失败原因 |
| stop_robot | {} | 停车结果；云端停止请求优先，本地急停始终由现场独立处理 |

多目标时在交互窗口输入 /choose 加候选 object_id。长任务可设置 --wait-seconds 等待并自动续查，超出预算后用 /status explore 任务编号 或 /status navigate 任务编号检查原动作。RUNNING 表示已受理。定位丢失、地图过期、目标不可达分别返回 LOCALIZATION_LOST、STALE_MAP、UNREACHABLE，由云端显示恢复建议。已经发出的运动请求超时后不会自动重发。

## 提交与演示顺序

先保存离线测试输出，再保存真实模型对几条指令的解析结果，最后保存板端真实状态往返。组内具备本地导航后再记录完整任务、停止、断网与过期地图案例。开发改动都在 cloud_agent/，通过功能分支和合并请求交付；板端负责人按组内计划部署正式 Gateway。截图、答辩与报告中注明运行模式、设备、代码提交及测试时间。
