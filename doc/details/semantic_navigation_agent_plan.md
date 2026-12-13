# 自然语言语义导航与云端 Agent 实现方案

编写日期：2026-12-09。范围：在现有 SENSE 上实现“导航到会议桌旁”等语义指令、云端任务编排和可取消的本地执行。本文为设计方案，不表示相关功能已经部署或通过实车验证。

## 1. 现状与边界

| 已有资产 | 现状与可复用部分 | 还缺什么 |
|---|---|---|
| `cloud_agent/intent.py`、`agent.py` | 模型只能选择受约束的 `select_task`；代码已实现查询、多个对象选择、目标生成和异步状态等工作流 | 当前不是 LangGraph；模型不能生成坐标或直接下发运动 |
| `cloud_agent/transport.py` | 标准库 HTTP 服务、单机器人拉取 `/v1/poll` 和 `/v1/result`、令牌、截止时间、单次投递及超时执行未知 | 当前内存态、单待处理请求；不是 FastAPI，也不是持久化的 ROS 桥；不能宣称端到端恰好一次 |
| `sense_slam/semantic/semantic_map_node.py` | YOLOv8n、RGB-D 投影、TF、跨帧关联、RTAB-Map 关键帧优化；`/semantic_map/objects` 发布 JSON | 示例 `save/maps/20261209_135553_251469/semantic_map.json` 包含 `id/category/map_xyz_m/confidence/observations/last_stamp_ns`，无物体尺寸、语义房间或稳定跨运行 ID；不能把点当作边界 |
| `chassis_driver/autonomous_explore.py` | 基于深度图的局部避障、访问栅格、后向扫描检查、速度命令和停止逻辑 | 访问网格不是占据地图；不是 Frontier、全局导航或通用 Action。不能将其包装后声称可到达任意语义目标 |
| SLAM 和底盘 | `/map`、`map→odom→base_link`、深度、`/scan`、`/odom`；底盘 `/cmd_vel` 超时默认 0.5 s，速度上限配置 0.2 m/s、0.5 rad/s | 定位有效性、独立安全监督、命令仲裁、真实可达性和闭环目标执行均需实现并验证 |

示例类别有 chair、suitcase、bottle。当前模型是否能检测会议桌、现有 map 中是否有该实例均未证明；`会议桌` 不是可从 `dining table` 自动推断的事实。须通过类别扩充、人工标注别名/命名或重新观测建立可信对应；无法确定时澄清，不能虚构。

## 2. 总体架构与职责

```text
用户 → FastAPI Agent Gateway → Pydantic 校验 → LangGraph 状态机
  → 现有 pull 协议 /v1/poll、/v1/result → 机器人端 bridge
  → 语义查询/安全目标生成 → NavigateSemantic ROS 2 Action
  → Nav2 ComputePathToPose + NavigateToPose → 命令仲裁/安全监督 → /cmd_vel
  ← 状态、反馈、终态、审计及取消 ← 各层
```

云端只决策要找谁和任务流程，不直接提供或修改速度、底盘参数或绕过本地检查。机器人端是坐标、地图、可达性、最终运动和紧急停止的权威。初版复用现有拉取协议，不要求机器人对公网开放入站端口；FastAPI 先兼容现有协议，再替换 `transport.py`，并保留现有测试。采用 ROS 2 Humble、Python 3.10 兼容的依赖锁定；Nav2、LangGraph、FastAPI、Pydantic 的具体版本在目标环境安装测试后锁定，不预设机器已经安装。

## 3. 数据契约和地图一致性

1. 引入 `map_epoch`：SLAM 会话/地图重建或重定位至不同地图时生成 UUID，持久保存。`geometry_revision` 在回环优化导致地图几何改变时递增；`semantic_revision` 在对象增删或坐标/标签变化时递增。实时占据栅格按单调序列 `grid_revision` 更新。四者含义不同，不能把频繁更新的 `/map` 每帧当作新地图，也不能将现有 `map_version` 直接理解为几何不变。
2. 适配器订阅 `/semantic_map/objects`，解析实际消息并保留 `map_version`；对每个 `(map_epoch, id)` 生成会话内 `object_id`。ID 仅在同一 epoch 有效，重启后重新绑定，禁止凭相同整数复用。需通过实测确认实时 JSON 的结构及发布 QoS，兼容导出文件的字段映射；无时间戳或坐标非有限数时拒绝进入导航索引。
3. 标准对象：`object_id, category, aliases, region_id?, position{x,y,z}, frame_id=map, confidence, observations, last_observed_at, map_epoch, geometry_revision, semantic_revision`。`region_id` 和别名来自人工维护的地图版本绑定表，默认未知；用户命名或同义词须有可追溯来源。不得从模型直接写入权威表。
4. 同时采集占据图、语义对象和 TF 的版本与采样时间，生成不可变查询快照；采用锁或单线程执行器原子替换。回环、epoch 变更时撤销未执行目标并重新计算；执行中地图变化由本地继续安全监测，几何突变、定位失效或目标位置偏移超阈值时取消、停车并返回 `STALE_MAP`。阈值经数据标定；时间使用 ROS 时钟并检查仿真时钟回跳，超时计时用单调时钟。

## 4. 自然语言到语义对象

Pydantic 定义 `TaskIntent`：`task` 枚举，`category`、`region`、`reference` 可选，拒绝额外字段，限制长度与数值范围。沿用现有模型工具调用及 `intent.validate` 行为，模型只产生结构化意图；失败、额外约束、未授权动作统一 `clarify`。词典先精确匹配规范名和人工验证别名，再按区域过滤；模糊文本匹配仅用于提出候选，不自动断言身份。

查询过滤：类别匹配、epoch 一致、坐标有效、观察次数和置信度达到配置阈值，按距离、最近观测和质量排序；这些分数用于展示，不将 YOLO 置信度当作定位概率。多目标情况下返回 ID、区域（已知时）、相对距离和观察时间，由用户明确选择；无需根据得分差猜测。没有结果时区分 `NOT_FOUND`、类别不支持、数据过期和区域未知；只在指令授权查找/探索时调用探索，普通“导航到”不隐式探索。旧对象先请求重观测，未确认前禁止运动。

## 5. 安全目标位姿：具体算法

输入同一快照的对象中心 p、`/map` 占据栅格、机器人当前 map 位姿、footprint、多边形安全裕量和机器人运动模型。地图原点可能旋转：先用 origin 的逆 SE(2) 变换世界坐标，再除 resolution 并 floor 得索引，越界拒绝；未知栅格按不可通行处理。占据阈值使用配置，与 Nav2 costmap 一致。

1. 对障碍做距离变换（Euclidean distance transform）得到每格离最近障碍的距离；候选快速过滤采用外接圆半径加裕量。再使用 footprint 多边形逐姿态碰撞检查；外接圆过保守时可直接采用多边形。动态障碍以本地 costmap 最新观测覆盖静态图，不能只用离线 JSON。
2. 对点状语义物体不能推算桌面外轮廓。优先由深度点云/分割生成带时间戳的二维物体占据区域 B，或由人工标注多边形；没有 B 时只能以经现场标定的类别保守半径和不确定度扩张构造 B，未配置则返回 `INSUFFICIENT_GEOMETRY`。若目标点在桌面中央而地面栅格看不到桌面边缘，禁止凭固定半径直接执行。
3. 在 B 外侧等距离轮廓上采样候选 q，距离区间 `[d_min,d_max]`（为物体边缘到机器人 footprint 的净间距）；初始示例 0.4–0.8 m、角步长 15°，均为待测参数。朝向 `atan2(p_y-q_y,p_x-q_x)`，检查落在已知空闲区、完整 footprint 碰撞、距 B 净间距及最近传感数据有效性。可选视线检查使用 Bresenham 栅格射线，允许末端落入 B，不穿越其他障碍。
4. 对每个候选调用 Nav2 `ComputePathToPose`；成功路径还需验证同一地图版本、路径足迹、终点误差和有限数。路径空、超时、规划器未就绪均不是可达证明。评分示例 `J=1.0 L + 0.5/(clearance+0.05) + 0.3 |wrap(yaw-yaw_robot)|`，单位和权重需实验标定；仅在全部安全硬约束通过的候选中取最小 J。没有候选返回 `UNREACHABLE`，不得退化为物体中心。
5. 本地保存 `goal_id → {object_id, pose, epoch, revisions, expires_at, footprint_hash}`；对云端仅返回 ID、frame、带时区时间、版本、reachable。执行前重新校验缓存、身份、时效、对象位置、定位和最新 costmap，并重新规划；拒绝过期目标。缓存 TTL 初值 10 s，现场调优。规划和真正执行之间存在时间差，运行时仍必须检查。

## 6. 本地导航、探索及安全

建议新增 `sense_navigation`（ament_python）与接口包 `sense_interfaces`：机器人桥封装 `NavigateSemantic.action`，goal 包含 `goal_id/map_epoch`，feedback 含阶段、剩余路径长度、当前位姿及原因，result 包含终态、最终位姿及版本。桥执行 `NavigateToPose` 并映射 feedback、取消和结果；一个机器人同时最多一个运动任务。先确认底盘是否差速/阿克曼及转弯约束；据此选择 Nav2 控制器和规划器，测试曲率与 footprint，不能默认原地转向可行。目标到达需位置、朝向误差及低速稳定持续一段时间，使用 Nav2 结果和本地里程计共同验证，不以“已接受 goal”等同到达。

全局规划推荐 Nav2 的 NavFn（栅格 Dijkstra/A*，适合可原地转向底盘）或受运动学约束的 Smac Hybrid-A*；仅在实际底盘可执行相应轨迹时选用。局部控制采用与运动学匹配的 Nav2 控制器，实时避障、重规划次数和时间有上限。规划失败或阻塞时停下并报告，不无限恢复。RTAB-Map 建图/定位模式、costmap 输入和 TF 发布者须在 launch 中固定，避免多个节点发布同一 TF。

探索可后续实现 Frontier：已知空闲栅格中与未知栅格四邻接者为边界，八邻接聚类，丢弃过小簇；选靠近簇中心的已知空闲候选，应用相同 footprint 和 Nav2 可达检查。以信息增益（候选视野内未知格数）减路径代价排序；限制总时间、距离和重试次数，发现目标或停止后取消。现有 `autonomous_explore` 为独立实验行为，不可在 Nav2 同时运行。首版若尚无 Frontier Action，返回 `UNSUPPORTED`，不要把现有局部漫游冒充该能力。

所有速度来源先进入唯一仲裁器，再经过独立 safety supervisor 输出到底盘 `/cmd_vel`；探索与 Nav2、遥控互斥，急停优先。深度/扫描、里程计、TF、定位、控制器心跳超时或碰撞风险立即置零并锁定，恢复须显式满足条件。停车距离使用 `d_stop = v*t_reaction + v²/(2*a_brake) + margin`，考虑传感器盲区和 footprint；`a_brake`、时延、盲区必须实测，不能直接将现有实验配置视为安全认证。硬件急停独立于云端与 ROS。取消需异步等待 Nav2 接受取消并确认速度为零；超时报告 `STOP_UNCONFIRMED`，本地持续零速度，不能报告已停止。

## 7. LangGraph、Gateway 和 Action 状态

图节点：`parse → validate → snapshot/query → clarify 或 choose → readiness → generate_goal → execute → monitor → finish`；授权探索时从 query 的无结果分支进入 `explore → query`。每条边的上限包括模型重试、探索次数、规划次数和总截止时间；失败显式分类，不让 LLM 在循环中自行增加预算。图状态至少有 `request_id, intent, object_id, map_epoch, revisions, goal_id, task_id, deadline, status, trace`。清晰区分 `ACCEPTED/RUNNING/SUCCEEDED/FAILED/CANCELLED/STOP_UNCONFIRMED/UNKNOWN`；网络超时为 UNKNOWN，查询同一任务对账，不重新发运动命令。

外部 API 建议 `POST /api/tasks`（指令、客户端幂等键，返回 task_id）、`GET /api/tasks/{id}`、`POST /api/tasks/{id}/cancel`，已有 `/v1/poll` 与 `/v1/result` 兼容。控制接口需身份认证、TLS、请求大小/频率限制；模型输出和 HTTP 数据分别 Pydantic 严格校验。设备身份与用户权限分离、令牌从环境或密钥存储读取，不写入日志。任务记录与命令投递记录存 SQLite WAL 或其他持久存储，事务记录幂等键、request_id、设备、参数哈希、状态、版本与时间；同一键不同参数返回冲突。

桥在执行前持久记录 request_id 与执行状态，重复请求只返回已知结果；重启后先核对 ROS Action 和底盘状态，不确定则 UNKNOWN 并停车。由于进程可能在动作启动与落盘之间崩溃，不能仅靠数据库声称 exactly-once；使用稳定 task_id、动作状态对账和保守停止降低风险。现有 Broker 单次投递、超时后 `execution_unknown` 的语义必须保留。停止通道需独立于普通任务队列和阻塞的 poll，不能仅依赖云连接；本地急停始终有效。

状态码约定：`INVALID_ARGUMENT`、`AMBIGUOUS`、`NOT_FOUND`、`PERCEPTION_LOW`、`INSUFFICIENT_GEOMETRY`、`STALE_MAP`、`LOCALIZATION_LOST`、`UNREACHABLE`、`BLOCKED`、`TIMEOUT`、`CANCELLED`、`STOP_UNCONFIRMED`、`UNKNOWN`。每个终态包含可读原因与可采取的下一步；未经用户授权不自行重启运动。

## 8. 建议改动与交付顺序

1. **契约与只读接入**：新增 `sense_interfaces`、机器人语义查询适配器、版本管理及类别/区域配置；先录制真实 topic 校验消息和时间、QoS、TF，建立 fixture。保留 `cloud_agent` 现有模拟与只读链路。
2. **本地运动基础**：安装并配置 Nav2，明确定位模式、footprint、costmap、命令仲裁和独立安全监督；实现可取消 Action。仅仿真/架空验证后进入低速场地。
3. **目标生成**：实现 B 的来源、距离变换、候选采样、碰撞检查及 Nav2 可达性验证；对版本和时效进行失效处理。
4. **云端编排**：引入 Pydantic/FastAPI/LangGraph，迁移既有 `agent.py` 规则为有界节点，兼容现有传输接口；补持久化与重启对账。查询、澄清、取消先于运动功能联调。
5. **探索及增强**：按授权实现 Frontier；补充会议桌类别和区域标注、物体边界估计及重观测能力。最后才接完整自然语言闭环。

## 9. 验证与验收

| 层次 | 必测场景和通过条件 |
|---|---|
| 解析与协议 | 非法字段、歧义、提示注入、模型超时均不产生运动；同幂等键同参数复用，冲突拒绝；原有 `python3 -m unittest discover -s cloud_agent -p 'test_*.py' -v` 继续通过 |
| 语义和坐标 | 用真实 rosbag 对齐 RGB-D、TF、回环前后对象；已知地标测坐标误差；不同 epoch 不复用 ID；区域未知及类别不支持如实返回 |
| 几何与规划 | 测旋转地图原点、地图边缘、未知格、狭窄通道、多边形 footprint、无物体轮廓、目标在障碍内部、回环改图；所有返回目标均可复核足迹和实际规划路径 |
| 联调与故障 | 延迟/断网、重复投递、桥和服务重启、目标过期、定位丢失、深度/激光中断、动态障碍、取消超时；未知执行不重复启动，运动故障本地停车且状态可对账 |
| 实车 | 架空→空旷封闭场地低速→有人监督的障碍场景；记录路径、最小净距、停止距离、时间戳和终态。量化门槛由测量车体、传感器及制动后确定并签署，未达标不进入下一阶段 |

最终端到端示例：“导航到会议桌旁” → 解析 `navigate/category=会议桌` → 词典及地图查询 → 多个桌子则用户选 ID → 可信边界及局部地图产生安全候选 → Nav2 验证 → Action 执行 → 反馈与物理停止确认。会议桌无可信标签、轮廓、可达路径或定位任一缺失，返回相应原因而非驶向估计点。
