"""LangGraph task routing and an in-process, single-robot task registry."""

import asyncio
from dataclasses import dataclass, field
from datetime import datetime, timezone
import logging
from time import monotonic
from typing import TypedDict
from uuid import uuid4

from langgraph.graph import END, START, StateGraph

from .contracts import Intent, Waypoint, normalized
from .model import ModelUnavailable
from .operation_log import OperationLog
from .ros.ros_bridge import RobotError

LOG = logging.getLogger(__name__)
CATEGORIES = {"椅子": "chair", "瓶子": "bottle", "水瓶": "bottle", "行李箱": "suitcase",
              "电视": "tv", "沙发": "couch", "餐桌": "dining table", "书": "book",
              "电脑": "laptop", "马桶": "toilet", "火车": "train", "杯子": "cup"}
ACTIVE = {"PARSING", "CONFIRM", "RUNNING", "CANCELLING"}


@dataclass
class Task:
    instruction: str
    id: str = field(default_factory=lambda: str(uuid4()))
    created_at: str = field(default_factory=lambda: datetime.now(timezone.utc).isoformat())
    status: str = "PARSING"
    message: str = "正在解析指令。"
    intent: Intent | None = None
    data: dict = field(default_factory=dict)
    candidates: dict[str, Waypoint | None] = field(default_factory=dict)
    version: str | None = None
    expires: float = 0
    explored: bool = False
    cancel: asyncio.Event = field(default_factory=asyncio.Event)
    runner: asyncio.Task | None = None
    operation_log: OperationLog | None = field(default=None, repr=False)

    def record(self, event, **fields):
        if self.operation_log is not None:
            self.operation_log.write(event, task_id=self.id, **fields)

    def record_status(self):
        summary = {key: self.data[key] for key in ("map_version", "matched_count", "active_task_id")
                   if key in self.data}
        if "options" in self.data:
            summary["target_ids"] = [option["id"] for option in self.data["options"]]
        self.record("task.status", status=self.status, message=self.message, **summary)

    def finish(self, status, message, **data):
        self.status, self.message, self.data = status, message, data
        self.candidates = {}
        self.record_status()

    def public(self):
        return {
            "id": self.id, "instruction": self.instruction, "created_at": self.created_at,
            "intent": self.intent.model_dump(exclude_none=True) if self.intent else None,
            "status": self.status, "message": self.message, "data": self.data,
        }


class GraphState(TypedDict, total=False):
    task: Task
    target: Waypoint | None


class Tasks:
    def __init__(self, robot, classifier, waypoints, operation_log=None):
        self.robot, self.classifier, self.waypoints = robot, classifier, waypoints
        self.operation_log = operation_log
        self.tasks = {}
        self.active_motion = None
        self.closed = False

        graph = StateGraph(GraphState)
        graph.add_node("parse", self.parse)
        graph.add_node("read", self.read)
        graph.add_node("resolve", self.resolve)
        graph.add_node("execute", self.execute)
        graph.add_node("recover", self.recover)
        graph.add_conditional_edges(START, lambda state: "execute" if "target" in state else "parse",
                                    ["execute", "parse"])
        graph.add_conditional_edges("parse", self.route, ["read", "resolve", END])
        graph.add_edge("read", END)
        graph.add_edge("resolve", END)
        graph.add_conditional_edges("execute", self.after_execution, ["resolve", "recover", END])
        graph.add_edge("recover", END)
        self.graph = graph.compile()

    def refresh(self, task):
        if task.status == "CONFIRM" and monotonic() >= task.expires:
            task.finish("EXPIRED", "确认已过期，请重新下达指令。")
        return task

    def add(self, instruction):
        for task in self.tasks.values():
            self.refresh(task)
        if self.closed or sum(task.status == "PARSING" for task in self.tasks.values()) >= 6:
            raise RobotError("BUSY", "当前请求较多，请稍后再试。")
        if len(self.tasks) >= 200:
            old = next((key for key, item in self.tasks.items() if item.status not in ACTIVE), None)
            if old is None:
                raise RobotError("BUSY", "待处理任务数量已达上限。")
            del self.tasks[old]
        task = Task(instruction, operation_log=self.operation_log)
        self.tasks[task.id] = task
        task.record_status()
        task.runner = asyncio.create_task(self.run({"task": task}))
        return task

    async def run(self, state):
        task = state["task"]
        try:
            await self.graph.ainvoke(state)
        except ModelUnavailable as exc:
            if not task.cancel.is_set():
                task.finish("MODEL_ERROR", str(exc))
        except Exception:
            LOG.exception("Workflow failed for task %s", task.id)
            task.finish("ERROR", "工作流异常。请查看板端日志和机器人状态。")
        finally:
            if self.active_motion is task:
                self.active_motion = None

    async def parse(self, state):
        task = state["task"]
        task.record("task.step", step="parse_instruction")
        intent = await self.classifier.classify(task.instruction)
        if not task.cancel.is_set():
            task.intent = intent
            task.record("task.step", step="intent_parsed", intent=intent.model_dump(exclude_none=True))
        return {}

    def route(self, state):
        task = state["task"]
        if task.cancel.is_set():
            return END
        return "read" if task.intent.task in {"state", "map", "stop", "clarify"} else "resolve"

    async def read(self, state):
        task = state["task"]
        task.record("task.step", step="read", intent=task.intent.task)
        if task.intent.task == "stop":
            active = self.stop(exclude=task)
            if active:
                task.finish("SUCCESS", "已请求取消板端任务，请查看动作终态。", active_task_id=active.id)
            else:
                task.finish("SUCCESS", "已清除待确认任务，当前没有 Agent 发起的运动。")
        elif task.intent.task == "clarify":
            task.finish("NEEDS_CLARIFICATION", "请说明是查看、查找、探索还是前往，并给出明确目标。")
        else:
            task.finish("SUCCESS", "已读取板端状态。", **self.robot.status())
        return {}

    @staticmethod
    def offer(task, version, targets, message):
        candidates = {point.id: point for point in targets} if targets else {"explore": None}
        options = [
            {"id": key, "label": f"导航到 {target.label}", "region": target.region} if target
            else {"id": key, "label": "探索当前地图，最多 30 秒"}
            for key, target in candidates.items()
        ]
        task.finish("CONFIRM", message, map_version=version, options=options)
        task.version, task.expires = version, monotonic() + 90
        task.candidates = candidates

    async def resolve(self, state):
        task = state["task"]
        if task.cancel.is_set():
            return {}
        intent = task.intent
        task.record("task.step", step="resolve_targets", intent=intent.task, after_exploration=task.explored)
        semantic, source = self.robot.snapshot()
        if semantic is None:
            task.finish("NO_MAP", "暂时没有可查询的语义地图。")
            return {}
        version = semantic.map_version
        if task.explored and version != task.version:
            task.finish("STALE_MAP", "探索期间地图版本已切换，请重新下达指令。")
            return {}

        category = normalized(intent.category or "")
        region = normalized(intent.region or "")
        configured = self.waypoints.waypoints if version == self.waypoints.map_version else []
        targets = [p for p in configured if category in {normalized(label) for label in [p.label, *p.aliases]}
                   and (not region or p.region and normalized(p.region) == region)]
        region_ids = {p.object_id for p in configured if p.region and normalized(p.region) == region}
        objects = [obj for obj in semantic.objects
                   if normalized(obj.category) == CATEGORIES.get(category, category)
                   and (not region or obj.id in region_ids)]
        objects.sort(key=lambda obj: (obj.confidence, obj.observations), reverse=True)
        data = {"map_version": version, "source": source, "matched_count": len(objects),
                "objects": [obj.model_dump() for obj in objects[:20]],
                "waypoints": [{"id": p.id, "label": p.label, "region": p.region} for p in targets]}
        kind = intent.task
        if kind == "query" or kind == "find" and (objects or targets or task.explored):
            if objects or targets:
                task.finish("SUCCESS", "已找到匹配的记录。", **data)
            else:
                task.finish("NOT_FOUND", "地图中未找到符合条件的记录。", **data)
        elif targets and kind in {"navigate", "find_and_navigate"} and source == "live":
            self.offer(task, version, targets, "请选择并确认要前往的停靠点。")
        elif kind in {"navigate", "find_and_navigate"} and (kind == "navigate" or objects or task.explored):
            task.finish("NO_WAYPOINT", "当前实时地图没有匹配的已标注停靠点。", **data)
        elif region:
            task.finish("NEEDS_CLARIFICATION", "没有可验证的区域探索边界。可以明确请求探索当前地图。", **data)
        elif source != "live":
            task.finish("STALE_MAP", "只有已保存的地图记录，请先启动实时建图和语义发布。", **data)
        else:
            self.offer(task, version, [], "请确认是否开始限时探索。")
        return {}

    def confirm(self, task, target_id):
        if self.closed or task.status != "CONFIRM" or target_id not in task.candidates:
            raise RobotError("INVALID_SELECTION", "任务已过期，或所选目标不在待确认列表。")
        if self.active_motion:
            raise RobotError("BUSY", "已有运动任务，请先结束当前任务。")
        if not self.robot.enabled:
            raise RobotError("MOTION_DISABLED", "板端尚未启用运动，确认请求未下发。")
        self.active_motion = task
        task.status, task.message = "RUNNING", "正在检查板端状态并提交 Action。"
        task.data = {"map_version": task.version}
        task.record_status()
        task.runner = asyncio.create_task(self.run({"task": task, "target": task.candidates[target_id]}))

    async def execute(self, state):
        task, target = state["task"], state["target"]
        task.record("task.step", step="execute", target_id=target.id if target else "explore")
        loop = asyncio.get_running_loop()

        def update(data):
            if task.status == "RUNNING":
                phase = data.get("phase")
                if phase and phase != task.data.get("phase"):
                    task.record("task.step", step="action_progress", phase=phase)
                task.data = {"map_version": task.version, **data}

        try:
            result = await self.robot.execute(task.version, target, task.cancel,
                                              lambda data: loop.call_soon_threadsafe(update, data))
        except RobotError as exc:
            task.finish(exc.status, exc.message, map_version=task.version)
            return {}
        task.finish("SUCCESS", "已到达标注停靠点。" if target else result.reason, map_version=task.version)
        if target is None:
            task.explored = True
        return {}

    @staticmethod
    def after_execution(state):
        task = state["task"]
        if task.status == "SUCCESS":
            return "resolve" if state["target"] is None and task.intent.task in {"find", "find_and_navigate"} else END
        return "recover"

    async def recover(self, state):
        task = state["task"]
        guidance = {"STALE_MAP": "刷新实时地图后重新下达指令。",
                    "LOCALIZATION_LOST": "在板端检查 TF 和 SLAM。",
                    "ACTION_UNAVAILABLE": "检查板端 ROS Action 服务。",
                    "UNKNOWN": "请在现场核实动作和车轮状态。",
                    "STOP_UNCONFIRMED": "请用本地安全控制停止车体并核实。"}
        if task.status in guidance:
            task.data["next"] = guidance[task.status]
            task.record("task.step", step="recovery_guidance", status=task.status, message=task.data["next"])
        return {}

    def cancel(self, task):
        if task.status in {"RUNNING", "CANCELLING"}:
            task.cancel.set()
            if task.status == "RUNNING":
                task.status, task.message = "CANCELLING", "已请求取消，正在等待板端确认。"
                task.record_status()
        elif task.status in {"PARSING", "CONFIRM"}:
            task.cancel.set()
            task.finish("CANCELLED", "已取消尚未下发的任务。")

    def stop(self, exclude=None):
        for task in self.tasks.values():
            if task is not exclude:
                self.cancel(task)
        return self.active_motion

    async def close(self):
        self.closed = True
        self.stop()
        runners = [task.runner for task in self.tasks.values() if task.runner and not task.runner.done()]
        await asyncio.gather(*runners, return_exceptions=True)

