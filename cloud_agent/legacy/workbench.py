"""Local dashboard data and isolated task runs against the teaching gateway."""

from datetime import datetime
import json
import os
from pathlib import Path
import re

from .agent import run_until
from .demo import DemoGateway
from .intent import interpret


INTEGRATIONS = (
    ("map", "教室地图", "建图组提供占据栅格、分辨率、原点、坐标系和地图版本。"),
    ("pose", "小车位姿", "建图组提供地图坐标系中的位置、朝向、时间戳与定位状态。"),
    ("camera", "实时相机", "视觉组提供带采集时间的 RGB 帧与对应的图像尺寸。"),
    ("yolo", "YOLO 检测", "视觉组提供同帧检测框、类别、置信度；地图目标另附物体 ID 和地图位置。"),
    ("navigation", "真车导航", "导航组提供各排的过道停靠点、导航接口、任务进度和停止回执。"),
)

# Offline presets are also part of the public UI contract. The full instruction,
# rather than an arbitrary tool name sent by the browser, selects the workflow.
PRESETS = (
    ("state", "小车状态", "查看小车状态", {"task": "state"}),
    ("blackboard", "寻找黑板", "帮我找到教室里的黑板", {"task": "find", "category": "黑板", "region": "教室"}),
    ("third_row", "去第三排", "去第三排左侧过道", {"task": "navigate", "category": "过道停靠点", "region": "第三排左侧"}),
    ("classroom_demo", "会议桌导航示例", "探索会议室，找到会议桌并到桌旁",
     {"task": "find_and_navigate", "category": "会议桌", "region": "会议室"}),
)
ROS_NAME = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")


def load_snapshot(path=None):
    """Read an explicit local inspection receipt, returning only display fields."""
    if path is None:
        return None
    try:
        with Path(path).open("rb") as source:
            raw = source.read(1_048_577)
        if len(raw) > 1_048_576:
            raise ValueError
        receipt = json.loads(raw)
        if (receipt["complete"] is not True or type(receipt["exit_code"]) is not int
                or receipt["exit_code"] != 0):
            raise ValueError
        data = receipt["result"]
        stamp = datetime.fromisoformat(data["time"].replace("Z", "+00:00"))
        if stamp.utcoffset() is None:
            raise ValueError
        host, domain = data["host"], data["domain"]
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,253}", host) or not re.fullmatch(r"[0-9]{1,3}", domain):
            raise ValueError
        if not isinstance(data["nodes"], list) or not isinstance(data["samples"], dict):
            raise ValueError
        nodes = [node["name"] for node in data["nodes"]]
        if not all(ROS_NAME.fullmatch(name) for name in nodes):
            raise ValueError
        samples = {}
        for topic, stats in data["samples"].items():
            if not ROS_NAME.fullmatch(topic) or not isinstance(stats, dict):
                raise ValueError
            if "error" in stats:
                continue
            count = stats["messages"]
            if type(count) is not int or count < 0:
                raise ValueError
            samples[topic] = count
        return {"observed_at": stamp.isoformat(), "host": host, "domain": domain,
                "nodes": nodes, "samples": samples}
    except (OSError, TypeError, KeyError, ValueError, AttributeError, RecursionError) as exc:
        raise ValueError("无法载入巡检记录，请选择一次成功完成、包含节点和采样计数的巡检 JSON。") from exc


def _model_configured():
    return bool(os.environ.get("SENSE_MODEL_URL", "").strip() and os.environ.get("SENSE_MODEL", "").strip())


def workspace_info(snapshot, map_state=None):
    map_state = map_state or {}
    received = {"map": map_state.get("grid") is not None, "pose": map_state.get("pose") is not None}
    return {
        "snapshot": snapshot,
        "integrations": [{"id": key, "label": label, "status": "received" if received.get(key) else "waiting", "needs": needs}
                         for key, label, needs in INTEGRATIONS],
        "presets": [{"id": key, "label": label, "instruction": instruction}
                    for key, label, instruction, _ in PRESETS],
        "model_configured": _model_configured(),
    }


def _offline_intent(instruction):
    phrase = re.sub(r"\s+", "", instruction).rstrip("。！？!?")
    for _, _, preset, intent in PRESETS:
        if phrase == preset:
            return intent
    if re.fullmatch(r"(?:请)?(?:查询|查看|看看)(?:一下)?(?:小车|机器人|板子)(?:的)?状态", phrase):
        return {"task": "state"}
    if phrase in {"查看地图", "查询地图", "查看地图摘要"}:
        return {"task": "map"}
    if phrase in {"镜头里有什么", "镜头里都有什么", "看看镜头里有什么", "当前画面有什么", "教室里有什么"}:
        return {"task": "detect", "region": "教室"}
    target = r"(黑板|白板|课桌|桌子|会议桌|椅子|凳子)"
    match = re.fullmatch(r"(?:帮我|请)?(?:找找|找|寻找|找到)(?:一下)?(?:教室里?的?)?" + target, phrase)
    if match:
        intent = {"task": "find", "category": match[1]}
        if "教室" in phrase:
            intent["region"] = "教室"
        return intent
    match = re.fullmatch(target + r"(?:在哪|在哪里|在哪儿)", phrase)
    if match:
        return {"task": "query", "category": match[1]}
    match = re.fullmatch(r"(?:请)?(?:去|前往)(第[一二三四五六七八九十百0-9]{1,4}排)(左侧|右侧)?(?:的)?(?:过道)?", phrase)
    if match:
        return {"task": "navigate", "category": "过道停靠点", "region": "".join(match.groups(default=""))}
    return None


def run_demo_instruction(body):
    if not isinstance(body, dict) or set(body) != {"instruction"} or not isinstance(body["instruction"], str):
        raise ValueError("请提供一条文字任务指令。")
    instruction = body["instruction"].strip()
    if not 1 <= len(instruction) <= 300:
        raise ValueError("任务指令长度应为 1 至 300 个字符。")
    result = {"mode": "simulation", "instruction": instruction, "data": {}, "trace": []}
    intent = _offline_intent(instruction)
    if intent is None and _model_configured():
        try:
            intent = interpret(instruction)
        except (OSError, ValueError):
            return {**result, "status": "MODEL_ERROR", "message": "任务模型未能解析本次指令，可使用下方的离线示例。"}
    if intent is None or intent["task"] == "clarify":
        return {**result, "status": "NEEDS_CLARIFICATION",
                "message": "请说明要查询、寻找或前往哪个目标。也可以尝试“查看小车状态”或选择示例。"}

    execution = run_until(instruction, intent, DemoGateway().call)
    message = execution["message"].replace("板端", "模拟网关").replace("已收到网关反馈", "已收到模拟网关反馈")
    if execution["status"] == "NOT_FOUND":
        message = ("模拟地图中尚无这排的停靠点。待导航组提供带排号的过道目标后可接入。"
                   if intent.get("category") == "过道停靠点" else "模拟地图中未找到该物体。")
    if intent["task"] == "detect":
        message = "模拟检测返回空列表。可在图像识别页分析照片，实时检测待接入。"
    return {**result, **execution, "message": message}
