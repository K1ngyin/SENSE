"""Import a sense_slam snapshot and answer read-only queries about recorded evidence."""

from collections import Counter
from datetime import datetime, timezone
import re
import sys


# The first term is the display name. Keep distinct detector classes distinct.
CLASS_NAMES = {
    "chair": ("椅子", "座椅", "椅"),
    "stool": ("凳子", "板凳"),
    "dining table": ("桌子", "餐桌", "课桌", "会议桌", "table", "tables"),
    "desk": ("书桌", "课桌", "桌子"),
    "blackboard": ("黑板", "chalkboard"),
    "whiteboard": ("白板",),
    "suitcase": ("行李箱", "拉杆箱", "旅行箱"),
    "bottle": ("瓶子", "水瓶", "饮料瓶", "瓶"),
    "person": ("人", "行人", "people"),
    "backpack": ("背包", "书包"), "book": ("书本", "图书"),
    "laptop": ("笔记本电脑", "电脑"), "tv": ("电视", "显示器"),
    "cup": ("杯子", "水杯"), "keyboard": ("键盘",), "mouse": ("鼠标",),
    "cell phone": ("手机", "phone"), "potted plant": ("盆栽",),
    "clock": ("时钟", "挂钟"), "couch": ("沙发", "sofa"),
}


def category_label(category):
    return CLASS_NAMES.get(category.casefold(), (category,))[0]


def _short_text(value, field, limit=128):
    if not isinstance(value, str) or not 1 <= len(value) <= limit or value != value.strip() or not value.isprintable():
        raise ValueError(f"{field} 需要非空的短文本。")
    return value


def _integer(value, field, minimum=0, maximum=2**53 - 1):
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{field} 的整数值无效。")
    return value


def _number(value, field):
    if type(value) not in (int, float) or not -sys.float_info.max <= value <= sys.float_info.max:
        raise ValueError(f"{field} 需要有限数值。")
    return value


def _observation(raw, version):
    if not isinstance(raw, dict):
        raise ValueError("objects 中的每项都须是物体记录。")
    ident = _integer(raw.get("id"), "id", 1)
    object_id = _short_text(f"{version}:{ident}", "object_id")
    category = _short_text(raw.get("category"), "category", 64).casefold()
    xyz = raw.get("map_xyz_m")
    if not isinstance(xyz, list) or len(xyz) != 3:
        raise ValueError("map_xyz_m 需要三个以米为单位的坐标。")
    obj = {"id": ident, "object_id": object_id, "category": category, "label": category_label(category),
           "map_xyz_m": [_number(coord, "map_xyz_m") for coord in xyz]}
    if "confidence" in raw:
        conf = _number(raw["confidence"], "confidence")
        if not 0 <= conf <= 1:
            raise ValueError("confidence 的取值范围为 0–1。")
        obj["confidence"] = conf
    if "observations" in raw:
        obj["observations"] = _integer(raw["observations"], "observations", 1)
    for key in ("first_stamp_ns", "last_stamp_ns"):
        if key in raw:
            ns = _integer(raw[key], key, maximum=2**63 - 1)
            # JavaScript Number would silently round a ROS nanosecond stamp.
            obj[key] = str(ns)
    if "last_stamp_ns" in obj:
        if raw.get("first_stamp_ns", 0) > raw["last_stamp_ns"]:
            raise ValueError("物体最后观测时间早于首次观测。")
        seconds, ns = divmod(raw["last_stamp_ns"], 1_000_000_000)
        utc = datetime.fromtimestamp(seconds, timezone.utc)
        obj["observed_at"] = utc.strftime("%Y-%m-%dT%H:%M:%S") + f".{ns:09d}Z"
    if "keyframe_ids" in raw:
        if not isinstance(raw["keyframe_ids"], list):
            raise ValueError("keyframe_ids 应为关键帧编号列表。")
        obj["keyframe_ids"] = [_integer(i, "keyframe_ids") for i in raw["keyframe_ids"]]
    return obj


def _counts(objects):
    return dict(Counter(o["category"] for o in objects))


def parse_semantic_map(raw):
    """Normalize the board's snapshot without retaining machine-specific paths."""
    if not isinstance(raw, dict) or raw.get("frame_id") != "map":
        raise ValueError("请导入 frame_id 为 map 的 semantic_map.json。")
    version = _short_text(raw.get("map_version"), "map_version")
    if not isinstance(raw.get("objects"), list):
        raise ValueError("语义地图需要 objects 列表。")
    objects = [_observation(item, version) for item in raw["objects"]]
    if len({o["id"] for o in objects}) != len(objects):
        raise ValueError("同一地图中物体编号重复。")
    result = {"frame_id": "map", "map_version": version, "objects": objects,
              "total": len(objects), "counts": _counts(objects)}
    if "model" in raw:
        result["model"] = _short_text(raw["model"], "model", 256)
    if "slam_keyframes" in raw:
        result["slam_keyframes"] = _integer(raw["slam_keyframes"], "slam_keyframes")
    return result


def _mentions(phrase, name):
    if name.isascii():
        return bool(re.search(r"(?<![\w-])" + re.escape(name) + r"s?(?![\w-])", phrase, re.ASCII))
    return name in phrase


def _requested_classes(phrase, objects):
    categories = set(CLASS_NAMES) | {obj["category"] for obj in objects}
    return {category for category in categories
            if any(_mentions(phrase, alias) for alias in (category, *CLASS_NAMES.get(category, ())))}


FRAME = re.compile(r"镜头|相机|摄像|画面|图像|图片|照片|这一?帧|当前帧|现在看到|现在能看到|\b(camera|image|frame)\b", re.I)
MOTION = re.compile(r"前往|导航|移动到|驶[向入]|开到|去往|(?:去|到)第.{1,4}排|去(?:那|这|找|教室)|^(?:请|帮我|让小车|请小车|小车)?去|"
                    r"停车|停止|急停|取消|出发|探索|开过去|走过去|\b(go to|navigate|drive|stop)\b", re.I)
ROW = re.compile(r"第.{1,5}排|哪.{0,1}排|排号|\brow\b", re.I)
INVENTORY = re.compile(r"(?:(?:有|看[到见]|发现|识别|检测|记录|找到|拍到)(?:了|到|过|都)*(?:些)?"
                       r"(?:什么|哪些)(?:物体|物品|东西|对象|目标|类别)?|(?:有)?多少(?:个)?(?:物[体品]|对象|目标)|"
                       r"物[体品](?:清单|列表|数量)|(?:全部|所有)物[体品]|(?:地图|场景)摘要|inventory|list all)[呢吗？?！!。.\s]*$", re.I)


def query_scene(instruction, snapshot, frame=None):
    """Read either the recorded map or one paired frame; never dispatch robot actions."""
    if not isinstance(instruction, str) or not 1 <= len(instruction.strip()) <= 300:
        raise ValueError("请提供 1 至 300 个字符的查询。")
    instruction = instruction.strip()
    phrase = instruction.casefold()
    is_motion = bool(MOTION.search(phrase))
    asks_current = ("现在" in phrase or "此刻" in phrase) and "地图" not in phrase
    use_frame = (bool(FRAME.search(phrase)) or asks_current) and not is_motion
    source = "frame" if use_frame else "map"
    data = {"source": source, "objects": [], "counts": {}, "total": None}
    receipt = {"mode": "recorded", "instruction": instruction, "data": data, "trace": []}

    def reply(status, message):
        return {**receipt, "status": status, "message": message}

    if use_frame:
        if frame is None:
            return reply("NO_DATA", "请先导入一组保存的相机图像和对应的检测 JSON。")
        data.update(image_name=frame.get("image_name"), captured_at=frame.get("captured_at"),
                    frame_revision=frame.get("revision"))
        objects = frame.get("detections")
        if objects is None:
            return reply("NO_DATA", "这张图像没有配对的逐帧检测列表，请补入同一帧的检测 JSON。")
        description = "这张导入的相机帧"
    else:
        if snapshot is not None:
            data.update(map_version=snapshot["map_version"], frame_id=snapshot["frame_id"])
        if is_motion:
            # A map object describes an observed surface. It can be highlighted
            # as a candidate but cannot serve as a navigation waypoint.
            if snapshot is not None and not ROW.search(phrase):
                targets = _requested_classes(phrase, snapshot["objects"])
                preview = [o for o in snapshot["objects"] if o["category"] in targets]
                data.update(objects=preview, counts=_counts(preview), total=len(preview))
            return reply("NAVIGATION_UNAVAILABLE", "工作台尚未接入实车导航和动作回执。"
                         "可预览已有地图对象，停靠点及其可达性需要由导航端提供。")
        if snapshot is None:
            return reply("NO_DATA", "请先导入板端 semantic_map.json，或打开已保存的建图样本。")
        objects = snapshot["objects"]
        description = "这次建图记录"

    if ROW.search(phrase):
        return reply("NEEDS_CLARIFICATION", "记录中没有排号标注。可以先按类别或地图物体编号查询。")
    if re.search(r"最近的|距离最近|最远的|最高的|最低的|什么颜色|红色|蓝色|绿色|左边的|右边的", phrase):
        return reply("NEEDS_CLARIFICATION", "可按物体类别或地图编号查询；此条件需要额外的观测或标注。")
    categories = _requested_classes(phrase.replace("机器人", ""), objects)
    ids = {int(i) for i in re.findall(r"(?:[#＃]|编号\s*)\s*(\d{1,16})(?!\d)", phrase)}
    if use_frame and ids:
        return reply("NEEDS_CLARIFICATION", "地图物体编号仅适用于地图记录；请按类别查询这一帧。")
    if not (categories or ids or INVENTORY.search(phrase)):
        return reply("NEEDS_CLARIFICATION", "可以问“这次地图有哪些物体”“椅子在哪里”或“镜头里有几把椅子”。")
    matches = [o for o in objects if (not categories or o["category"] in categories)
               and (not ids or o["id"] in ids)]
    counts = _counts(matches)
    data.update(objects=matches, total=len(matches), counts=counts)
    tool = "detect_objects" if use_frame else "query_semantic_map"
    receipt["trace"].append({"tool": tool, "arguments": {"source": source}, "status": "SUCCESS"})
    if not matches:
        if categories or ids:
            return reply("NOT_FOUND", f"{description}中匹配到 0 个对象。")
        return reply("SUCCESS", f"{description}中共记录 0 个对象。")
    summary = "、".join(f"{category_label(category)} {count} 个" for category, count in counts.items())
    return reply("SUCCESS", f"{description}中匹配到 {len(matches)} 个对象（{summary}）。")
