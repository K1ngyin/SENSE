"""Import a locally saved YOLO frame without sending pixels to a model."""

import base64
import binascii
from datetime import datetime
from io import BytesIO
import math
import re

from PIL import Image, ImageOps

from .scene_records import category_label


MAX_FRAME_BYTES = 8 * 1024 * 1024
MAX_DETECTIONS = 2000
FORMATS = {"data:image/jpeg;base64": "JPEG", "data:image/png;base64": "PNG"}


def _filename(value):
    if (not isinstance(value, str) or not value.strip() or len(value) > 255
            or any(c in "/\\" or ord(c) < 32 for c in value)):
        raise ValueError("请选择有效的文件名。")
    return value


def _load_picture(value, paired):
    if not isinstance(value, str):
        raise ValueError("请选择 JPEG 或 PNG 图片。")
    header, _, encoded = value.partition(",")
    if header not in FORMATS or len(encoded) > ((MAX_FRAME_BYTES + 2) // 3) * 4:
        raise ValueError("请选择不超过 8 MiB 的 JPEG 或 PNG 图片。")
    try:
        raw = base64.b64decode(encoded, validate=True)
        if not 0 < len(raw) <= MAX_FRAME_BYTES:
            raise ValueError("图片须非空且不超过 8 MiB。")
        with Image.open(BytesIO(raw), formats=("JPEG", "PNG")) as image:
            if image.format != FORMATS[header]:
                raise ValueError("图片实际格式与传入类型不匹配。")
            if image.width * image.height > 24_000_000 or getattr(image, "is_animated", False):
                raise ValueError("请选择不超过 2400 万像素的单帧图片。")
            if paired and image.getexif().get(274, 1) != 1:
                raise ValueError("带框图含额外旋转信息，请使用检测程序直接导出的图片。")
            # A frame is paired with pixel coordinates. Keep its decoded size,
            # unlike the downsampled preview used for model inference.
            image.load()
            display = ImageOps.exif_transpose(image).convert("RGB")
            display.info.clear()
            output = BytesIO()
            display.save(output, "JPEG", quality=88)
            return display.size, output.getvalue()
    except (binascii.Error, OSError, SyntaxError, Image.DecompressionBombError) as exc:
        raise ValueError("图片数据损坏或超出尺寸限制。") from exc


def _number(value):
    return type(value) in (int, float) and abs(value) < 1e20 and math.isfinite(value)


def _detection(row, width, height):
    if not isinstance(row, dict):
        raise ValueError("每条检测结果须包含类别、置信度和边框。")
    category, confidence, box = row.get("category"), row.get("confidence"), row.get("bbox_xyxy")
    if (not isinstance(category, str) or not category.strip() or len(category) > 80
            or any(ord(c) < 32 for c in category)):
        raise ValueError("检测类别无效。")
    if not _number(confidence) or not 0 <= confidence <= 1:
        raise ValueError("检测置信度须为 0 至 1。")
    if not isinstance(box, list) or len(box) != 4 or not all(_number(v) for v in box):
        raise ValueError("bbox_xyxy 须含四个有限坐标。")
    x1, y1, x2, y2 = box
    if x2 <= x1 or y2 <= y1:
        raise ValueError("检测框宽高须大于零。")
    # Letterbox post-processing can yield coordinates in the padded border.
    clipped = [max(0, x1), max(0, y1), min(width, x2), min(height, y2)]
    if clipped[0] >= clipped[2] or clipped[1] >= clipped[3]:
        return None
    name = category.strip()
    return {"category": name, "label": category_label(name), "confidence": confidence, "bbox_xyxy": clipped}


def parse_frame(body):
    """Return public JSON metadata and a metadata-stripped JPEG at matching resolution."""
    if not isinstance(body, dict) or set(body) - {"image", "image_name", "report", "report_name", "header"}:
        raise ValueError("请提交回放图片，可选同帧检测 JSON。")
    report = body.get("report")
    paired = report is not None
    if paired and not isinstance(report, dict):
        raise ValueError("检测 JSON 顶层须为对象。")
    if "report_name" in body and not paired:
        raise ValueError("缺少检测 JSON 内容。")
    capture = {}
    if "header" in body:
        header = body["header"]
        if paired or not isinstance(header, dict) or set(header) != {"stamp", "frame_id"}:
            raise ValueError("ROS 图像需要单独的 stamp 和 frame_id。")
        frame_id, stamp = header["frame_id"], header["stamp"]
        if not isinstance(frame_id, str) or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_/]{0,127}", frame_id):
            raise ValueError("ROS 图像的 frame_id 无效。")
        if not isinstance(stamp, str) or not re.fullmatch(r"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}\.\d{9}Z", stamp):
            raise ValueError("ROS 图像时间戳须为纳秒精度的 UTC 时间。")
        try:
            datetime.fromisoformat(stamp[:-4] + "+00:00")
        except ValueError as exc:
            raise ValueError("ROS 图像采集时间无效。") from exc
        capture = {"source": "ros", "frame_id": frame_id, "captured_at": stamp}
    image_name = _filename(body["image_name"]) if "image_name" in body else None
    if paired and (image_name is not None or "report_name" in body):
        report_name = _filename(body.get("report_name"))
        if (not image_name or not image_name.endswith(".detected.jpg")
                or not report_name.endswith(".detections.json")
                or image_name[:-len(".detected.jpg")] != report_name[:-len(".detections.json")]):
            raise ValueError("请选择同名的 *.detected.jpg 和 *.detections.json。")
    (width, height), jpeg = _load_picture(body.get("image"), paired)
    meta = {"width": width, "height": height, "image_name": image_name, "source": "image",
            "captured_at": None, "detections": None}
    if not paired:
        meta.update(capture)
        return meta, jpeg
    source = report.get("source", "file")
    if source not in ("camera", "file"):
        raise ValueError("检测来源须为 camera 或 file。")
    if (type(report.get("image_width")) is not int or type(report.get("image_height")) is not int
            or (report["image_width"], report["image_height"]) != (width, height)):
        raise ValueError("检测 JSON 的 image_width / image_height 与图片尺寸不一致。")
    if image_name and "image" in report:
        original = report["image"]
        if not isinstance(original, str):
            raise ValueError("检测 JSON 的原图文件名无效。")
        basename = original.replace("\\", "/").rsplit("/", 1)[-1]
        stem = basename.removesuffix(".rgb.png") if source == "camera" else basename.rsplit(".", 1)[0]
        if not stem or image_name != stem + ".detected.jpg":
            raise ValueError("检测 JSON 记录的原图与所选带框图不同。")
    captured = report.get("captured_at")
    if captured is not None:
        try:
            if not isinstance(captured, str) or len(captured) > 64:
                raise ValueError
            if datetime.fromisoformat(captured.replace("Z", "+00:00")).utcoffset() is None:
                raise ValueError
        except ValueError as exc:
            raise ValueError("采集时间 captured_at 须包含时区。") from exc
    rows = report.get("detections")
    if not isinstance(rows, list) or len(rows) > MAX_DETECTIONS:
        raise ValueError(f"detections 须为列表，最多 {MAX_DETECTIONS} 条。")
    detections = [item for row in rows if (item := _detection(row, width, height)) is not None]
    meta.update(source=source, captured_at=captured, detections=detections,
                outside_count=len(rows) - len(detections))
    return meta, jpeg
