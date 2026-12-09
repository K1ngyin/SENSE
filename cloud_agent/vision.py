"""Local SENSE workbench for task simulations, board observations and image questions."""

import argparse
import base64
import binascii
from datetime import datetime
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
from pathlib import Path
import re
import socket
import threading
import time
from urllib.parse import urlsplit
import webbrowser

from PIL import Image, ImageOps, UnidentifiedImageError

from . import map_feed, scene_store, vision_providers, workbench


UI = Path(__file__).with_name("vision_ui")
STATIC = {"/": ("index.html", "text/html; charset=utf-8"),
          "/app.js": ("app.js", "text/javascript; charset=utf-8"),
          "/dashboard.js": ("dashboard.js", "text/javascript; charset=utf-8"),
          "/dashboard.css": ("dashboard.css", "text/css; charset=utf-8"),
          "/map.js": ("map.js", "text/javascript; charset=utf-8"),
          "/map.css": ("map.css", "text/css; charset=utf-8"),
          "/scene.js": ("scene.js", "text/javascript; charset=utf-8"),
          "/camera_record.js": ("camera_record.js", "text/javascript; charset=utf-8"),
          "/camera_record.css": ("camera_record.css", "text/css; charset=utf-8"),
          "/style.css": ("style.css", "text/css; charset=utf-8")}
MAX_IMAGE = 8 * 1024 * 1024
MAX_BODY = 4 * ((MAX_IMAGE + 2) // 3) + 8192
MIME = {"JPEG": "image/jpeg", "PNG": "image/png"}


def prepare_image(raw, declared=None):
    """Decode once before inference. Strip metadata and normalize orientation/size."""
    if not raw or len(raw) > MAX_IMAGE:
        raise ValueError("图片须非空且不超过 8 MiB。")
    try:
        with Image.open(BytesIO(raw), formats=("JPEG", "PNG")) as src:
            if declared and declared != MIME.get(src.format):
                raise ValueError("图片的实际格式与文件类型不符。")
            if src.width * src.height > 24_000_000 or getattr(src, "is_animated", False):
                raise ValueError("请选择不超过 2400 万像素的单帧图片。")
            src.load()
            oriented = ImageOps.exif_transpose(src)
            oriented.thumbnail((2048, 2048), Image.Resampling.LANCZOS)
            if oriented.mode in ("RGBA", "LA") or "transparency" in oriented.info:
                rgba = oriented.convert("RGBA")
                rgb = Image.new("RGB", rgba.size, "white")
                rgb.paste(rgba, mask=rgba.getchannel("A"))
            else:
                rgb = oriented.convert("RGB")
            rgb.info.clear()
            content = BytesIO()
            rgb.save(content, format="JPEG", quality=90)
            return content.getvalue(), "image/jpeg"
    except (OSError, SyntaxError, Image.DecompressionBombError, UnidentifiedImageError) as exc:
        raise ValueError("图片无法解码，请选择完整的 PNG 或 JPEG 文件。") from exc


def parse_input(body):
    if not isinstance(body, dict) or set(body) != {"image", "question", "provider"}:
        raise ValueError("请提供图片、问题和识别方式。")
    provider = body["provider"]
    if provider not in ("openai", "codex"):
        raise ValueError("请选择支持的识别方式。")
    question = body["question"]
    if not isinstance(question, str) or not 1 <= len(question.strip()) <= 300:
        raise ValueError("问题长度应为 1 到 300 个字符。")
    image = body["image"]
    if not isinstance(image, str):
        raise ValueError("请选择 PNG 或 JPEG 图片。")
    prefix, _, encoded = image.partition(",")
    types = {"data:image/png;base64": "image/png", "data:image/jpeg;base64": "image/jpeg"}
    if prefix not in types:
        raise ValueError("请选择 PNG 或 JPEG 图片。")
    try:
        raw = base64.b64decode(encoded, validate=True)
    except (binascii.Error, ValueError) as exc:
        raise ValueError("图片数据损坏，请重新选择。") from exc
    data, mime = prepare_image(raw, types[prefix])
    return provider, data, mime, question.strip()


def load_sample_report(path, original):
    """Bind a saved observation to the exact sample bytes shown by this server."""
    with Path(path).open("rb") as stream:
        raw = stream.read(vision_providers.MAX_REPLY + 1)
    if len(raw) > vision_providers.MAX_REPLY:
        raise ValueError("样片识别记录过大。")
    try:
        report = json.loads(raw)
        if report["sample_sha256"] != hashlib.sha256(original).hexdigest():
            raise ValueError("样片和识别记录不匹配。")
        provider, model, when = report["provider"], report["model"], report["observed_at"]
        if provider not in ("codex", "openai") or not isinstance(model, str) or not 1 <= len(model) <= 120:
            raise TypeError
        if not isinstance(when, str) or len(when) > 64 or datetime.fromisoformat(when.replace("Z", "+00:00")).utcoffset() is None:
            raise TypeError
        return {"provider": provider, "model": model, "observed_at": when,
                "result": vision_providers.validate_scene_result(report["result"])}
    except (KeyError, TypeError, RecursionError, vision_providers.VisionError) as exc:
        raise ValueError("样片识别记录格式无效。") from exc


class VisionServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, port=8765, sample=None, snapshot=None, sample_report=None, semantic_map=None):
        self.snapshot = workbench.load_snapshot(snapshot) if snapshot is not None else None
        self.sample = None
        self.sample_report = None
        if sample is not None:
            with Path(sample).open("rb") as f:
                original = f.read(MAX_IMAGE + 1)
            self.sample = prepare_image(original)
            if sample_report is not None:
                self.sample_report = load_sample_report(sample_report, original)
        elif sample_report is not None:
            raise ValueError("载入历史识别记录需要同时指定 --sample。")
        self.job = threading.BoundedSemaphore(1)
        self.task_job = threading.BoundedSemaphore(1)
        self.map_job = threading.BoundedSemaphore(2)
        self.scene_job = threading.BoundedSemaphore(1)
        self.map_feed = map_feed.MapFeed()
        self.scene = scene_store.SceneStore()
        if semantic_map is not None:
            with Path(semantic_map).open("rb") as source:
                raw = source.read(4 * 1024 * 1024 + 1)
            if len(raw) > 4 * 1024 * 1024:
                raise ValueError("语义地图文件须小于等于 4 MiB。")
            self.scene.import_semantic(json.loads(raw))
        super().__init__(("127.0.0.1", port), Handler)
        port = self.server_port
        self.hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}

    def run_instruction(self, body):
        if isinstance(body, dict) and "mode" in body:
            if body["mode"] == "recorded":
                return self.scene.query(body)
            if body["mode"] != "simulation":
                raise ValueError("请选择实测记录或模拟演练。")
            body = {key: value for key, value in body.items() if key != "mode"}
        return workbench.run_demo_instruction(body)


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(25)

    def log_message(self, fmt, *args):
        pass

    def send_data(self, code, mime, payload):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' data: blob:; "
                         "object-src 'none'; base-uri 'none'; frame-ancestors 'none'; form-action 'none'")
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json(self, code, data):
        self.send_data(code, "application/json; charset=utf-8", json.dumps(data, ensure_ascii=False).encode())

    def reject_before_body(self, code, message):
        self.close_connection = True
        self.json(code, {"error": message})
        if self.command != "POST":
            return
        # On Windows, immediately closing with unread bytes can reset the socket
        # before the client sees the reply. Discard at most one frame upload.
        deadline = time.monotonic() + 0.25
        remaining = 12 * 1024 * 1024 + 1
        try:
            self.wfile.flush()
            while remaining:
                wait = deadline - time.monotonic()
                if wait <= 0:
                    break
                self.connection.settimeout(wait)
                chunk = self.rfile.read1(min(64 * 1024, remaining))
                if not chunk:
                    break
                remaining -= len(chunk)
        except OSError:
            pass  # Timeout or client disconnect after the response.

    def local_request(self):
        host = self.headers.get("Host")
        origin = self.headers.get("Origin")
        if host not in self.server.hosts or (origin is not None and origin != "http://" + host):
            self.reject_before_body(403, "请在本机打开本服务页面。")
            return False
        return True

    def do_GET(self):
        if not self.local_request():
            return
        url = urlsplit(self.path)
        path = url.path
        if path in STATIC:
            name, mime = STATIC[path]
            self.send_data(200, mime, (UI / name).read_bytes())
        elif path == "/api/status":
            providers = vision_providers.provider_status()
            selected = next((p["id"] for p in providers if p["available"]), None)
            self.json(200, {"providers": providers, "default_provider": selected,
                            "sample_available": self.server.sample is not None,
                            "sample_report_available": self.server.sample_report is not None})
        elif path == "/api/workspace":
            self.json(200, workbench.workspace_info(self.server.snapshot, self.server.map_feed.state()))
        elif path == "/api/scene":
            self.json(200, self.server.scene.state())
        elif path == "/api/scene/version":
            after = re.fullmatch(r"after=([0-9]{1,16})", url.query)
            if url.query and not after:
                return self.json(400, {"error": "after 须为工作台返回的修订号。"})
            self.json(200, self.server.scene.version(int(after[1]) if after else None))
        elif path == "/api/scene/frame/image":
            revision = re.fullmatch(r"revision=([0-9]{1,16})", url.query)
            if not revision:
                return self.json(400, {"error": "请提供相机画面版本。"})
            jpeg = self.server.scene.frame_image(int(revision[1]))
            if jpeg is None:
                return self.json(409, {"error": "相机画面已更换，请刷新。"})
            self.send_data(200, "image/jpeg", jpeg)
        elif path == "/api/map":
            self.json(200, self.server.map_feed.state())
        elif path == "/api/map/image":
            revision = re.fullmatch(r"revision=([0-9]{1,16})", url.query)
            if not revision:
                return self.json(400, {"error": "请提供地图修订号 revision。"})
            image = self.server.map_feed.image(int(revision[1]))
            if image is None:
                return self.json(409, {"error": "地图已更新，请重新获取地图状态。"})
            self.send_data(200, "image/png", image)
        elif path == "/api/sample" and self.server.sample is not None:
            data, mime = self.server.sample
            self.send_data(200, mime, data)
        elif path == "/api/sample-report" and self.server.sample_report is not None:
            self.json(200, self.server.sample_report)
        elif path == "/favicon.ico":
            self.send_data(204, "image/x-icon", b"")
        else:
            self.json(404, {"error": "没有这个资源。"})

    def do_POST(self):
        if not self.local_request():
            return
        routes = {
            "/api/task": (self.server.task_job, 32_768, self.server.run_instruction),
            "/api/scene/semantic": (self.server.scene_job, 4 * 1024 * 1024, self.server.scene.import_semantic),
            "/api/scene/waypoints": (self.server.scene_job, 512 * 1024, self.server.scene.import_waypoints),
            "/api/scene/sample": (self.server.scene_job, 1024, self.server.scene.import_sample),
            "/api/scene/frame": (self.server.scene_job, 12 * 1024 * 1024, self.server.scene.import_frame),
            "/api/analyze": (self.server.job, MAX_BODY, lambda body: vision_providers.analyze(*parse_input(body))),
            "/api/map": (self.server.map_job, 6 * 1024 * 1024, self.server.map_feed.update_map),
            "/api/map/archive": (self.server.map_job, 6 * 1024 * 1024, self.server.map_feed.import_archive),
            "/api/map/pose": (self.server.map_job, 8192, self.server.map_feed.update_pose),
        }
        if self.path not in routes:
            return self.reject_before_body(404, "没有这个接口。")
        job, limit, handle = routes[self.path]
        if self.headers.get_content_type() != "application/json" or self.headers.get("Transfer-Encoding"):
            return self.reject_before_body(415, "请使用 JSON 提交请求。")
        lengths = self.headers.get_all("Content-Length", [])
        if len(lengths) != 1 or not lengths[0].isascii() or not lengths[0].isdigit() or len(lengths[0]) > 10:
            return self.reject_before_body(400, "请求长度无效。")
        size = int(lengths[0])
        if size > limit:
            return self.reject_before_body(413, "本次请求超过接口大小限制。")
        if not job.acquire(blocking=False):
            return self.reject_before_body(429, "服务正在处理其他请求，请稍后重试。")
        try:
            raw = self.rfile.read(size)
            if len(raw) != size:
                raise ValueError("请求数据不完整。")
            try:
                body = json.loads(raw)
            except (ValueError, RecursionError) as exc:
                raise ValueError("无法读取请求数据。") from exc
            result = handle(body)
            if self.path == "/api/scene/frame" and self.headers.get("Prefer", "").strip().lower() == "return=minimal":
                self.send_response(204)
                self.send_header("Preference-Applied", "return=minimal")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
            else:
                self.json(200, result)
        except map_feed.MapConflict as exc:
            self.json(409, {"error": str(exc)})
        except ValueError as exc:
            self.json(400, {"error": str(exc)})
        except vision_providers.VisionError as exc:
            self.json(502, {"error": str(exc)})
        except socket.timeout:
            self.json(408, {"error": "请求超时，请重试。"})
        finally:
            job.release()


def main():
    parser = argparse.ArgumentParser(description="SENSE 机器人云端 Agent 工作台")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--sample", type=Path, help="可选本地 RGB 样片；由用户点击后分析")
    parser.add_argument("--snapshot", type=Path, help="可选本机保存的 ROS 2 巡检 JSON")
    parser.add_argument("--sample-report", type=Path, help="可选与本机样片匹配的历史模型回执")
    parser.add_argument("--semantic-map", type=Path, help="启动时导入 sense_slam 导出的 semantic_map.json")
    parser.add_argument("--open", action="store_true", help="启动后打开浏览器")
    args = parser.parse_args()
    try:
        with VisionServer(args.port, args.sample, args.snapshot, args.sample_report, args.semantic_map) as server:
            url = f"http://127.0.0.1:{server.server_port}/"
            print(url, flush=True)
            if args.open:
                webbrowser.open(url)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as exc:
        parser.exit(1, f"启动失败：{exc}\n")


if __name__ == "__main__":
    main()
