"""FastAPI entry point for the board-hosted operator console."""

import asyncio
from contextlib import asynccontextmanager
from ipaddress import ip_address
import os
from pathlib import Path
from uuid import UUID

from fastapi import FastAPI, HTTPException, Request, Response
from fastapi.responses import FileResponse, JSONResponse
import httpx
import rclpy
from rclpy.signals import SignalHandlerOptions

from .contracts import Instruction, Selection, Waypoints
from .model import DeepSeek
from .ros_bridge import Robot, RobotError
from .workflow import Tasks

UI = Path(__file__).resolve().parent / "web"
BASE = Path.home() / ".config" / "sense-agent"


def create_app():
    bind = os.environ.get("SENSE_AGENT_BIND", "127.0.0.1")
    port = int(os.environ.get("SENSE_AGENT_PORT", "8765"))
    address = ip_address(bind) if bind != "localhost" else None
    if address is not None and address.is_unspecified:
        raise RuntimeError("Set SENSE_AGENT_BIND to the board's Tailscale or loopback address.")
    host = f"[{bind}]" if address is not None and address.version == 6 else bind
    authority = f"{host}:{port}" if port != 80 else host
    origin = f"http://{authority}"

    @asynccontextmanager
    async def lifespan(app):
        motion = os.environ.get("SENSE_MOTION_ENABLED") == "1"
        state_dir = Path(os.environ.get("SENSE_AGENT_STATE", str(BASE)))
        state_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        waypoint_path = Path(os.environ.get("SENSE_WAYPOINTS", str(BASE / "waypoints.json")))
        waypoints = Waypoints.model_validate_json(waypoint_path.read_bytes()) if waypoint_path.exists() else Waypoints()
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        try:
            robot = Robot(motion, state_dir / "motion.lock", os.environ.get("SENSE_SAVED_MAP"))
            try:
                async with httpx.AsyncClient(timeout=httpx.Timeout(12, connect=5), follow_redirects=False) as client:
                    classifier = DeepSeek(client, os.environ.get("DEEPSEEK_API_KEY"),
                                          os.environ.get("SENSE_DEEPSEEK_MODEL", "deepseek-flash"))
                    app.state.tasks = Tasks(robot, classifier, waypoints)
                    app.state.robot = robot
                    try:
                        yield
                    finally:
                        await app.state.tasks.close()
            finally:
                robot.close()
        finally:
            rclpy.try_shutdown()

    app = FastAPI(title="SENSE Agent Gateway", lifespan=lifespan,
                  docs_url=None, redoc_url=None, openapi_url=None)

    @app.middleware("http")
    async def limits(request, call_next):
        if request.headers.get("host") not in {authority, f"{host}:{port}"}:
            return JSONResponse({"detail": "请使用计算板地址访问。"}, 400)
        if request.method == "POST":
            source = request.headers.get("origin")
            if source is not None and source != origin:
                return JSONResponse({"detail": "请从计算板控制台提交命令。"}, 403)
            media_type = request.headers.get("content-type", "").split(";", 1)[0]
            if media_type.strip().lower() != "application/json":
                return JSONResponse({"detail": "请求须使用 application/json。"}, 415)
            lengths = request.headers.getlist("content-length")
            if request.headers.get("transfer-encoding") or len(lengths) != 1:
                return JSONResponse({"detail": "需要有效的 Content-Length"}, 411)
            value = lengths[0]
            if not value.isascii() or not value.isdigit() or len(value) > 6 or int(value) > 8192:
                return JSONResponse({"detail": "请求体过大"}, 413)
        response = await call_next(request)
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Referrer-Policy"] = "no-referrer"
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; img-src 'self' blob:; base-uri 'none'; frame-ancestors 'none'; form-action 'none'"
        )
        return response

    def get_task(request, task_id):
        manager = request.app.state.tasks
        task = manager.tasks.get(str(task_id))
        if task is None:
            raise HTTPException(404, "任务不存在或已清理。")
        return manager, manager.refresh(task)

    @app.exception_handler(RobotError)
    async def robot_error(_, error):
        status_code = {"BUSY": 409, "INVALID_SELECTION": 409, "MOTION_DISABLED": 409, "NO_MAP": 404}
        return JSONResponse({"status": error.status, "detail": error.message}, status_code.get(error.status, 503))

    @app.get("/", include_in_schema=False)
    async def index():
        return FileResponse(UI / "index.html")

    @app.get("/console.js", include_in_schema=False)
    async def script():
        return FileResponse(UI / "console.js", media_type="text/javascript")

    @app.get("/console.css", include_in_schema=False)
    async def style():
        return FileResponse(UI / "console.css", media_type="text/css")

    @app.get("/health")
    async def health():
        return {"status": "ok"}

    @app.get("/api/status")
    async def status(request: Request):
        return request.app.state.robot.status()

    @app.get("/api/map.png")
    async def map_image(request: Request):
        png = await asyncio.to_thread(request.app.state.robot.map_png)
        return Response(png, media_type="image/png")

    @app.get("/api/tasks")
    async def recent(request: Request):
        manager = request.app.state.tasks
        return [manager.refresh(task).public() for task in reversed(tuple(manager.tasks.values())[-20:])]

    @app.post("/api/tasks", status_code=202)
    async def submit(body: Instruction, request: Request):
        return request.app.state.tasks.add(body.instruction).public()

    @app.get("/api/tasks/{task_id}")
    async def get(task_id: UUID, request: Request):
        _, task = get_task(request, task_id)
        return task.public()

    @app.post("/api/tasks/{task_id}/confirm", status_code=202)
    async def confirm(task_id: UUID, body: Selection, request: Request):
        manager, task = get_task(request, task_id)
        manager.confirm(task, body.target_id)
        return task.public()

    @app.post("/api/tasks/{task_id}/cancel", status_code=202)
    async def cancel(task_id: UUID, request: Request):
        manager, task = get_task(request, task_id)
        manager.cancel(task)
        return task.public()

    @app.post("/api/stop", status_code=202)
    async def stop(request: Request):
        manager = request.app.state.tasks
        active = manager.stop()
        return {"active_task_id": active.id if active else None,
                "message": "已请求取消板端运动。" if active else "已清除待确认任务，当前没有 Agent 发起的运动。"}

    return app

