"""Compose the board gateway and the operator console for same-origin deployment."""

from contextlib import asynccontextmanager
from ipaddress import ip_address
import asyncio
import os
from pathlib import Path
from time import monotonic

from fastapi import FastAPI
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles
import httpx
import rclpy
from rclpy.signals import SignalHandlerOptions

from .api import robot_error, router
from .contracts import Waypoints
from .model import DeepSeek
from .operation_log import OperationLog
from .ros.ros_bridge import Robot, RobotError
from .ros_stack import RosStack
from .workflow import Tasks

FRONTEND = Path(__file__).resolve().parents[1] / "frontend"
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
        app.state.ros_stack = RosStack()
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
                    app.state.tasks = Tasks(robot, classifier, waypoints, app.state.operation_log)
                    app.state.robot = robot
                    try:
                        yield
                    finally:
                        await app.state.tasks.close()
                        await asyncio.to_thread(app.state.ros_stack.stop)
            finally:
                robot.close()
        finally:
            rclpy.try_shutdown()

    app = FastAPI(title="SENSE Agent Gateway", lifespan=lifespan,
                  docs_url=None, redoc_url=None, openapi_url=None)
    app.state.operation_log = OperationLog()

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
        started = monotonic()
        status_code = 500
        try:
            response = await call_next(request)
            status_code = response.status_code
        finally:
            app.state.operation_log.http(request, status_code, monotonic() - started)
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Referrer-Policy"] = "no-referrer"
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; img-src 'self' blob:; base-uri 'none'; frame-ancestors 'none'; form-action 'none'"
        )
        return response

    app.add_exception_handler(RobotError, robot_error)
    app.include_router(router)
    app.mount("/", StaticFiles(directory=FRONTEND, html=True), name="console")
    return app
