"""Serve the SENSE web console and supervise its ROS desktop sessions."""

from contextlib import asynccontextmanager
from ipaddress import ip_address
import os
from pathlib import Path
from time import monotonic

from fastapi import FastAPI
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles

from .api import router
from .bag_sessions import BagSessions
from .language_navigation import LanguageNavigation
from .operation_log import OperationLog

FRONTEND = Path(__file__).resolve().parents[1] / "frontend"


def create_app():
    bind = os.environ.get("SENSE_AGENT_BIND", "127.0.0.1")
    port = int(os.environ.get("SENSE_AGENT_PORT", "8765"))
    address = ip_address(bind) if bind != "localhost" else None
    if address is not None and address.is_unspecified:
        raise RuntimeError("Set SENSE_AGENT_BIND to the board's Tailscale or loopback address.")
    host = f"[{bind}]" if address is not None and address.version == 6 else bind
    authority = f"{host}:{port}" if port != 80 else host
    origin = f"http://{authority}"

    operation_log = OperationLog()

    @asynccontextmanager
    async def lifespan(app):
        app.state.bag_sessions = BagSessions(operation_log)
        app.state.language_navigation = LanguageNavigation(app.state.bag_sessions, operation_log)
        try:
            yield
        finally:
            try:
                await app.state.language_navigation.close()
            finally:
                await app.state.bag_sessions.close()

    app = FastAPI(title="SENSE Rosbag", lifespan=lifespan,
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
        started = monotonic()
        status_code = 500
        try:
            response = await call_next(request)
            status_code = response.status_code
        finally:
            operation_log.http(request, status_code, monotonic() - started)
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Referrer-Policy"] = "no-referrer"
        response.headers["Content-Security-Policy"] = (
            "default-src 'self'; base-uri 'none'; frame-ancestors 'none'; form-action 'none'"
        )
        return response

    app.include_router(router)
    app.mount("/", StaticFiles(directory=FRONTEND, html=True), name="console")
    return app
