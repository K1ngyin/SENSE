"""HTTP routes for robot state, map data and the task lifecycle."""

import asyncio
from uuid import UUID

from fastapi import APIRouter, HTTPException, Request, Response
from fastapi.responses import JSONResponse

from .contracts import Instruction, Selection
from .ros.ros_bridge import RobotError

router = APIRouter()


def get_task(request, task_id):
    manager = request.app.state.tasks
    task = manager.tasks.get(str(task_id))
    if task is None:
        raise HTTPException(404, "任务不存在或已清理。")
    return manager, manager.refresh(task)


async def robot_error(_, error):
    status_code = {"BUSY": 409, "INVALID_SELECTION": 409, "MOTION_DISABLED": 409, "NO_MAP": 404}
    return JSONResponse({"status": error.status, "detail": error.message}, status_code.get(error.status, 503))


@router.get("/health")
async def health():
    return {"status": "ok"}


@router.get("/api/status")
async def status(request: Request):
    return request.app.state.robot.status()


@router.get("/api/map.png")
async def map_image(request: Request):
    png = await asyncio.to_thread(request.app.state.robot.map_png)
    return Response(png, media_type="image/png")


@router.get("/api/tasks")
async def recent(request: Request):
    manager = request.app.state.tasks
    return [manager.refresh(task).public() for task in reversed(tuple(manager.tasks.values())[-20:])]


@router.post("/api/tasks", status_code=202)
async def submit(body: Instruction, request: Request):
    return request.app.state.tasks.add(body.instruction).public()


@router.get("/api/tasks/{task_id}")
async def get(task_id: UUID, request: Request):
    _, task = get_task(request, task_id)
    return task.public()


@router.post("/api/tasks/{task_id}/confirm", status_code=202)
async def confirm(task_id: UUID, body: Selection, request: Request):
    manager, task = get_task(request, task_id)
    manager.confirm(task, body.target_id)
    return task.public()


@router.post("/api/tasks/{task_id}/cancel", status_code=202)
async def cancel(task_id: UUID, request: Request):
    manager, task = get_task(request, task_id)
    manager.cancel(task)
    return task.public()


@router.post("/api/stop", status_code=202)
async def stop(request: Request):
    manager = request.app.state.tasks
    active = manager.stop()
    return {"active_task_id": active.id if active else None,
            "message": "已请求取消板端运动。" if active else "已清除待确认任务，当前没有 Agent 发起的运动。"}
