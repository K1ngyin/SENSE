"""HTTP routes for robot state, map data and the task lifecycle."""

import asyncio
from uuid import UUID

from fastapi import APIRouter, HTTPException, Request, Response
from fastapi.responses import JSONResponse

from .contracts import ConsoleEvent, Instruction, Selection
from .ros_stack import StackRequest
from .ros.ros_bridge import RobotError

router = APIRouter()


def get_task(request, task_id):
    manager = request.app.state.tasks
    task = manager.tasks.get(str(task_id))
    if task is None:
        raise HTTPException(404, "任务不存在或已清理。")
    return manager, manager.refresh(task)


async def robot_error(request, error):
    if hasattr(request.state, "operation"):
        request.state.operation.update(error=error.status, message=error.message)
    status_code = {"BUSY": 409, "INVALID_SELECTION": 409, "MOTION_DISABLED": 409, "NO_MAP": 404}
    return JSONResponse({"status": error.status, "detail": error.message}, status_code.get(error.status, 503))


@router.get("/health")
async def health():
    return {"status": "ok"}


@router.post("/api/console/events", status_code=204)
async def console_event(body: ConsoleEvent, request: Request):
    request.state.operation = body.model_dump(exclude_defaults=True)


@router.get("/api/status")
async def status(request: Request):
    return request.app.state.robot.status()


@router.get("/api/ros/maps")
async def ros_maps(request: Request):
    return {"maps": request.app.state.ros_stack.available_maps()}


@router.post("/api/ros/start")
async def ros_start(body: StackRequest, request: Request):
    request.state.operation = body.model_dump(exclude_none=True)
    try:
        result = await asyncio.to_thread(request.app.state.ros_stack.start, body)
    except ValueError as exc:
        request.state.operation["message"] = str(exc)
        raise HTTPException(409, str(exc)) from exc
    request.state.operation["running"] = result["running"]
    return result


@router.post("/api/ros/stop")
async def ros_stop(request: Request):
    result = await asyncio.to_thread(request.app.state.ros_stack.stop)
    request.state.operation = result
    return result


@router.get("/api/ros/status")
async def ros_status(request: Request):
    return request.app.state.ros_stack.state()


@router.get("/api/map.png")
async def map_image(request: Request):
    if request.query_params.get("manual") == "1":
        request.state.operation = {}
    png = await asyncio.to_thread(request.app.state.robot.map_png)
    return Response(png, media_type="image/png")


@router.get("/api/tasks")
async def recent(request: Request):
    manager = request.app.state.tasks
    return [manager.refresh(task).public() for task in reversed(tuple(manager.tasks.values())[-20:])]


@router.post("/api/tasks", status_code=202)
async def submit(body: Instruction, request: Request):
    request.state.operation = {"instruction": body.instruction}
    task = request.app.state.tasks.add(body.instruction)
    request.state.operation.update(task_id=task.id, task_status=task.status)
    return task.public()


@router.get("/api/tasks/{task_id}")
async def get(task_id: UUID, request: Request):
    _, task = get_task(request, task_id)
    return task.public()


@router.post("/api/tasks/{task_id}/confirm", status_code=202)
async def confirm(task_id: UUID, body: Selection, request: Request):
    request.state.operation = {"task_id": str(task_id), "target_id": body.target_id}
    manager, task = get_task(request, task_id)
    manager.confirm(task, body.target_id)
    request.state.operation["task_status"] = task.status
    return task.public()


@router.post("/api/tasks/{task_id}/cancel", status_code=202)
async def cancel(task_id: UUID, request: Request):
    request.state.operation = {"task_id": str(task_id)}
    manager, task = get_task(request, task_id)
    manager.cancel(task)
    request.state.operation["task_status"] = task.status
    return task.public()


@router.post("/api/stop", status_code=202)
async def stop(request: Request):
    request.state.operation = {}
    manager = request.app.state.tasks
    active = manager.stop()
    result = {"active_task_id": active.id if active else None,
              "message": "已请求取消板端运动。" if active else "已清除待确认任务，当前没有 Agent 发起的运动。"}
    request.state.operation = result
    return result
