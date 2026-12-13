"""HTTP routes for the board's offline rosbag console."""

import asyncio
from typing import Literal

from fastapi import APIRouter, HTTPException, Request
from pydantic import Field

from .bag_sessions import available_bags
from .contracts import StrictModel

router = APIRouter()
Mode = Literal["playback", "rebuild"]


class StartBag(StrictModel):
    mode: Mode
    bag: str = Field(min_length=1, max_length=512)


class StopBag(StrictModel):
    run_id: str = Field(pattern=r"^\d{8}_\d{6}_\d{6}$")


class ConsoleEvent(StrictModel):
    action: Literal["page_opened", "select_bag"]
    mode: Mode | None = None
    bag: str | None = Field(default=None, max_length=512)


@router.get("/health")
async def health():
    return {"status": "ok"}


@router.get("/api/bags")
async def bags():
    available = await asyncio.to_thread(available_bags)
    return {"bags": [{"name": bag.name, "duration": bag.duration, "can_rebuild": bag.can_rebuild}
                     for bag in available.values()]}


@router.get("/api/bags/state")
async def state(request: Request):
    return request.app.state.bag_sessions.state()


@router.post("/api/bags/events", status_code=204)
async def console_event(body: ConsoleEvent, request: Request):
    request.state.operation = body.model_dump(exclude_none=True)


@router.post("/api/bags/start", status_code=202)
async def start(body: StartBag, request: Request):
    request.state.operation = body.model_dump()
    available = await asyncio.to_thread(available_bags)
    if body.bag not in available:
        request.state.operation["message"] = "rosbag 数据不存在或不可用。"
        raise HTTPException(404, request.state.operation["message"])
    try:
        state = request.app.state.bag_sessions.start(body.mode, available[body.bag])
    except ValueError as error:
        request.state.operation["message"] = str(error)
        raise HTTPException(409, str(error)) from error
    request.state.operation.update(run_id=state["id"])
    return state


@router.post("/api/bags/stop", status_code=202)
async def stop(body: StopBag, request: Request):
    request.state.operation = body.model_dump()
    try:
        state = request.app.state.bag_sessions.stop(body.run_id)
    except ValueError as error:
        request.state.operation["message"] = str(error)
        raise HTTPException(409, str(error)) from error
    request.state.operation.update(mode=state["mode"], bag=state["bag"])
    return state
