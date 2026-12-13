"""HTTP routes for the board's rosbag console."""

import asyncio
from typing import Literal

from fastapi import APIRouter, HTTPException, Query, Request
from fastapi.responses import FileResponse
from pydantic import BaseModel, ConfigDict, Field, model_validator

from .bag_sessions import available_bags
from .map_catalog import saved_maps

router = APIRouter()
Mode = Literal["playback", "rebuild"]


class StrictModel(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)


class StartBag(StrictModel):
    mode: Mode | Literal["record", "explore"]
    bag: str | None = Field(default=None, min_length=1, max_length=512)

    @model_validator(mode="after")
    def check_bag(self):
        if (self.mode in {"record", "explore"}) != (self.bag is None):
            raise ValueError("回放和重建需要选择已有的 rosbag，录制会创建新数据。")
        return self


class StopBag(StrictModel):
    run_id: str = Field(pattern=r"^\d{8}_\d{6}_\d{6}$")


class ConsoleEvent(StrictModel):
    action: Literal["page_opened", "select_bag"]
    mode: Mode | None = None
    bag: str | None = Field(default=None, max_length=512)


class NavigationSelection(StrictModel):
    map_id: str = Field(min_length=1, max_length=512)


class NavigationEvent(StrictModel):
    action: Literal["open_manual_navigation", "open_language_navigation", "select_manual_map",
                    "select_language_map"]
    map_id: str | None = Field(default=None, max_length=512)


class LanguageCommand(NavigationSelection):
    model_config = ConfigDict(str_strip_whitespace=True)
    instruction: str = Field(min_length=1, max_length=1000)


class LanguageChoice(StrictModel):
    task_id: str = Field(pattern=r"^[a-f0-9]{32}$")
    object_id: int = Field(ge=1)


class LanguageFinish(StrictModel):
    task_id: str = Field(pattern=r"^[a-f0-9]{32}$")


@router.get("/health")
async def health():
    return {"status": "ok"}


@router.get("/api/bags")
async def bags(request: Request):
    available = await asyncio.to_thread(available_bags)
    return {"explore_enabled": request.app.state.bag_sessions.motion_enabled,
            "bags": [{"name": bag.name, "duration": bag.duration, "can_rebuild": bag.can_rebuild}
                     for bag in available.values()]}


@router.get("/api/bags/state")
async def state(request: Request):
    return request.app.state.bag_sessions.state()


@router.post("/api/bags/events", status_code=204)
async def console_event(body: ConsoleEvent, request: Request):
    request.state.operation = body.model_dump(exclude_none=True)


@router.post("/api/bags/start", status_code=202)
async def start(body: StartBag, request: Request):
    request.state.operation = body.model_dump(exclude_none=True)
    bag = None
    if body.bag is not None:
        available = await asyncio.to_thread(available_bags)
        if body.bag not in available:
            request.state.operation["message"] = "rosbag 数据不存在或不可用。"
            raise HTTPException(404, request.state.operation["message"])
        bag = available[body.bag]
    try:
        state = request.app.state.bag_sessions.start(body.mode, bag)
    except ValueError as error:
        request.state.operation["message"] = str(error)
        raise HTTPException(409, str(error)) from error
    request.state.operation.update(run_id=state["id"])
    return state


@router.get("/api/navigation/maps")
async def maps(request: Request):
    catalog = await asyncio.to_thread(saved_maps)
    return {"motion_enabled": request.app.state.bag_sessions.motion_enabled, "maps": [
        {"id": key, "name": entry["name"], "can_navigate": entry["can_navigate"],
         "has_preview": entry["preview"] is not None}
        for key, entry in catalog.items()
    ]}


@router.get("/api/navigation/preview")
async def preview(map_id: str = Query(min_length=1, max_length=512)):
    catalog = await asyncio.to_thread(saved_maps)
    entry = catalog.get(map_id)
    if entry is None or entry["preview"] is None:
        raise HTTPException(404, "此地图没有语义预览。")
    return FileResponse(entry["preview"], media_type="image/png")


@router.post("/api/navigation/events", status_code=204)
async def navigation_event(body: NavigationEvent, request: Request):
    request.state.operation = body.model_dump(exclude_none=True)


@router.post("/api/navigation/start", status_code=202)
async def start_navigation(body: NavigationSelection, request: Request):
    request.state.operation = body.model_dump()
    catalog = await asyncio.to_thread(saved_maps)
    entry = catalog.get(body.map_id)
    if entry is None or not entry["can_navigate"]:
        request.state.operation["message"] = "请选择包含视觉特征和栅格数据的 SLAM 地图。"
        raise HTTPException(404 if entry is None else 409, request.state.operation["message"])
    try:
        state = request.app.state.bag_sessions.start("navigation", selected_map=entry["path"])
    except ValueError as error:
        request.state.operation["message"] = str(error)
        raise HTTPException(409, str(error)) from error
    request.state.operation["run_id"] = state["id"]
    return state


@router.get("/api/language-navigation/state")
async def language_state(request: Request):
    return request.app.state.language_navigation.state()


@router.post("/api/language-navigation/start", status_code=202)
async def language_start(body: LanguageCommand, request: Request):
    request.state.operation = body.model_dump()
    entry = (await asyncio.to_thread(saved_maps)).get(body.map_id)
    if entry is None:
        raise HTTPException(404, "所选 SLAM 地图不存在。")
    try:
        state = request.app.state.language_navigation.submit(body.map_id, entry, body.instruction)
    except ValueError as error:
        raise HTTPException(409, str(error)) from error
    request.state.operation["task_id"] = state["id"]
    return state


@router.post("/api/language-navigation/choose", status_code=202)
async def language_choose(body: LanguageChoice, request: Request):
    request.state.operation = body.model_dump()
    try:
        return request.app.state.language_navigation.choose(body.task_id, body.object_id)
    except ValueError as error:
        raise HTTPException(409, str(error)) from error
    except LookupError as error:
        raise HTTPException(404, str(error)) from error


@router.post("/api/language-navigation/finish", status_code=202)
async def language_finish(body: LanguageFinish, request: Request):
    request.state.operation = body.model_dump()
    try:
        return request.app.state.language_navigation.finish(body.task_id)
    except LookupError as error:
        raise HTTPException(404, str(error)) from error


@router.post("/api/navigation/stop", status_code=202)
@router.post("/api/bags/stop", status_code=202)
async def stop(body: StopBag, request: Request):
    request.state.operation = body.model_dump()
    try:
        state = request.app.state.bag_sessions.stop(body.run_id)
    except ValueError as error:
        request.state.operation["message"] = str(error)
        raise HTTPException(409, str(error)) from error
    request.state.operation.update(mode=state["mode"], bag=state["bag"])
    if state["selected_map"]:
        request.state.operation["map_id"] = state["selected_map"]
    return state
