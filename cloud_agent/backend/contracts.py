"""Validated boundaries for operator requests, semantic data and motion goals."""

from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, StringConstraints, model_validator


class StrictModel(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)


Label = Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=120)]
Version = Annotated[str, StringConstraints(pattern=r"^[a-zA-Z0-9_.:-]{1,120}$")]
TaskKind = Literal["state", "map", "query", "explore", "find", "navigate",
                   "find_and_navigate", "stop", "clarify"]


class Instruction(StrictModel):
    instruction: Annotated[str, StringConstraints(strip_whitespace=True, min_length=1, max_length=1000)]


class Intent(StrictModel):
    task: TaskKind
    category: Label | None = None
    region: Label | None = None

    @model_validator(mode="after")
    def task_parameters(self):
        if (self.category is not None) != (self.task in {"query", "find", "navigate", "find_and_navigate"}):
            raise ValueError("意图类别与任务不符")
        if self.region is not None and self.task not in {"query", "find", "navigate", "find_and_navigate", "explore"}:
            raise ValueError("任务不支持区域参数")
        return self


class Selection(StrictModel):
    target_id: Version


class ConsoleEvent(StrictModel):
    action: Literal["page_opened", "page_resumed", "select_map", "select_example"]
    value: str = Field(default="", max_length=512)


class Waypoint(StrictModel):
    id: Version
    label: Label
    aliases: list[Label] = Field(default_factory=list, max_length=16)
    region: Label | None = None
    object_id: int | None = Field(default=None, ge=1)
    x: float
    y: float
    yaw: float = Field(ge=-3.141593, le=3.141593)


class Waypoints(StrictModel):
    map_version: Version | None = None
    waypoints: list[Waypoint] = Field(default_factory=list, max_length=200)

    @model_validator(mode="after")
    def unique(self):
        ids = {p.id for p in self.waypoints}
        if (self.waypoints and self.map_version is None or len(ids) != len(self.waypoints)
                or "explore" in ids):
            raise ValueError("停靠点需要地图版本及唯一 ID，explore 为保留值")
        return self


class SemanticObject(BaseModel):
    model_config = ConfigDict(strict=True, allow_inf_nan=False)
    id: int = Field(ge=1)
    category: Label
    map_xyz_m: Annotated[list[float], Field(min_length=3, max_length=3)]
    confidence: float = Field(ge=0, le=1)
    observations: int = Field(ge=1)
    last_stamp_ns: int = Field(gt=0)


class SemanticMap(BaseModel):
    model_config = ConfigDict(strict=True)
    frame_id: Literal["map"]
    map_version: Version
    objects: list[SemanticObject] = Field(max_length=5000)

    @model_validator(mode="after")
    def unique_objects(self):
        if len({obj.id for obj in self.objects}) != len(self.objects):
            raise ValueError("地图物体 ID 重复")
        return self


def normalized(value):
    return " ".join(value.casefold().split())

