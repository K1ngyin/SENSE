"""Coordinate one language navigation command with the shared board session."""

import asyncio
from dataclasses import dataclass, field
import json
import logging
import sys
from uuid import uuid4

from .bag_sessions import ROOT, stop_process
from .language_match import allows_motion, interpret, match, read_map
from .output_log import drain_mirrors, mirror_output

LOG = logging.getLogger(__name__)
OUTCOMES = {"succeeded", "failed", "cancelled"}


@dataclass
class Command:
    map_id: str
    entry: dict
    instruction: str
    id: str = field(default_factory=lambda: uuid4().hex)
    query: str = "parsing"
    navigation: str = "idle"
    message: str = ""
    candidates: list = field(default_factory=list)
    selected: object | None = None
    fingerprint: tuple | None = None
    distance: float | None = None
    cancel: asyncio.Event = field(default_factory=asyncio.Event)


class LanguageNavigation:
    def __init__(self, bags, operation_log):
        self.bags = bags
        self.log = operation_log
        self.command = None
        self.job = None

    def state(self):
        cmd = self.command
        if cmd is None:
            return None
        return {
            "id": cmd.id, "map_id": cmd.map_id, "instruction": cmd.instruction,
            "query": cmd.query, "navigation": cmd.navigation, "message": cmd.message, "distance": cmd.distance,
            "selected": cmd.selected.id if cmd.selected else None,
            "candidates": [dict(item.model_dump(exclude={"aliases"}), caption=item.caption) for item in cmd.candidates],
            "active": cmd.query == "choose" or self.job is not None and not self.job.done(),
        }

    def get(self, identifier):
        if self.command is None or self.command.id != identifier:
            raise LookupError("该条命令已结束或已被新命令替换。")
        return self.command

    def update(self, cmd, message, *, query=None, navigation=None):
        if query:
            cmd.query = query
        if navigation:
            cmd.navigation = navigation
        cmd.message = message
        self.log.write("language_navigation.status", task_id=cmd.id, map_id=cmd.map_id, query=cmd.query,
                       navigation=cmd.navigation, message=message,
                       candidate_ids=[item.id for item in cmd.candidates],
                       selected=cmd.selected.id if cmd.selected else None)

    def submit(self, map_id, entry, instruction):
        state = self.state()
        if state and state["active"]:
            raise ValueError("请先结束当前自然语言导航会话。")
        self.command = cmd = Command(map_id, entry, instruction)
        self.job = asyncio.create_task(self.prepare(cmd))
        self.update(cmd, "正在解析并查询所选地图。")
        return self.state()

    def choose(self, identifier, selection):
        cmd = self.get(identifier)
        if cmd.query != "choose" or cmd.cancel.is_set():
            raise ValueError("这条命令已不在等待选择。")
        cmd.selected = next((item for item in cmd.candidates if item.id == selection), None)
        if cmd.selected is None:
            raise ValueError("请选择列表中的目标。")
        self.update(cmd, f"已选定 {cmd.selected.caption} #{cmd.selected.id}，正在构建 ROS 节点。",
                    query="matched", navigation="building")
        self.job = asyncio.create_task(self.navigate(cmd))
        return self.state()

    def finish(self, identifier):
        cmd = self.get(identifier)
        if not self.state()["active"]:
            return self.state()
        cmd.cancel.set()
        if cmd.query in {"parsing", "choose"}:
            self.update(cmd, "已取消此命令。", query="cancelled")
        elif cmd.navigation not in OUTCOMES:
            self.update(cmd, "正在结束导航。", navigation="cancelling")
        return self.state()

    async def close(self):
        if self.command:
            self.finish(self.command.id)
        if self.job:
            await self.job

    async def prepare(self, cmd):
        try:
            snapshot, cmd.fingerprint = await asyncio.to_thread(read_map, cmd.entry["path"])
            intent = await asyncio.to_thread(interpret, cmd.instruction)
            if cmd.cancel.is_set():
                return
            if intent.intent == "clarify":
                self.update(cmd, "请说明要查找或前往哪个物体。", query="clarify")
                return
            cmd.candidates = match(snapshot, intent, cmd.instruction)
            if not cmd.candidates:
                self.update(cmd, "所选地图中没有符合条件的目标。", query="not_found")
            elif intent.intent == "query" or not allows_motion(cmd.instruction):
                self.update(cmd, f"在所选地图中找到 {len(cmd.candidates)} 个匹配目标。", query="matched")
            elif len(cmd.candidates) > 1:
                self.update(cmd, f"找到 {len(cmd.candidates)} 个目标，请选择要前往的一个。", query="choose")
            else:
                cmd.selected = cmd.candidates[0]
                self.update(cmd, f"已匹配 {cmd.selected.caption} #{cmd.selected.id}，正在构建 ROS 节点。",
                            query="matched", navigation="building")
                await self.navigate(cmd)
        except ValueError as error:
            if not cmd.cancel.is_set():
                self.update(cmd, str(error), query="error")
        except Exception:
            LOG.exception("Failed to prepare language navigation %s", cmd.id)
            if not cmd.cancel.is_set():
                self.update(cmd, "解析或读取地图失败，请查看板端日志。", query="error")

    async def read_progress(self, cmd, stream):
        while line := await stream.readline():
            if cmd.cancel.is_set():
                continue
            try:
                event = json.loads(line)
                phase = event["phase"]
            except (ValueError, TypeError, KeyError):
                continue
            if "distance" in event:
                cmd.distance = event["distance"]
            if phase in {"planning", "navigating", *OUTCOMES} and phase != cmd.navigation:
                self.update(cmd, event.get("message") or cmd.message, navigation=phase)

    async def navigate(self, cmd):
        run = stack = process = None
        waiters = []
        mirrors = []
        try:
            if not cmd.entry["can_navigate"]:
                raise ValueError("该地图缺少定位所需的栅格或视觉特征。")
            _, fingerprint = await asyncio.to_thread(read_map, cmd.entry["path"])
            if cmd.fingerprint != fingerprint:
                raise ValueError("地图在查询后发生变化，请重新发布命令。")
            if cmd.cancel.is_set():
                return
            self.bags.start("language_navigation", selected_map=cmd.entry["path"], target_object_id=cmd.selected.id)
            run, stack = self.bags.run, self.bags.task
            cancelled = asyncio.create_task(cmd.cancel.wait())
            stopped = asyncio.create_task(run.stop.wait())
            ready = asyncio.create_task(run.ros_started.wait())
            waiters.extend((cancelled, stopped, ready))
            done, _ = await asyncio.wait({cancelled, stopped, ready, stack}, return_when=asyncio.FIRST_COMPLETED)
            if cancelled in done or stopped in done:
                return
            if stack in done:
                raise ValueError(run.message or "定位和导航程序未能启动。")
            self.update(cmd, "ROS 节点已构建，正在等待定位。", navigation="localizing")
            self.log.write("language_navigation.session", task_id=cmd.id, run_id=run.id, map_id=cmd.map_id)
            run_log = self.log.directory / "runs" / run.id / "ros.log"
            process = await asyncio.create_subprocess_exec(
                sys.executable, "-m", "web.backend.semantic_goal", cwd=ROOT, env=run.ros_environment,
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
                start_new_session=True,
            )
            mirrors.append(asyncio.create_task(mirror_output(process.stderr, run_log)))
            process.stdin.write(json.dumps(cmd.selected.map_xyz_m[:2]).encode())
            await process.stdin.drain()
            process.stdin.close()
            progress = asyncio.create_task(self.read_progress(cmd, process.stdout))
            waiters.append(progress)
            done, _ = await asyncio.wait({cancelled, stopped, progress, stack}, return_when=asyncio.FIRST_COMPLETED)
            if cancelled in done or stopped in done:
                return
            if stack in done:
                raise ValueError(run.message or "导航会话提前结束。")
            await progress
            await process.wait()
            if cmd.navigation not in OUTCOMES:
                raise ValueError("导航进程未返回结果，请查看板端日志。")
            if cmd.navigation == "succeeded":
                await asyncio.wait({cancelled, stopped, stack}, return_when=asyncio.FIRST_COMPLETED)
        except ValueError as error:
            if not cmd.cancel.is_set() and cmd.navigation not in OUTCOMES:
                self.update(cmd, str(error), navigation="failed")
        except Exception:
            LOG.exception("Language navigation execution failed for %s", cmd.id)
            if not cmd.cancel.is_set() and cmd.navigation not in OUTCOMES:
                self.update(cmd, "导航执行失败，请查看板端日志。", navigation="failed")
        finally:
            await stop_process(process, timeout=4)
            await drain_mirrors(mirrors)
            if run is not None:
                if not stack.done() and self.bags.run is run:
                    self.bags.stop(run.id)
                await stack
            for waiter in waiters:
                waiter.cancel()
            await asyncio.gather(*waiters, return_exceptions=True)
            if cmd.navigation not in OUTCOMES:
                self.update(cmd, "导航会话已结束。", navigation="cancelled")
