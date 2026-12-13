"""Supervise ROS 2 recording, replay and mapping on the board's desktop."""

import asyncio
from contextlib import closing
from dataclasses import dataclass, field
from datetime import datetime
import json
import logging
import os
from pathlib import Path
import signal
import sqlite3
import subprocess

import yaml

from .output_log import drain_mirrors, mirror_output
from .operation_log import LOG_TIMEZONE

ROOT = Path(__file__).resolve().parents[2]
WORKSPACE = ROOT / "ros2_ws"
BAG_DIR = ROOT / "save" / "rosbag"
MAP_DIR = ROOT / "save" / "maps"
SLAM = ROOT / "ros2_ws" / "src" / "sense_slam"
EXPLORE = ROOT / "ros2_ws" / "src" / "sense_explore"
EXPLORATION_VELOCITY = "/sense/web_explore/cmd_vel"
NAVIGATION_VELOCITY = "/sense/web_navigation/cmd_vel"
REBUILD_TOPICS = (
    "/camera/color/image_raw", "/camera/color/camera_info", "/camera/depth/image_raw",
    "/wheel/odom_raw", "/imu/data_raw", "/tf_static",
)
RECORD_TOPICS = (
    *REBUILD_TOPICS, "/camera/depth/camera_info", "/tf", "/odometry/filtered", "/wheel/odom",
    "/map", "/robot_description", "/semantic_map/markers", "/semantic_map/objects",
)
DISPLAY_KEYS = ("DISPLAY", "WAYLAND_DISPLAY", "XAUTHORITY", "XDG_RUNTIME_DIR", "DBUS_SESSION_BUS_ADDRESS")
LOG = logging.getLogger(__name__)


@dataclass(frozen=True)
class Bag:
    name: str
    path: Path
    topics: frozenset
    duration: int

    @property
    def can_rebuild(self):
        return all(topic in self.topics for topic in REBUILD_TOPICS)


def available_bags():
    bags = {}
    for metadata in sorted(BAG_DIR.rglob("metadata.yaml"), reverse=True):
        directory = metadata.parent
        if not metadata.resolve().is_relative_to(BAG_DIR.resolve()):
            continue
        try:
            info = yaml.safe_load(metadata.read_text())["rosbag2_bagfile_information"]
            files = info["relative_file_paths"]
            if not files or not all(
                (directory / name).resolve().is_relative_to(directory.resolve())
                and (directory / name).is_file()
                for name in files
            ):
                continue
            topics = frozenset(item["topic_metadata"]["name"] for item in info["topics_with_message_count"]
                               if item["message_count"] > 0)
            duration = round(info["duration"]["nanoseconds"] / 1_000_000_000)
        except (OSError, UnicodeError, yaml.YAMLError, KeyError, TypeError, ValueError):
            LOG.warning("Cannot read bag metadata at %s", metadata)
            continue
        if topics:
            name = directory.relative_to(BAG_DIR).as_posix()
            bags[name] = Bag(name, directory, topics, duration)
    return bags


def display_has_monitor(env):
    try:
        result = subprocess.run(["xrandr", "--listmonitors"], env=env, capture_output=True,
                                text=True, timeout=2, check=True)
    except (OSError, subprocess.SubprocessError):
        return False
    return any(line.startswith("Monitors: ") and line != "Monitors: 0" for line in result.stdout.splitlines())


def desktop_environment():
    result = subprocess.run(["systemctl", "--user", "show-environment"],
                            capture_output=True, text=True, check=True, timeout=4)
    desktop = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
    env = os.environ.copy()
    env.pop("DEEPSEEK_API_KEY", None)
    env.setdefault("PYTHONUNBUFFERED", "1")
    for key in DISPLAY_KEYS:
        env.pop(key, None)
        if desktop.get(key):
            env[key] = desktop[key]
    # Keep all replayed ROS topics local and separate from the live robot domain.
    env.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="72" if env.get("ROS_DOMAIN_ID") == "71" else "71",
               SENSE_PROJECT_ROOT=str(ROOT))
    if env.get("DISPLAY") and display_has_monitor(env):
        return env

    # A headless Xorg session can report no monitors even with a live VNC desktop.
    fallback = dict(env, XAUTHORITY=str(Path.home() / ".Xauthority"))
    fallback.pop("WAYLAND_DISPLAY", None)
    for socket in sorted(Path("/tmp/.X11-unix").glob("X[0-9]*")):
        if socket.name[1:].isdigit():
            fallback["DISPLAY"] = ":" + socket.name[1:]
            if display_has_monitor(fallback):
                return fallback
    if env.get("WAYLAND_DISPLAY") and not env.get("DISPLAY"):
        return env
    raise RuntimeError("未找到可用的板端显示器或 VNC 桌面。")


def make_rviz_config(path, mode, topics):
    preset = EXPLORE / "rviz" / "sense_explore.rviz" if mode == "explore" else SLAM / "rviz" / "sense_slam.rviz"
    config = yaml.safe_load(preset.read_text())
    manager = config["Visualization Manager"]
    frame = "map" if mode != "playback" or "/map" in topics else "odom"
    manager["Global Options"]["Fixed Frame"] = frame
    manager["Views"]["Current"]["Target Frame"] = frame
    channels = set(topics)
    if mode != "playback":
        channels.update({"/map", "/odometry/filtered", "/robot_description",
                         "/semantic_map/markers", "/semantic_map/rgb_detections"})
    displays = []
    for display in manager["Displays"]:
        channel = display.get("Topic", {}).get("Value")
        if mode == "playback" and channel == "/semantic_map/rgb_detections":
            channel = display["Topic"]["Value"] = "/camera/color/image_raw"
        if channel in channels or display["Name"] in {"Grid", "TF"}:
            display["Enabled"] = True
            displays.append(display)
    manager["Displays"] = displays
    path.write_text(yaml.safe_dump(config, sort_keys=False))


def map_outputs(path):
    try:
        with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)) as database:
            if database.execute("SELECT 1 FROM Node LIMIT 1").fetchone() is None:
                return None, None
    except sqlite3.Error:
        return None, None

    semantic = path.with_name("semantic_map.json")
    semantic_path = None
    try:
        snapshot = json.loads(semantic.read_text(encoding="utf-8"))
        if (snapshot["frame_id"] == "map" and snapshot["map_version"] == path.parent.name
                and snapshot["slam_database"] == str(path) and isinstance(snapshot["objects"], list)
                and snapshot["stats"]["inferred_frames"] > 0
                and snapshot["stats"]["paired_frames"] > 0):
            semantic_path = semantic.relative_to(ROOT).as_posix()
    except (OSError, ValueError, TypeError, KeyError):
        pass
    return path.relative_to(ROOT).as_posix(), semantic_path


def make_language_rviz_config(path):
    config = yaml.safe_load((SLAM / "rviz" / "navigation.rviz").read_text())
    manager = config["Visualization Manager"]
    manager["Tools"] = [tool for tool in manager["Tools"] if tool["Class"] != "nav2_rviz_plugins/GoalTool"]
    config["Panels"] = [panel for panel in config["Panels"] if panel["Class"] != "nav2_rviz_plugins/Navigation 2"]
    manager["Displays"].append({
        "Class": "rviz_default_plugins/MarkerArray", "Name": "Selected semantic target",
        "Enabled": True, "Value": True,
        "Topic": {"Value": "/navigation/semantic_target", "Durability Policy": "Transient Local",
                  "Reliability Policy": "Reliable", "History Policy": "Keep Last", "Depth": 1},
    })
    manager["Displays"].append({
        "Class": "rviz_default_plugins/Marker", "Name": "Semantic goal", "Enabled": True, "Value": True,
        "Topic": {"Value": "/navigation/semantic_goal", "Durability Policy": "Transient Local",
                  "Reliability Policy": "Reliable", "History Policy": "Keep Last", "Depth": 1},
    })
    path.write_text(yaml.safe_dump(config, sort_keys=False))


async def stop_process(process, timeout=3, *, group=False):
    if process is None or process.returncode is not None:
        return
    try:
        if group:
            os.killpg(process.pid, signal.SIGINT)
        else:
            process.send_signal(signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        await asyncio.wait_for(process.wait(), timeout)
    except asyncio.TimeoutError:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        await process.wait()
        LOG.warning("Forced shutdown of ROS session process %s", process.pid)


async def build_ros_environment(package, env, log_path, stop):
    command = """source /opt/ros/humble/setup.bash >&2
colcon build --packages-up-to "$1" >&2
source install/local_setup.bash >&2
exec /usr/bin/env -0"""
    process = await asyncio.create_subprocess_exec(
        "/bin/bash", "-ec", command, "sense-build", package, cwd=WORKSPACE, env=env,
        stdin=subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
        start_new_session=True,
    )
    output = asyncio.create_task(mirror_output(process.stderr, log_path))
    completed = asyncio.create_task(process.stdout.read())
    cancelled = asyncio.create_task(stop.wait())
    try:
        await asyncio.wait({completed, cancelled}, return_when=asyncio.FIRST_COMPLETED)
        if stop.is_set():
            return None
        stdout = completed.result()
        if await process.wait():
            raise RuntimeError(f"ROS 节点构建失败，请查看 runs/{log_path.parent.name}/{log_path.name}。")
        return dict(os.fsdecode(item).split("=", 1) for item in stdout.split(b"\0") if item)
    finally:
        await stop_process(process, timeout=5, group=True)
        cancelled.cancel()
        await asyncio.gather(completed, cancelled, return_exceptions=True)
        await drain_mirrors([output])


@dataclass
class Run:
    mode: str
    bag: Bag | None
    id: str = field(default_factory=lambda: datetime.now(LOG_TIMEZONE).strftime("%Y%m%d_%H%M%S_%f"))
    phase: str = "starting"
    message: str = ""
    map_path: str | None = None
    semantic_map_path: str | None = None
    recording_path: str | None = None
    selected_map: Path | None = None
    target_object_id: int | None = None
    ros_environment: dict | None = field(default=None, repr=False)
    ros_started: asyncio.Event = field(default_factory=asyncio.Event, repr=False)
    stop: asyncio.Event = field(default_factory=asyncio.Event)

    @property
    def selected_map_id(self):
        return self.selected_map.relative_to(MAP_DIR.resolve()).as_posix() if self.selected_map else None

    def public(self, active):
        return {"id": self.id, "mode": self.mode, "bag": self.bag.name if self.bag else None, "phase": self.phase,
                "active": active, "message": self.message, "map_path": self.map_path,
                "selected_map": self.selected_map_id,
                "semantic_map_path": self.semantic_map_path, "recording_path": self.recording_path}


class BagSessions:
    def __init__(self, operation_log):
        self.log = operation_log
        self.motion_enabled = os.environ.get("SENSE_MOTION_ENABLED") == "1"
        self.run = None
        self.task = None

    def state(self):
        return self.run.public(not self.task.done()) if self.run else None

    def start(self, mode, bag=None, *, selected_map=None, target_object_id=None):
        if self.task and not self.task.done():
            raise ValueError("请先结束当前操作。")
        if mode in {"explore", "navigation", "language_navigation"} and not self.motion_enabled:
            raise ValueError("板端运动权限已关闭。")
        if mode == "rebuild" and not bag.can_rebuild:
            raise ValueError("该 rosbag 缺少重建地图所需的话题。")
        self.run = Run(mode, bag, selected_map=selected_map, target_object_id=target_object_id)
        self.task = asyncio.create_task(self._work(self.run))
        self._update(self.run, "starting")
        return self.state()

    def stop(self, run_id):
        if self.run is None or self.run.id != run_id:
            raise ValueError("该操作已经结束，请刷新页面状态。")
        if not self.task.done() and not self.run.stop.is_set():
            self.run.stop.set()
            self._update(self.run, "stopping")
        return self.state()

    async def close(self):
        if self.task:
            if not self.task.done():
                self.stop(self.run.id)
            await self.task

    def _update(self, run, phase, message=""):
        run.phase, run.message = phase, message
        self.log.write("bag.status", run_id=run.id, mode=run.mode, bag=run.bag.name if run.bag else None,
                       phase=phase, message=message, map_path=run.map_path,
                       selected_map=run.selected_map_id,
                       semantic_map_path=run.semantic_map_path, recording_path=run.recording_path)

    async def _work(self, run):
        work_dir = self.log.directory / "runs" / run.id
        map_file = MAP_DIR / run.id / f"sense_slam_{run.id}.db"
        exploring = run.mode == "explore"
        navigating = run.mode in {"navigation", "language_navigation"}
        recording = run.mode in {"record", "explore"}
        record_topics = (*RECORD_TOPICS, "/explore/path") if exploring else RECORD_TOPICS
        recording_dir = BAG_DIR / f"slam_{run.id}"
        rviz = slam = stream = explorer = None
        waiters = []
        mirrors = []
        phase, message = "stopped", ""

        def watch(awaitable):
            task = asyncio.create_task(awaitable)
            waiters.append(task)
            return task

        try:
            env = await asyncio.to_thread(desktop_environment)
            if run.stop.is_set():
                return
            self.log.write("bag.desktop", run_id=run.id, display=env.get("DISPLAY") or env["WAYLAND_DISPLAY"])
            env["SENSE_SLAM_RUN_ID"] = run.id
            work_dir.mkdir(mode=0o700, parents=True)
            if run.stop.is_set():
                return
            self._update(run, "building")
            env = await build_ros_environment("sense_explore" if exploring else "sense_slam",
                                              env, work_dir / "build.log", run.stop)
            if env is None or run.stop.is_set():
                return
            self._update(run, "starting")
            env["ROS_LOG_DIR"] = str(work_dir)
            ros_log = work_dir / "ros.log"
            ros_log.touch()
            async def spawn(*args):
                process = await asyncio.create_subprocess_exec(
                    *args, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                    stdout=asyncio.subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True,
                )
                mirrors.append(asyncio.create_task(mirror_output(process.stdout, ros_log)))
                return process

            if navigating:
                env["SENSE_SLAM_LOG_DIR"] = str(work_dir)
                extra = []
                if run.mode == "language_navigation":
                    config = work_dir / "navigation.rviz"
                    make_language_rviz_config(config)
                    extra.append(f"nav_rviz_config:={config}")
                    if run.target_object_id is not None:
                        extra.append(f"nav_target_object_id:={run.target_object_id}")
                slam = await spawn(
                    "ros2", "launch", str(SLAM / "launch" / "sense_slam.launch.py"),
                    "navigation:=true", "nav_rviz:=true", f"database_path:={run.selected_map}",
                    f"chassis_cmd_vel_topic:={NAVIGATION_VELOCITY}",
                    f"navigation_output_topic:={NAVIGATION_VELOCITY}",
                    *extra,
                )
                run.ros_environment = env
                run.ros_started.set()
                if not run.stop.is_set():
                    self._update(run, "running")
                stop = watch(run.stop.wait())
                exited = watch(slam.wait())
                done, _ = await asyncio.wait({stop, exited}, return_when=asyncio.FIRST_COMPLETED)
                if exited in done and exited.result() and not run.stop.is_set():
                    raise RuntimeError("导航程序已退出，请查看板端运行日志。")
                return

            config = work_dir / "desktop.rviz"
            make_rviz_config(config, run.mode, record_topics if recording else run.bag.topics)
            rviz_clock = "use_sim_time:=false" if recording else "use_sim_time:=true"
            rviz = await spawn("rviz2", "-d", str(config), "--ros-args", "-p", rviz_clock)
            if run.stop.is_set():
                return
            if recording:
                BAG_DIR.mkdir(parents=True, exist_ok=True)
                stream = await spawn("ros2", "bag", "record", "-o", str(recording_dir), *record_topics)
            if run.mode != "playback" and not run.stop.is_set():
                if exploring:
                    input_mode = f"chassis_cmd_vel_topic:={EXPLORATION_VELOCITY}"
                else:
                    input_mode = "chassis_feedback_only:=true" if recording else "replay:=true"
                slam = await spawn("ros2", "launch", str(SLAM / "launch" / "sense_slam.launch.py"),
                                   input_mode, "semantic_map:=true", f"database_path:={map_file}")
            if run.stop.is_set():
                return
            if exploring:
                explorer = await spawn(
                    "/bin/bash", "-ec",
                    'prefix=$(ros2 pkg prefix sense_explore); exec "$prefix/lib/sense_explore/explore" "$@"',
                    "sense-explore", "--ros-args", "-p", "move:=true",
                    "-p", "require_chassis_feedback:=true", "-p", "right_turn_positive:=false",
                    "-p", "reverse_distance:=0.0", "-r", f"/cmd_vel:={EXPLORATION_VELOCITY}",
                )
            if not recording:
                command = ["ros2", "bag", "play", str(run.bag.path), "--clock", "--delay", "3",
                           "--disable-keyboard-controls"]
                if slam:
                    command.extend(("--topics", *REBUILD_TOPICS, "--remap", "/tf_static:=/sense/replay/tf_static"))
                stream = await spawn(*command)

            stop = watch(run.stop.wait())
            desktop_exit = watch(rviz.wait())
            stream_exit = watch(stream.wait())
            started = {stop, desktop_exit, stream_exit}
            slam_exit = watch(slam.wait()) if slam else None
            if slam_exit:
                started.add(slam_exit)
            explorer_exit = watch(explorer.wait()) if explorer else None
            if explorer_exit:
                started.add(explorer_exit)
            if not run.stop.is_set():
                self._update(run, "running")
            active, _ = await asyncio.wait(started, return_when=asyncio.FIRST_COMPLETED)
            if stop in active or run.stop.is_set():
                return
            if desktop_exit in active:
                if desktop_exit.result():
                    raise RuntimeError("RViz 启动或运行失败，请查看板端运行日志。")
                return
            if slam_exit in active:
                raise RuntimeError("SLAM 提前退出，请查看板端运行日志。")
            if explorer_exit in active:
                raise RuntimeError("自主探索提前退出，已结束本次运行。请查看板端运行日志。")
            if recording:
                raise RuntimeError("rosbag 录制提前退出，请查看板端运行日志。")
            if stream_exit.result():
                raise RuntimeError("rosbag 回放失败，请查看板端运行日志。")
            if slam:
                self._update(run, "saving")
                await stop_process(slam, timeout=12)
                run.map_path, run.semantic_map_path = await asyncio.to_thread(map_outputs, map_file)
                if not run.map_path:
                    raise RuntimeError("回放结束，但没有生成有效地图。")
                if not run.semantic_map_path:
                    raise RuntimeError("栅格地图已保存，语义建图未生成有效结果。请查看板端运行日志。")
            if not run.stop.is_set():
                self._update(run, "complete")
                await asyncio.wait({stop, desktop_exit}, return_when=asyncio.FIRST_COMPLETED)
                if not run.stop.is_set():
                    phase = "complete"
        except RuntimeError as error:
            phase, message = "failed", str(error)
        except (OSError, subprocess.SubprocessError):
            LOG.exception("Unable to start ROS processes for %s", run.id)
            phase, message = "failed", "无法启动板端程序，请查看运行日志和桌面会话。"
        except Exception:
            LOG.exception("ROS session %s failed", run.id)
            phase, message = "failed", "运行异常，请查看板端运行日志。"
        finally:
            await stop_process(explorer)
            await stop_process(stream, timeout=6 if recording else 3)
            await asyncio.gather(stop_process(slam, timeout=12), stop_process(rviz))
            await drain_mirrors(mirrors)
            if slam and not navigating and not run.map_path:
                run.map_path, run.semantic_map_path = await asyncio.to_thread(map_outputs, map_file)
            if recording and stream:
                catalog = await asyncio.to_thread(available_bags)
                recorded_bag = catalog.get(recording_dir.name)
                if recorded_bag:
                    run.recording_path = recording_dir.relative_to(ROOT).as_posix()
                if phase == "stopped":
                    if not recorded_bag:
                        phase, message = "failed", "未录到可回放的 rosbag，请查看板端运行日志。"
                    elif not recorded_bag.can_rebuild:
                        phase, message = "failed", "rosbag 已保存，但缺少重建地图所需的传感器数据。"
                    elif not run.map_path or not run.semantic_map_path:
                        phase, message = "failed", "rosbag 已保存，栅格或语义地图生成不完整。"
            for waiter in waiters:
                waiter.cancel()
            await asyncio.gather(*waiters, return_exceptions=True)
            self._update(run, phase, message)
