"""Start and stop the explicitly requested SENSE ROS 2 stack."""
import os
from pathlib import Path
import subprocess
from threading import RLock

from pydantic import BaseModel, ConfigDict, Field
from typing import Literal

ROOT = Path(__file__).resolve().parents[2]
UNIT = "sense-board-stack.service"
MAPS = ROOT / "save/maps"


class StackRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    mode: Literal["mapping", "navigation"]
    database: str | None = Field(default=None, min_length=1, max_length=512)


class RosStack:
    def __init__(self):
        self.lock = RLock()

    def state(self):
        active = subprocess.run(
            ["systemctl", "--user", "is-active", UNIT], capture_output=True, text=True
        ).returncode == 0
        command = subprocess.run(
            ["systemctl", "--user", "show", UNIT, "-p", "ExecStart", "--value"],
            capture_output=True, text=True, check=False,
        ).stdout
        mode = "navigation" if "with_navigation:=true" in command else "mapping"
        return {"running": active, "mode": mode if active else None}

    @staticmethod
    def available_maps():
        return sorted(path.relative_to(ROOT).as_posix()
                      for path in MAPS.glob("*/sense_slam_*.db")
                      if path.is_file() and path.stat().st_size > 0)

    def start(self, request):
        with self.lock:
            if self.state()["running"]:
                raise ValueError("机器人栈已经运行。请先停止，再切换模式。")
            database = None
            if request.mode == "navigation":
                if not request.database or request.database not in self.available_maps():
                    raise ValueError("请选择 save/maps 下已有的有效地图文件。")
                database = (ROOT / request.database).resolve()
                if not database.is_relative_to(MAPS.resolve()) or not database.is_file():
                    raise ValueError("地图路径无效。")
            elif request.database is not None:
                raise ValueError("建图模式不接受地图路径。")

            env_file = Path.home() / ".config/sense-agent/gateway.env"
            variables = {}
            for line in env_file.read_text().splitlines():
                key, separator, value = line.partition("=")
                if separator and key in {"ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION"}:
                    variables[key] = value.strip().strip("'\"")
            variables.setdefault("ROS_DOMAIN_ID", "0")
            variables.setdefault("ROS_LOCALHOST_ONLY", "0")

            args = [
                "with_navigation:=true" if request.mode == "navigation" else "with_navigation:=false",
                f"agent_python:={os.environ.get('SENSE_AGENT_PYTHON', str(Path.home()/'.local/share/sense-agent/venv/bin/python'))}",
            ]
            if database:
                args.append(f"saved_database:={database}")
            command = [
                "systemd-run", "--user", "--unit=sense-board-stack", "--collect",
                "--property=Type=exec", "--property=KillMode=mixed",
                "--property=KillSignal=SIGINT", "--property=TimeoutStopSec=45s",
                f"--working-directory={ROOT}",
            ]
            command.extend(f"--setenv={key}={value}" for key, value in variables.items())
            shell_command = (
                "source /opt/ros/humble/setup.bash && "
                f"source '{ROOT}/ros2_ws/install/setup.bash' && "
                f"export SENSE_PROJECT_ROOT='{ROOT}' && "
                f"exec ros2 launch '{ROOT}/cloud_agent/deploy/board.launch.py' "
                + " ".join(args)
            )
            command.extend(["/bin/bash", "-lc", shell_command])
            subprocess.run(command, check=True, capture_output=True, text=True, timeout=12)
            return {"running": True, "mode": request.mode, "database": request.database}

    def stop(self):
        with self.lock:
            if self.state()["running"]:
                subprocess.run(["systemctl", "--user", "stop", UNIT],
                               check=True, capture_output=True, text=True, timeout=55)
            return {"running": False, "mode": None}
