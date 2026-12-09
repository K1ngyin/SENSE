"""Start the semantic map ROS node with the deployed RKNN Python environment."""

import os
from pathlib import Path
import sys


def run(module):
    configured = os.environ.get("SENSE_PROJECT_ROOT")
    if configured:
        root = Path(configured).expanduser().resolve()
    else:
        root = next((path for path in Path(__file__).resolve().parents
                     if (path / "ros2_ws").is_dir()), Path.home() / "project" / "SENSE")
    detector = root / "yolo_rk3588"
    python = str(detector / ".venv" / "bin" / "python")
    if not os.access(python, os.X_OK):
        raise SystemExit(f"RKNN environment missing. Run {detector / 'setup_rk3588.sh'} first.")
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(detector), env.get("PYTHONPATH"))))
    os.execve(python, [python, "-m", module, *sys.argv[1:]], env)



def main():
    run("semantic.semantic_map_node")


def export():
    run("semantic.semantic_overlay")
