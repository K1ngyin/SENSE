"""List saved SLAM maps and their matching semantic overlays."""

import json
from pathlib import Path

from .bag_sessions import MAP_DIR


def saved_maps():
    from sense_slam.navigation_map import validate_navigation_map

    root = MAP_DIR.resolve()
    maps = {}
    for candidate in sorted(root.rglob("sense_slam_*.db"), reverse=True):
        path = candidate.resolve()
        if not path.is_relative_to(root) or not path.is_file() or not path.stat().st_size:
            continue
        key = path.relative_to(root).as_posix()
        try:
            validate_navigation_map(path)
        except RuntimeError:
            can_navigate = False
        else:
            can_navigate = True
        maps[key] = {
            "path": path, "name": path.parent.name if path.stem == f"sense_slam_{path.parent.name}" else key,
            "can_navigate": can_navigate, "preview": semantic_preview(path),
        }
    return maps


def semantic_preview(path):
    image = path.with_name("semantic_map.png").resolve()
    if image.parent != path.parent or not image.is_file():
        return None
    try:
        snapshot = json.loads(path.with_name("semantic_map.json").read_text(encoding="utf-8"))
        if snapshot["frame_id"] == "map" and Path(snapshot["slam_database"]).name == path.name:
            return image
    except FileNotFoundError:
        if list(path.parent.glob("*.db")) == [path]:
            return image
    except (OSError, ValueError, TypeError, KeyError):
        pass
    return None
