"""Read-only validation of RTAB-Map databases for live localization."""

from contextlib import closing
import sqlite3


def validate_navigation_map(path):
    if not path.is_file():
        raise RuntimeError(f"Navigation requires database_path:=/path/to/map.db (missing {path})")
    try:
        with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)) as database:
            if not database.execute("SELECT 1 FROM Feature LIMIT 1").fetchone():
                raise RuntimeError("Map has no visual features. Remap with loop_closure:=true.")
            if not database.execute(
                "SELECT 1 FROM Data WHERE cell_size > 0 AND "
                "(ground_cells IS NOT NULL OR obstacle_cells IS NOT NULL "
                "OR empty_cells IS NOT NULL) LIMIT 1"
            ).fetchone():
                raise RuntimeError("Navigation requires a map with occupancy grid data.")
    except sqlite3.Error as exc:
        raise RuntimeError(f"Cannot read RTAB-Map database {path}: {exc}") from exc
