"""RTAB-Map SQLite/blob fixtures covering the local archived-grid exporter."""

from contextlib import closing
import json
from pathlib import Path
import sqlite3
import struct
import tempfile
import unittest
import zlib

from cloud_agent.saved_grid import MAX_SIDE, export_grid, load_grid


class SavedGridTest(unittest.TestCase):
    def setUp(self):
        sandbox = tempfile.TemporaryDirectory()
        self.addCleanup(sandbox.cleanup)
        self.version = "20261209_135553_251469"
        self.root = Path(sandbox.name)
        self.run = self.root / self.version
        self.run.mkdir()
        self.db = self.run / ("sense_slam_" + self.version + ".db")
        self.meta = self.run / "semantic_map.json"
        self.write_meta(f"/home/ucas/project/SENSE/maps/{self.version}/{self.db.name}")
        # Column names/types from RTAB-Map DatabaseSchema.sql.in. Use signed
        # occupancies and different rows to catch transposition or flipping.
        with closing(sqlite3.connect(self.db)) as con, con:
            con.execute("CREATE TABLE Node(id INTEGER NOT NULL PRIMARY KEY, map_id INTEGER NOT NULL, stamp FLOAT)")
            con.execute("CREATE TABLE Admin(version TEXT NOT NULL PRIMARY KEY, opt_map BLOB, "
                        "opt_map_x_min FLOAT, opt_map_y_min FLOAT, opt_map_resolution FLOAT)")
            con.executemany("INSERT INTO Node VALUES(?, 0, ?)", [(1, 10.5), (2, 20.75)])
            con.execute("INSERT INTO Admin VALUES('0.22.1', ?, -3.1, 2.6, 0.05)", (self.blob(),))

    def write_meta(self, recorded_path):
        self.meta.write_text(json.dumps({"frame_id": "map", "map_version": self.version,
                                         "slam_database": recorded_path}), encoding="utf-8")

    @staticmethod
    def blob(data=b"\xff\x00\x64\x2a\x00\xff", height=2, width=3, dtype=1):
        return zlib.compress(data) + struct.pack("<iii", height, width, dtype)

    def test_row_major_grid_origin_unknown_and_archive_timestamp(self):
        output = self.root / "grid.json"
        export_grid(self.run, output)
        payload = json.loads(output.read_text(encoding="utf-8"))
        self.assertEqual(payload, {
            "width": 3, "height": 2, "resolution": 0.05, "map_version": self.version,
            "frame_id": "map", "origin": {"x": -3.1, "y": 2.6, "yaw": 0},
            "stamp": "1970-01-01T00:00:20.750000+00:00", "data": [-1, 0, 100, 42, 0, -1],
        })
        self.assertEqual({p.name for p in self.run.iterdir()}, {self.meta.name, self.db.name})

    def test_existing_files_are_never_replaced(self):
        original = self.db.read_bytes()
        with self.assertRaises(FileExistsError):
            export_grid(self.run, self.db)
        self.assertEqual(self.db.read_bytes(), original)

    def test_requires_closed_database_without_sidecars(self):
        for suffix in ("-journal", "-wal", "-shm"):
            path = Path(str(self.db) + suffix)
            path.touch()
            with self.subTest(suffix=suffix), self.assertRaisesRegex(ValueError, "日志"):
                load_grid(self.run)
            path.unlink()

    def test_database_is_bound_to_recorded_basename_and_run(self):
        for name in ("absent.db", f"../{self.db.name}", f"/other/20261209_000000_111111/{self.db.name}"):
            self.write_meta(name)
            with self.subTest(name=name), self.assertRaises(ValueError):
                load_grid(self.run)

    def test_malformed_stream_or_dimension_is_rejected_before_publication(self):
        cases = [None, b"broken", self.blob(dtype=0), self.blob(height=MAX_SIDE + 1),
                 self.blob(height=1000, width=2000), self.blob(data=b"\xfe" * 6),
                 self.blob(data=b"\x00" * 5), self.blob(data=b"\x00" * 500),
                 self.blob()[:-13] + self.blob()[-12:],
                 self.blob()[:-12] + b"extra" + self.blob()[-12:]]
        for i, bad in enumerate(cases):
            with closing(sqlite3.connect(self.db)) as con, con:
                con.execute("UPDATE Admin SET opt_map=?", (bad,))
            target = self.root / "invalid.json"
            with self.subTest(i=i), self.assertRaises(ValueError):
                export_grid(self.run, target)
            self.assertFalse(target.exists())

    def test_missing_recorded_time_requires_explicit_valid_ros_time(self):
        with closing(sqlite3.connect(self.db)) as con, con:
            con.execute("DELETE FROM Node")
        with self.assertRaisesRegex(ValueError, "--stamp"):
            load_grid(self.run)
        exact = "2026-12-09T13:55:00.123456789+08:00"
        self.assertEqual(load_grid(self.run, exact)["stamp"], exact)
        for invalid in ("2026-12-09T13:55:00", "2026-13-09T13:55:00Z", "soon"):
            with self.subTest(stamp=invalid), self.assertRaises(ValueError):
                load_grid(self.run, invalid)
