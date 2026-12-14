"""Current vehicle database integrity and offline recovery."""

import sqlite3
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch


class ImportTests(unittest.TestCase):
    def test_schema_primary_keys_and_foreign_keys(self):
        from minimal_vehicle.database import Database, database_path

        with tempfile.TemporaryDirectory() as directory:
            self.assertEqual(
                database_path({}, Path(directory)), (Path(directory) / "vehicle.db").resolve()
            )
            database = Database(Path(directory) / "vehicle.sqlite3")
            with database.connect() as db:
                for (table,) in db.execute("SELECT name FROM sqlite_master WHERE type='table'"):
                    keys = [
                        (row[1], row[2])
                        for row in db.execute(f"PRAGMA table_info({table})")
                        if row[5]
                    ]
                    self.assertEqual(keys, [("id", "TEXT" if table == "maps" else "INTEGER")])
                self.assertEqual(db.execute("PRAGMA foreign_keys").fetchone()[0], 1)
                self.assertEqual(
                    [
                        (row[2], row[3], row[4])
                        for row in db.execute("PRAGMA foreign_key_list(map_operations)")
                    ],
                    [("maps", "map_id", "id")],
                )
                self.assertEqual(db.execute("PRAGMA foreign_key_check").fetchall(), [])
                self.assertIsNone(
                    db.execute(
                        "SELECT 1 FROM sqlite_master WHERE name='map_checkpoints'"
                    ).fetchone()
                )

    def test_old_schema_requires_offline_rebuild(self):
        from minimal_vehicle.database import Database

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "old.db"
            with sqlite3.connect(path) as db:
                db.execute("CREATE TABLE schema_migrations (migration_key TEXT)")
                db.execute("INSERT INTO schema_migrations VALUES ('schema:1')")
            before = path.read_bytes()
            with self.assertRaisesRegex(ValueError, "schema"):
                Database(path)
            self.assertEqual(path.read_bytes(), before)


class RebuildTests(unittest.TestCase):
    def legacy(self, root):
        source = root / "old.db"
        with sqlite3.connect(source) as db:
            for statement in LEGACY_SCHEMA:
                db.execute(statement)
            db.execute("INSERT INTO schema_migrations VALUES (1,'schema:1',100)")
            db.execute("INSERT INTO schema_migrations VALUES (2,'import:maps:v1',101)")
            db.execute("INSERT INTO maps VALUES ('a','Active',7,4,NULL,1)")
            db.execute("INSERT INTO maps VALUES ('b','Deleted',3,2,123,2)")
            for number, map_id in ((1, "a"), (2, "b")):
                db.execute(
                    """INSERT INTO map_checkpoints
                    (id,map_id,map_generation,checkpoint_key,posegraph,scan_data,raster,fixed_payload)
                    VALUES (?,?,4,'old',zeroblob(4000000),zeroblob(4000000),
                            zeroblob(4000000),zeroblob(4000000))""",
                    (number, map_id),
                )
            db.execute("INSERT INTO map_selection VALUES (1,'robot','a',9)")
            db.execute("INSERT INTO map_operations VALUES (1,'create','a','create',9,NULL)")
            db.execute(
                "INSERT INTO map_operations VALUES (2,'delete','b','delete',8,'unavailable')"
            )
            db.execute("INSERT INTO driving_settings VALUES (1,'robot',2,.1,.2,.3,.4,.1,.05,88)")
            db.execute("""INSERT INTO imu_calibrations VALUES
                (3,'robot','/imu','gyro',.001,100,1,.9,.9,0,.002,.001,1,99)""")
            db.execute("""INSERT INTO imu_calibration_jobs VALUES
                (2,'robot','job','/imu','saved',NULL,3,100,.001,1)""")
        return source

    def test_rebuild_copies_only_light_columns_and_advances_generations(self):
        from minimal_vehicle.database import Database
        from minimal_vehicle.map_storage import MapStorage
        from minimal_vehicle.rebuild_database import rebuild

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = self.legacy(root)
            output = root / "light.db"
            before = source.read_bytes()
            stamp = source.stat()
            real_connect = sqlite3.connect
            reads = []

            def connect(path, *args, **kwargs):
                db = real_connect(path, *args, **kwargs)
                if kwargs.get("uri") and "?mode=ro" in str(path):

                    def authorize(action, table, column, *_):
                        if action == sqlite3.SQLITE_READ:
                            reads.append((table, column))
                            if table == "map_checkpoints":
                                return sqlite3.SQLITE_DENY
                        return sqlite3.SQLITE_OK

                    db.set_authorizer(authorize)
                return db

            with patch("minimal_vehicle.rebuild_database.sqlite3.connect", connect):
                rebuild(source, output)
            self.assertTrue(reads)
            self.assertEqual(source.read_bytes(), before)
            self.assertEqual(source.stat().st_mtime_ns, stamp.st_mtime_ns)
            self.assertLess(output.stat().st_size, 100_000)
            with sqlite3.connect(source) as old, Database(output).connect() as new:
                for table in (
                    "driving_settings",
                    "imu_calibrations",
                    "imu_calibration_jobs",
                    "map_operations",
                ):
                    self.assertEqual(
                        new.execute(f"SELECT * FROM {table}").fetchall(),
                        old.execute(f"SELECT * FROM {table}").fetchall(),
                    )
                self.assertEqual(
                    new.execute(
                        "SELECT id,name,version,generation,deleted_at_us FROM maps ORDER BY id"
                    ).fetchall(),
                    [("a", "Active", 7, 5, None), ("b", "Deleted", 3, 3, 123)],
                )
                self.assertEqual(
                    new.execute("SELECT * FROM map_selection").fetchall(), [(1, "robot", "a", 10)]
                )
                self.assertEqual(
                    new.execute(
                        "SELECT checkpoint_key,posegraph_path,scan_data_path FROM maps"
                    ).fetchall(),
                    [(None,) * 3] * 2,
                )
                self.assertEqual(new.execute("PRAGMA integrity_check").fetchall(), [("ok",)])
            storage = MapStorage(root, database=Database(output), robot_id="robot")
            catalog = storage.open()
            self.assertEqual((catalog.active_id, catalog.generation), ("a", 10))
            self.assertIsNone(catalog.entries["a"].checkpoint_id)
            self.assertEqual(storage.receipt("create").generation, 9)
            self.assertNotEqual(source.stat().st_ino, output.stat().st_ino)

    def test_rebuild_refuses_source_alias_existing_output_journal_and_unknown_schema(self):
        from minimal_vehicle.rebuild_database import rebuild

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = self.legacy(root)
            before = source.read_bytes()
            alias = root / "alias.db"
            alias.symlink_to(source)
            existing = root / "exists.db"
            existing.write_bytes(b"keep")
            for destination in (source, alias, existing):
                with self.assertRaises((ValueError, FileExistsError)):
                    rebuild(source, destination)
            output = root / "light.db"
            for suffix in ("-journal", "-wal", "-shm"):
                sidecar = Path(str(source) + suffix)
                sidecar.write_bytes(b"unrecovered")
                with self.assertRaisesRegex(ValueError, "recover|sidecar"):
                    rebuild(source, output)
                sidecar.unlink()
                self.assertFalse(output.exists())
            self.assertEqual(source.read_bytes(), before)
            with sqlite3.connect(source) as db:
                db.execute("ALTER TABLE maps ADD COLUMN unknown TEXT")
            with self.assertRaisesRegex(ValueError, "schema"):
                rebuild(source, output)
            self.assertFalse(output.exists())
            self.assertEqual(existing.read_bytes(), b"keep")


# Actual schema:1 fixture, including the retired BLOB table.
LEGACY_SCHEMA = (
    """CREATE TABLE schema_migrations (
        id INTEGER PRIMARY KEY, migration_key TEXT NOT NULL UNIQUE,
        applied_at_us INTEGER NOT NULL)""",
    """CREATE TABLE driving_settings (
        id INTEGER PRIMARY KEY, robot_id TEXT NOT NULL, version INTEGER NOT NULL,
        low_linear_mps REAL NOT NULL, high_linear_mps REAL NOT NULL,
        low_angular_rps REAL NOT NULL, high_angular_rps REAL NOT NULL,
        reverse_linear_mps REAL NOT NULL, degraded_linear_mps REAL NOT NULL,
        saved_at_us INTEGER, UNIQUE(robot_id, version))""",
    """CREATE TABLE imu_calibrations (
        id INTEGER PRIMARY KEY, robot_id TEXT NOT NULL, source_topic TEXT NOT NULL,
        frame_id TEXT NOT NULL, bias_z_rad_s REAL NOT NULL, sample_count INTEGER NOT NULL,
        duration_s REAL NOT NULL, stamp_span_s REAL NOT NULL,
        receipt_span_s REAL NOT NULL, min_rad_s REAL NOT NULL,
        max_rad_s REAL NOT NULL, stddev_rad_s REAL NOT NULL, version INTEGER NOT NULL,
        saved_at_us INTEGER)""",
    """CREATE TABLE imu_calibration_jobs (
        id INTEGER PRIMARY KEY, robot_id TEXT NOT NULL, job_id TEXT NOT NULL,
        source_topic TEXT NOT NULL, state TEXT NOT NULL, reason TEXT,
        calibration_id INTEGER REFERENCES imu_calibrations(id),
        summary_sample_count INTEGER, summary_bias_z_rad_s REAL,
        is_latest INTEGER NOT NULL DEFAULT 0, UNIQUE(robot_id, job_id))""",
    """CREATE TABLE maps (
        id TEXT PRIMARY KEY NOT NULL, name TEXT NOT NULL, version INTEGER NOT NULL DEFAULT 0,
        generation INTEGER NOT NULL DEFAULT 0, deleted_at_us INTEGER,
        current_checkpoint_id INTEGER REFERENCES map_checkpoints(id))""",
    """CREATE TABLE map_selection (
        id INTEGER PRIMARY KEY CHECK(id = 1), robot_id TEXT, map_id TEXT REFERENCES maps(id),
        generation INTEGER NOT NULL)""",
    """CREATE TABLE map_checkpoints (
        id INTEGER PRIMARY KEY, map_id TEXT NOT NULL REFERENCES maps(id),
        map_generation INTEGER NOT NULL, checkpoint_key TEXT NOT NULL, saved_at_us INTEGER,
        width_cells INTEGER, height_cells INTEGER, resolution_m REAL,
        origin_x_m REAL, origin_y_m REAL, origin_yaw_rad REAL,
        raster BLOB, posegraph BLOB NOT NULL, scan_data BLOB NOT NULL,
        grid_id TEXT, fixed_payload BLOB, payload_sha256 BLOB,
        posegraph_sha256 BLOB, scan_data_sha256 BLOB)""",
    """CREATE TABLE map_operations (
        id INTEGER PRIMARY KEY, operation_id TEXT NOT NULL UNIQUE,
        map_id TEXT REFERENCES maps(id), command TEXT NOT NULL,
        selection_generation INTEGER NOT NULL, error_code TEXT)""",
)
