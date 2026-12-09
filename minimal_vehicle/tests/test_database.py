"""Real legacy artifacts cross the import boundary without changing their evidence."""

import json
import sqlite3
import tempfile
import unittest
from dataclasses import asdict
from pathlib import Path
from unittest.mock import patch

from minimal_vehicle.tests import test_mapping
from minimal_vehicle.tests.test_imu_runtime import profile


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

    def test_full_legacy_job_and_matching_profile_share_measurement(self):
        from minimal_vehicle.data_import import import_legacy
        from minimal_vehicle.database import Database

        with tempfile.TemporaryDirectory() as directory:
            config = profile(directory)
            source = Path(str(config) + ".imu-calibration.json")
            record = dict(json.loads(source.read_bytes()), sample_count=100)
            source.write_text(json.dumps(record))
            jobs = Path(str(source) + ".jobs.json")
            jobs.write_text(
                json.dumps(
                    {
                        "version": 1,
                        "robot_id": "robot",
                        "source_topic": "/imu/data_raw",
                        "latest": "same",
                        "jobs": {
                            "same": {
                                "pending_record": record,
                                "status": {
                                    "job_id": "same",
                                    "state": "saved",
                                    "summary": {
                                        "sample_count": 100,
                                        "bias_z_rad_s": record["bias_z_rad_s"],
                                    },
                                },
                            }
                        },
                    }
                )
            )
            database = Database(Path(directory) / "vehicle.sqlite3")
            import_legacy(
                database,
                robot_id="robot",
                source_topic="/imu/data_raw",
                calibration=source,
                jobs=jobs,
            )
            with database.connect() as db:
                self.assertEqual(
                    db.execute("SELECT count(*) FROM imu_calibrations").fetchone()[0], 1
                )
                self.assertEqual(
                    db.execute(
                        "SELECT duration_s,stamp_span_s,receipt_span_s,min_rad_s,max_rad_s "
                        "FROM imu_calibrations"
                    ).fetchone(),
                    tuple(
                        record[name]
                        for name in (
                            "duration_seconds",
                            "stamp_span_seconds",
                            "receipt_span_seconds",
                            "minimum_rad_s",
                            "maximum_rad_s",
                        )
                    ),
                )

    def test_legacy_job_full_record_does_not_displace_current_profile(self):
        from minimal_vehicle.data_import import import_legacy
        from minimal_vehicle.database import Database
        from minimal_vehicle.imu_calibration import latest_calibration

        with tempfile.TemporaryDirectory() as directory:
            config = profile(directory)
            source = Path(str(config) + ".imu-calibration.json")
            current = json.loads(source.read_bytes())
            older = dict(current, bias_z_rad_s=0.0012, sample_count=100)
            jobs = Path(str(source) + ".jobs.json")
            jobs.write_text(
                json.dumps(
                    {
                        "version": 1,
                        "robot_id": "robot",
                        "source_topic": "/imu/data_raw",
                        "latest": "old",
                        "jobs": {
                            "old": {
                                "pending_record": older,
                                "status": {
                                    "job_id": "old",
                                    "state": "saved",
                                    "summary": {
                                        "sample_count": 100,
                                        "bias_z_rad_s": 0.0012,
                                    },
                                },
                            }
                        },
                    }
                )
            )
            database = Database(Path(directory) / "vehicle.sqlite3")
            import_legacy(
                database,
                robot_id="robot",
                source_topic="/imu/data_raw",
                calibration=source,
                jobs=jobs,
            )
            self.assertEqual(asdict(latest_calibration(database.path, robot_id="robot")), current)
            with database.connect() as db:
                self.assertIsNotNone(
                    db.execute("SELECT calibration_id FROM imu_calibration_jobs").fetchone()[0]
                )

    def test_legacy_maps_keep_identity_selection_receipts_and_discard_payloads(self):
        from minimal_vehicle.data_import import import_legacy
        from minimal_vehicle.database import Database
        from minimal_vehicle.map_storage import MapStorage

        fixture = test_mapping.CheckpointStorageTests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        fixed = fixture.fixed(1)
        source = fixture.root / "legacy.sqlite3"
        with sqlite3.connect(source) as db:
            db.executescript("""
                CREATE TABLE maps (id TEXT PRIMARY KEY, name TEXT, version INTEGER,
                    checkpoint_id TEXT, saved_at REAL, geometry TEXT, raster BLOB,
                    posegraph BLOB, scan_data BLOB, grid_id TEXT);
                CREATE TABLE selection (singleton INTEGER PRIMARY KEY, map_id TEXT,
                    generation INTEGER);
                CREATE TABLE operations (id TEXT PRIMARY KEY, command TEXT,
                    generation INTEGER, error TEXT);
                CREATE TABLE fixed_checkpoint (map_id TEXT PRIMARY KEY, checkpoint_id TEXT,
                    payload BLOB, payload_sha256 BLOB, posegraph_sha256 BLOB,
                    scan_data_sha256 BLOB);
                INSERT INTO selection VALUES (1, 'saved', 9);
                INSERT INTO operations VALUES ('receipt', 'fingerprint', 9, NULL);
                INSERT INTO maps VALUES ('empty','Empty',0,NULL,NULL,NULL,NULL,NULL,NULL,NULL);
                INSERT INTO maps VALUES ('graph-only','Graph only',1,'graph-cut',NULL,NULL,NULL,
                    X'6772617068',X'7363616e73',NULL);
            """)
            db.execute(
                "INSERT INTO maps VALUES (?,?,?,?,?,?,?,?,?,?)",
                (
                    "saved",
                    "Saved",
                    7,
                    "cut",
                    123.25,
                    json.dumps(asdict(fixture.raster.geometry)),
                    b"raster",
                    b"old graph",
                    b"old scan data",
                    fixture.raster.grid_id,
                ),
            )
            db.execute(
                "INSERT INTO fixed_checkpoint VALUES (?,?,?,?,?,?)",
                (
                    "saved",
                    "cut",
                    fixed.payload,
                    fixed.proof.payload_sha256,
                    fixed.proof.posegraph_sha256,
                    fixed.proof.scan_data_sha256,
                ),
            )
        before = source.read_bytes()
        destination = Database(fixture.root / "imported.sqlite3")
        import_legacy(destination, robot_id="robot", maps=source)
        storage = MapStorage(fixture.root, database=destination, robot_id="robot")
        catalog = storage.open()
        self.assertEqual((catalog.active_id, catalog.generation), ("saved", 10))
        self.assertEqual(set(catalog.entries), {"saved", "empty", "graph-only"})
        self.assertEqual(catalog.entries["saved"].version, 7)
        self.assertIsNone(catalog.entries["saved"].checkpoint_id)
        self.assertIsNone(catalog.entries["saved"].saved_at)
        with self.assertRaises(OSError):
            storage.read_checkpoint("saved")
        self.assertEqual(storage.receipt("receipt").command, "fingerprint")
        import_legacy(destination, robot_id="robot", maps=source)
        self.assertEqual(storage.open(), catalog)
        with destination.connect() as db:
            self.assertEqual(db.execute("SELECT generation FROM maps").fetchall(), [(1,)] * 3)
            self.assertEqual(
                db.execute(
                    "SELECT map_id,selection_generation,error_code FROM map_operations"
                ).fetchone(),
                (None, 9, None),
            )
        self.assertEqual(source.read_bytes(), before)

    def test_bad_dataset_rolls_back_data_and_markers_and_absent_source_is_retryable(self):
        from minimal_vehicle.data_import import import_legacy
        from minimal_vehicle.database import Database

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = profile(directory)
            source = Path(str(config) + ".imu-calibration.json")
            source.write_text('{"broken": true}')
            before = source.read_bytes()
            driving = root / "driving.json"
            from senior_contracts.settings import DrivingValues

            driving.write_text(
                json.dumps(
                    {
                        "version": 4,
                        "driving": DrivingValues(
                            low_linear_mps=0.1,
                            high_linear_mps=0.2,
                            low_angular_rps=0.1,
                            high_angular_rps=0.2,
                            reverse_linear_mps=0.1,
                        ).model_dump(),
                    }
                )
            )
            destination = Database(root / "new.sqlite3")
            with self.assertRaises((TypeError, ValueError)):
                import_legacy(destination, robot_id="robot", driving=driving, calibration=source)
            with destination.connect() as db:
                self.assertEqual(
                    db.execute("SELECT count(*) FROM driving_settings").fetchone()[0], 0
                )
                self.assertEqual(
                    db.execute(
                        "SELECT count(*) FROM schema_migrations WHERE migration_key LIKE 'import:%'"
                    ).fetchone()[0],
                    0,
                )
            self.assertEqual(source.read_bytes(), before)
            missing = root / "later.json"
            import_legacy(destination, robot_id="robot", driving=missing)
            missing.write_bytes(driving.read_bytes())
            import_legacy(destination, robot_id="robot", driving=missing)
            with destination.connect() as db:
                self.assertEqual(
                    db.execute("SELECT version FROM driving_settings").fetchone()[0], 4
                )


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
