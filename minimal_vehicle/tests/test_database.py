"""Real legacy artifacts cross the import boundary without changing their evidence."""

import json
import sqlite3
import tempfile
import unittest
from dataclasses import asdict
from pathlib import Path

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

    def test_legacy_maps_keep_selection_fixed_cut_receipts_and_import_once(self):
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
        self.assertEqual((catalog.active_id, catalog.generation), ("saved", 9))
        self.assertEqual(set(catalog.entries), {"saved", "empty", "graph-only"})
        self.assertEqual(catalog.entries["saved"].version, 7)
        self.assertEqual(catalog.entries["saved"].saved_at, 123.25)
        self.assertEqual(storage.read_checkpoint("saved").fixed, fixed)
        self.assertEqual(storage.receipt("receipt").command, "fingerprint")
        import_legacy(destination, robot_id="robot", maps=source)
        self.assertEqual(storage.open(), catalog)
        translated = fixture.root / "translated-source.sqlite3"
        translated.write_bytes(source.read_bytes())
        import_legacy(destination, robot_id="robot", maps=translated)
        self.assertEqual(storage.open(), catalog)
        with destination.connect() as db:
            self.assertEqual(db.execute("SELECT count(*) FROM map_checkpoints").fetchone()[0], 2)
            self.assertEqual(
                db.execute("SELECT robot_id,map_id,generation FROM map_selection").fetchone(),
                ("robot", "saved", 9),
            )
            self.assertEqual(
                db.execute(
                    "SELECT map_generation,width_cells,height_cells,resolution_m,origin_x_m,"
                    "origin_y_m,origin_yaw_rad,raster,posegraph,scan_data,fixed_payload "
                    "FROM map_checkpoints WHERE map_id='saved'"
                ).fetchone(),
                (
                    0,
                    *asdict(fixture.raster.geometry).values(),
                    b"raster",
                    b"old graph",
                    b"old scan data",
                    fixed.payload,
                ),
            )
            self.assertEqual(
                db.execute(
                    "SELECT width_cells,height_cells,resolution_m,origin_x_m,origin_y_m,"
                    "origin_yaw_rad,raster,fixed_payload,posegraph,scan_data "
                    "FROM map_checkpoints WHERE map_id='graph-only'"
                ).fetchone(),
                (None,) * 8 + (b"graph", b"scans"),
            )
            self.assertEqual(
                db.execute(
                    "SELECT map_id,selection_generation,error_code FROM map_operations"
                ).fetchone(),
                (None, 9, None),
            )
        self.assertEqual(source.read_bytes(), before)

        stock = fixture.root / "stock.sqlite3"
        with sqlite3.connect(source) as original, sqlite3.connect(stock) as copy:
            original.backup(copy)
            copy.execute("DROP TABLE fixed_checkpoint")
        stock_database = Database(fixture.root / "stock-import.sqlite3")
        import_legacy(stock_database, robot_id="robot", maps=stock)
        stock_storage = MapStorage(fixture.root, database=stock_database)
        self.assertIsNone(stock_storage.read_checkpoint("saved").fixed)
        self.assertEqual(stock_storage.read_checkpoint("saved").checkpoint_id, "cut")

        with sqlite3.connect(source) as db:
            db.execute("UPDATE fixed_checkpoint SET payload_sha256=zeroblob(32)")
        broken_bytes = source.read_bytes()
        rejected = Database(fixture.root / "rejected.sqlite3")
        with self.assertRaises(ValueError):
            import_legacy(rejected, robot_id="robot", maps=source)
        with rejected.connect() as db:
            self.assertEqual(db.execute("SELECT count(*) FROM maps").fetchone()[0], 0)
            self.assertEqual(db.execute("SELECT count(*) FROM map_checkpoints").fetchone()[0], 0)
            self.assertEqual(db.execute("SELECT count(*) FROM schema_migrations").fetchone()[0], 1)
        self.assertEqual(source.read_bytes(), broken_bytes)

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
