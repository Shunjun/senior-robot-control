"""One vehicle database; connections own short, explicit transactions."""

import sqlite3
import time
from collections.abc import Iterator
from contextlib import closing, contextmanager
from pathlib import Path

SCHEMA = (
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


def now_us() -> int:
    return time.time_ns() // 1000


def database_path(config: dict, config_dir: Path) -> Path:
    return (config_dir / config.get("database", "vehicle.db")).resolve()


class Database:
    """Initialize the schema atomically and open isolated transactions on demand."""

    def __init__(self, path: Path) -> None:
        self.path = path.resolve()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.connect(write=True) as db:
            exists = db.execute(
                "SELECT 1 FROM sqlite_master WHERE name='schema_migrations'"
            ).fetchone()
            if exists is None:
                for statement in SCHEMA:
                    db.execute(statement)
                db.execute("INSERT INTO map_selection VALUES (1, NULL, NULL, 0)")
                db.execute(
                    "INSERT INTO schema_migrations(migration_key, applied_at_us) VALUES (?, ?)",
                    ("schema:1", now_us()),
                )
            elif (
                db.execute(
                    "SELECT 1 FROM schema_migrations WHERE migration_key='schema:1'"
                ).fetchone()
                is None
            ):
                raise ValueError("unsupported vehicle database schema")

    @contextmanager
    def connect(self, *, write: bool = False) -> Iterator[sqlite3.Connection]:
        with closing(sqlite3.connect(self.path)) as db:
            db.execute("PRAGMA foreign_keys = ON")
            db.execute("BEGIN IMMEDIATE" if write else "BEGIN")
            with db:
                yield db
