"""Offline schema:1 reset: copy lightweight columns into an independent schema:2 DB.

The operator must stop all owners and let SQLite recover the source normally first.
This tool neither recovers a journal nor reads or exports checkpoint payloads.
"""

import argparse
import os
import sqlite3
from contextlib import closing
from pathlib import Path
from uuid import uuid4

from minimal_vehicle.checkpoint_files import sync_directory
from minimal_vehicle.database import SCHEMA, Database

# //Compatible: exact retired schema, for validation only, never payload selection.
_LEGACY_MAPS = """CREATE TABLE maps (
    id TEXT PRIMARY KEY NOT NULL, name TEXT NOT NULL, version INTEGER NOT NULL DEFAULT 0,
    generation INTEGER NOT NULL DEFAULT 0, deleted_at_us INTEGER,
    current_checkpoint_id INTEGER REFERENCES map_checkpoints(id))"""
_LEGACY_CHECKPOINTS = """CREATE TABLE map_checkpoints (
    id INTEGER PRIMARY KEY, map_id TEXT NOT NULL REFERENCES maps(id),
    map_generation INTEGER NOT NULL, checkpoint_key TEXT NOT NULL, saved_at_us INTEGER,
    width_cells INTEGER, height_cells INTEGER, resolution_m REAL,
    origin_x_m REAL, origin_y_m REAL, origin_yaw_rad REAL,
    raster BLOB, posegraph BLOB NOT NULL, scan_data BLOB NOT NULL,
    grid_id TEXT, fixed_payload BLOB, payload_sha256 BLOB,
    posegraph_sha256 BLOB, scan_data_sha256 BLOB)"""

# Deliberately explicit. No SELECT *, no checkpoint-table queries, no generic copying.
_COLUMNS = {
    "schema_migrations": "id,migration_key,applied_at_us",
    "driving_settings": (
        "id,robot_id,version,low_linear_mps,high_linear_mps,low_angular_rps,high_angular_rps,"
        "reverse_linear_mps,degraded_linear_mps,saved_at_us"
    ),
    "imu_calibrations": (
        "id,robot_id,source_topic,frame_id,bias_z_rad_s,sample_count,duration_s,stamp_span_s,"
        "receipt_span_s,min_rad_s,max_rad_s,stddev_rad_s,version,saved_at_us"
    ),
    "imu_calibration_jobs": (
        "id,robot_id,job_id,source_topic,state,reason,calibration_id,summary_sample_count,"
        "summary_bias_z_rad_s,is_latest"
    ),
    "maps": "id,name,version,generation,deleted_at_us",
    "map_selection": "id,robot_id,map_id,generation",
    "map_operations": "id,operation_id,map_id,command,selection_generation,error_code",
}


# 用内存参考库比对旧库结构和迁移版本。
def _validate_schema(source: sqlite3.Connection) -> None:
    with closing(sqlite3.connect(":memory:")) as expected:
        for statement in SCHEMA:
            expected.execute(
                _LEGACY_MAPS if statement.startswith("CREATE TABLE maps (") else statement
            )
        expected.execute(_LEGACY_CHECKPOINTS)
        objects = source.execute(
            "SELECT type,name FROM sqlite_master WHERE name NOT LIKE 'sqlite_%'"
        ).fetchall()
        if set(objects) != {("table", name) for name in (*_COLUMNS, "map_checkpoints")}:
            raise ValueError("unsupported legacy database schema objects")
        for table in (*_COLUMNS, "map_checkpoints"):
            for pragma in ("table_info", "foreign_key_list"):
                if (
                    source.execute(f"PRAGMA {pragma}({table})").fetchall()
                    != expected.execute(f"PRAGMA {pragma}({table})").fetchall()
                ):
                    raise ValueError(f"unsupported legacy database schema: {table}")
    markers = source.execute("SELECT migration_key FROM schema_migrations").fetchall()
    if ("schema:1",) not in markers or any(
        key
        not in {
            "schema:1",
            "import:maps:v1",
            "import:driving:v1",
            "import:jobs:v1",
            "import:calibration:v1",
        }
        for (key,) in markers
    ):
        raise ValueError("unsupported legacy database schema version")


# 记录设备、文件编号、大小和时间戳以检测复制期间的变化。
def _source_stamp(path: Path) -> tuple[int, int, int, int, int]:
    stat = path.stat()
    return stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns


# 发现回滚日志、预写日志或共享内存文件时要求先恢复源库。
def _require_recovered(path: Path) -> None:
    if any(Path(str(path) + suffix).exists() for suffix in ("-journal", "-wal", "-shm")):
        raise ValueError("source has SQLite sidecars; stop owners and recover normally first")


# 只读检查旧库完整性，复制轻量数据并递增地图代次，复核源文件后独占发布新库。
def rebuild(source: Path, destination: Path) -> None:
    """Publish a new file exclusively; never replace, delete or write the source."""
    source = source.resolve(strict=True)
    destination = destination.absolute()
    if destination.exists() or destination.is_symlink() or destination.resolve() == source:
        raise FileExistsError("destination must be a new independent file")
    _require_recovered(source)
    stamp = _source_stamp(source)
    temporary = destination.parent / (".map-reset-" + uuid4().hex + ".db")
    descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    os.close(descriptor)
    try:
        with closing(sqlite3.connect(source.as_uri() + "?mode=ro", uri=True)) as old:
            old.execute("PRAGMA query_only=ON")
            old.execute("BEGIN")
            _validate_schema(old)
            if old.execute("PRAGMA quick_check").fetchall() != [("ok",)]:
                raise ValueError("legacy database integrity check failed")
            if old.execute("PRAGMA foreign_key_check").fetchall():
                raise ValueError("legacy database foreign keys are invalid")
            selection = old.execute("SELECT id,map_id,generation FROM map_selection").fetchall()
            if len(selection) != 1 or selection[0][0] != 1:
                raise ValueError("invalid legacy selection")
            database = Database(temporary)
            with database.connect(write=True) as new:
                new.execute("DELETE FROM map_selection")
                new.execute("DELETE FROM schema_migrations")
                for table, columns in _COLUMNS.items():
                    rows = old.execute(f"SELECT {columns} FROM {table} ORDER BY rowid").fetchall()
                    converted = []
                    for row in rows:
                        values = list(row)
                        if table == "schema_migrations" and values[1] == "schema:1":
                            values[1] = "schema:2"
                        if table in {"maps", "map_selection"}:
                            if type(values[3]) is not int or not 0 <= values[3] < 2**63 - 1:
                                raise ValueError("invalid or exhausted generation")
                            values[3] += 1
                        converted.append(tuple(values))
                    placeholders = ",".join("?" for _ in columns.split(","))
                    new.executemany(
                        f"INSERT INTO {table}({columns}) VALUES ({placeholders})", converted
                    )
                    # Compare every preserved lightweight value before publication.
                    if (
                        new.execute(f"SELECT {columns} FROM {table} ORDER BY rowid").fetchall()
                        != converted
                    ):
                        raise ValueError(f"lightweight copy differs: {table}")
                if new.execute("PRAGMA foreign_key_check").fetchall():
                    raise ValueError("rebuilt database foreign keys are invalid")
            with database.connect() as new:
                if new.execute("PRAGMA integrity_check").fetchall() != [("ok",)]:
                    raise ValueError("rebuilt database integrity check failed")
            _require_recovered(source)
            if _source_stamp(source) != stamp:
                raise ValueError("source changed during offline rebuild")
            with temporary.open("rb") as handle:
                os.fsync(handle.fileno())
            # Hard-link publication is same-volume and fails if output appeared meanwhile.
            os.link(temporary, destination)
            sync_directory(destination.parent)
    finally:
        temporary.unlink(missing_ok=True)


# 解析源库和目标路径并执行离线重建。
def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    rebuild(args.source, args.destination)


if __name__ == "__main__":
    main()
