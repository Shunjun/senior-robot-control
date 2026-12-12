"""Explicit, read-only legacy imports, with data and receipts committed together."""

import json
import sqlite3
from contextlib import closing
from pathlib import Path

from minimal_vehicle.database import Database, now_us
from minimal_vehicle.imu_calibration import Calibration, calibration_from_row, insert_calibration


# 只读导入地图标识、名称、版本和操作回执，核对唯一选择记录并递增选择代次，丢弃旧地图载荷。
def _maps(db: sqlite3.Connection, path: Path, robot_id: str) -> None:
    # //Compatible: read only legacy identity and receipts; intentionally discard all map payloads.
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as source:
        source.row_factory = sqlite3.Row
        source.execute("BEGIN")
        for row in source.execute("SELECT id,name,version FROM maps ORDER BY rowid"):
            db.execute(
                "INSERT INTO maps(id,name,version,generation) VALUES (?,?,?,1)",
                tuple(row),
            )
        selection = source.execute("SELECT map_id,generation FROM selection").fetchall()
        if len(selection) != 1:
            raise ValueError("invalid legacy selection")
        db.execute(
            "UPDATE map_selection SET robot_id=?,map_id=?,generation=?",
            (robot_id, selection[0][0], selection[0][1] + 1),
        )
        for row in source.execute("SELECT id,command,generation,error FROM operations"):
            db.execute(
                "INSERT INTO map_operations(operation_id,command,selection_generation,error_code) "
                "VALUES (?,?,?,?)",
                tuple(row),
            )


# 在事务内按来源导入已有数据并登记迁移记录，缺失文件留待后续导入。
def import_legacy(
    database: Database,
    *,
    robot_id: str | None = None,
    source_topic: str | None = None,
    maps: Path | None = None,
    driving: Path | None = None,
    calibration: Path | None = None,
    jobs: Path | None = None,
) -> None:
    """Import provided existing datasets atomically; never claim an absent source."""
    from minimal_vehicle.driving_settings import SavedDriving, insert_driving
    from minimal_vehicle.imu_job_storage import write_jobs

    with database.connect(write=True) as db:
        for kind, path in (
            ("maps", maps),
            ("driving", driving),
            ("jobs", jobs),
            ("calibration", calibration),
        ):
            if path is None or not path.is_file():
                continue
            # One legacy dataset of each kind belongs to this vehicle database.
            # Keep its identity stable when Stage 2 translates host/container paths.
            key = f"import:{kind}:v1"
            if db.execute(
                "SELECT 1 FROM schema_migrations WHERE migration_key=?", (key,)
            ).fetchone():
                continue
            # //Compatible: legacy files are validation inputs only, never write destinations.
            if kind == "maps":
                if not robot_id:
                    raise ValueError("map import requires robot_id")
                _maps(db, path, robot_id)
            elif kind == "driving":
                if not robot_id:
                    raise ValueError("driving import requires robot_id")
                insert_driving(db, robot_id, SavedDriving.model_validate_json(path.read_bytes()))
            elif kind == "calibration":
                record = Calibration(**json.loads(path.read_text(encoding="utf-8")))
                if robot_id is not None and record.robot_id != robot_id:
                    raise ValueError("calibration vehicle mismatch")
                if source_topic is not None and record.source_topic != source_topic:
                    raise ValueError("calibration topic mismatch")
                # //Compatible: the profile is the known current successful measurement.
                # A full latest job may already own exactly this record; summary alone
                # never establishes that association.
                db.row_factory = sqlite3.Row
                latest = db.execute(
                    "SELECT * FROM imu_calibrations WHERE robot_id=? ORDER BY id DESC LIMIT 1",
                    (record.robot_id,),
                ).fetchone()
                same = latest is not None and calibration_from_row(latest) == record
                if not same:
                    insert_calibration(db, record)
            else:
                if not robot_id or not source_topic:
                    raise ValueError("job import requires vehicle and source topic")
                write_jobs(
                    db,
                    json.loads(path.read_text(encoding="utf-8")),
                    robot_id,
                    source_topic,
                    importing=True,
                )
            db.execute(
                "INSERT INTO schema_migrations(migration_key,applied_at_us) VALUES (?,?)",
                (key, now_us()),
            )
