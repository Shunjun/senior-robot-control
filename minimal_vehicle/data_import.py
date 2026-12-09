"""Explicit, read-only legacy imports, with data and receipts committed together."""

import json
import sqlite3
from contextlib import closing
from pathlib import Path

from senior_contracts.mapping import MapCatalogEntryPayload, MapRefPayload

from minimal_vehicle.database import Database, now_us
from minimal_vehicle.imu_calibration import Calibration, calibration_from_row, insert_calibration
from minimal_vehicle.stable_checkpoint import FixedCheckpoint


def _maps(db: sqlite3.Connection, path: Path, robot_id: str) -> None:
    # //Compatible: keep the legacy SQLite snapshot and all checkpoint evidence unchanged.
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as source:
        source.row_factory = sqlite3.Row
        source.execute("BEGIN")
        has_fixed = source.execute(
            "SELECT 1 FROM sqlite_master WHERE name='fixed_checkpoint'"
        ).fetchone()
        for row in source.execute("SELECT * FROM maps ORDER BY rowid"):
            MapCatalogEntryPayload(
                map_ref=MapRefPayload(map_id=row["id"], reference_revision=0),
                name=row["name"],
                version=row["version"],
                checkpoint_id=row["checkpoint_id"],
                saved_at=row["saved_at"],
                home_id=None,
            )
            db.execute(
                "INSERT INTO maps(id,name,version) VALUES (?,?,?)",
                (row["id"], row["name"], row["version"]),
            )
            if row["checkpoint_id"] is None:
                continue
            if not row["posegraph"] or not row["scan_data"]:
                raise ValueError("missing legacy SLAM checkpoint")
            extension = (
                source.execute(
                    "SELECT payload,payload_sha256,posegraph_sha256,scan_data_sha256 "
                    "FROM fixed_checkpoint WHERE map_id=? AND checkpoint_id=?",
                    (row["id"], row["checkpoint_id"]),
                ).fetchone()
                if has_fixed
                else None
            )
            if extension is not None:
                FixedCheckpoint.from_storage(*extension, row["posegraph"], row["scan_data"])
            saved_at = row["saved_at"]
            geometry = json.loads(row["geometry"]) if row["geometry"] is not None else None
            dimensions = (
                tuple(geometry[name] for name in ("width", "height", "resolution", "x", "y", "yaw"))
                if geometry is not None
                else (None,) * 6
            )
            checkpoint = db.execute(
                """INSERT INTO map_checkpoints
                   (map_id,map_generation,checkpoint_key,saved_at_us,
                    width_cells,height_cells,resolution_m,origin_x_m,origin_y_m,origin_yaw_rad,
                    raster,posegraph,
                    scan_data,grid_id,fixed_payload,payload_sha256,posegraph_sha256,scan_data_sha256)
                   VALUES (?,0,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)""",
                (
                    row["id"],
                    row["checkpoint_id"],
                    round(saved_at * 1_000_000) if saved_at is not None else None,
                    *dimensions,
                    row["raster"],
                    row["posegraph"],
                    row["scan_data"],
                    row["grid_id"],
                    *(extension if extension else (None,) * 4),
                ),
            ).lastrowid
            db.execute(
                "UPDATE maps SET current_checkpoint_id=? WHERE id=?", (checkpoint, row["id"])
            )
        selection = source.execute("SELECT map_id,generation FROM selection").fetchall()
        if len(selection) != 1:
            raise ValueError("invalid legacy selection")
        db.execute(
            "UPDATE map_selection SET robot_id=?,map_id=?,generation=?",
            (robot_id, *selection[0]),
        )
        for row in source.execute("SELECT id,command,generation,error FROM operations"):
            db.execute(
                "INSERT INTO map_operations(operation_id,command,selection_generation,error_code) "
                "VALUES (?,?,?,?)",
                tuple(row),
            )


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
