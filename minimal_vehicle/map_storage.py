"""Durable catalog, operation receipts and paired raster/pose-graph checkpoints."""

import sqlite3
from dataclasses import asdict, dataclass
from pathlib import Path
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapCatalogEntryPayload, MapRefPayload

from minimal_vehicle.database import Database, now_us
from minimal_vehicle.raster import Raster
from minimal_vehicle.stable_checkpoint import FixedCheckpoint


@dataclass(frozen=True)
class Catalog:
    entries: dict[str, MapCatalogEntryPayload]
    active_id: str | None
    generation: int


@dataclass(frozen=True)
class Receipt:
    operation_id: str
    command: str
    generation: int
    error: ErrorCode | None = None
    map_id: str | None = None


@dataclass(frozen=True)
class StoredCheckpoint:
    checkpoint_id: str
    posegraph: bytes
    scan_data: bytes
    grid_id: str | None
    fixed: FixedCheckpoint | None


def graph_files(prefix: Path) -> tuple[Path, Path]:
    """The files written and consumed by slam_toolbox Serialize/DeserializePoseGraph."""
    return prefix.with_suffix(".posegraph"), prefix.with_suffix(".data")


class MapStorage:
    """Catalog and immutable checkpoints in the shared vehicle database."""

    def __init__(
        self, root: Path, *, database: Database | None = None, robot_id: str | None = None
    ) -> None:
        self._root = root
        self._robot_id = robot_id
        self.database = database or Database(root / "vehicle.db")
        self._path = self.database.path

    def _connect(self, *, write: bool = False):
        return self.database.connect(write=write)

    def open(self) -> Catalog:
        from minimal_vehicle.data_import import import_legacy

        # //Compatible: import the previous catalog once, preserving its original file.
        import_legacy(self.database, robot_id=self._robot_id, maps=self._root / "maps.sqlite3")
        if self._robot_id is not None:
            with self._connect(write=True) as db:
                db.execute("UPDATE map_selection SET robot_id=? WHERE id=1", (self._robot_id,))
        with self._connect() as db:
            return self._catalog(db)

    @staticmethod
    def _catalog(db: sqlite3.Connection) -> Catalog:
        active, generation = db.execute("SELECT map_id,generation FROM map_selection").fetchone()
        entries = {
            map_id: MapCatalogEntryPayload(
                map_ref=MapRefPayload(map_id=map_id, reference_revision=0),
                name=name,
                version=version,
                checkpoint_id=key,
                saved_at=saved_at / 1_000_000 if saved_at is not None else None,
                home_id=None,
            )
            for map_id, name, version, key, saved_at in db.execute(
                """SELECT m.id,m.name,m.version,c.checkpoint_key,c.saved_at_us FROM maps m
                   LEFT JOIN map_checkpoints c ON c.id=m.current_checkpoint_id
                   WHERE m.deleted_at_us IS NULL ORDER BY m.rowid"""
            )
        }
        return Catalog(entries, active, generation)

    def change(
        self,
        active_id: str | None,
        receipt: Receipt,
        *,
        create: tuple[str, str] | None = None,
        delete: str | None = None,
    ) -> Catalog:
        with self._connect(write=True) as db:
            if create is not None:
                db.execute("INSERT INTO maps(id,name) VALUES (?,?)", create)
            if (
                active_id is not None
                and db.execute(
                    "SELECT 1 FROM maps WHERE id=? AND deleted_at_us IS NULL", (active_id,)
                ).fetchone()
                is None
            ):
                raise ValueError("map unavailable")
            if delete is not None:
                db.execute("UPDATE maps SET deleted_at_us=? WHERE id=?", (now_us(), delete))
                if active_id == delete:
                    active_id = None
            db.execute(
                "UPDATE map_selection SET map_id=?,generation=?", (active_id, receipt.generation)
            )
            self._record(db, receipt, map_id=delete or (create[0] if create else active_id))
            return self._catalog(db)

    @staticmethod
    def _record(db: sqlite3.Connection, receipt: Receipt, *, map_id: str | None = None) -> None:
        db.execute(
            "INSERT INTO map_operations"
            "(operation_id,map_id,command,selection_generation,error_code) VALUES (?,?,?,?,?)",
            (
                receipt.operation_id,
                map_id or receipt.map_id,
                receipt.command,
                receipt.generation,
                receipt.error,
            ),
        )

    def record_failure(self, receipt: Receipt) -> None:
        with self._connect(write=True) as db:
            self._record(db, receipt)

    def receipt(self, operation_id: str) -> Receipt | None:
        with self._connect() as db:
            row = db.execute(
                "SELECT command,selection_generation,error_code,map_id "
                "FROM map_operations WHERE operation_id=?",
                (operation_id,),
            ).fetchone()
        if row is None:
            return None
        command, generation, error, map_id = row
        return Receipt(
            operation_id, command, generation, ErrorCode(error) if error else None, map_id
        )

    def read_checkpoint(self, map_id: str) -> StoredCheckpoint:
        with self._connect() as db:
            row = db.execute(
                """SELECT c.checkpoint_key,c.posegraph,c.scan_data,c.grid_id,c.fixed_payload,
                          c.payload_sha256,c.posegraph_sha256,c.scan_data_sha256
                   FROM maps m JOIN map_checkpoints c ON c.id=m.current_checkpoint_id
                   WHERE m.id=? AND m.deleted_at_us IS NULL AND c.map_generation=m.generation""",
                (map_id,),
            ).fetchone()
        if row is None or not all(row[1:3]):
            raise OSError("missing SLAM checkpoint")
        key, graph, scans, grid, *extension = row
        fixed = (
            None if extension[0] is None else FixedCheckpoint.from_storage(*extension, graph, scans)
        )
        return StoredCheckpoint(key, graph, scans, grid, fixed)

    def extract_graph(self, map_id: str, prefix: Path) -> None:
        saved = self.read_checkpoint(map_id)
        for path, content in zip(
            graph_files(prefix), (saved.posegraph, saved.scan_data), strict=True
        ):
            path.write_bytes(content)

    def save(
        self, map_id: str, raster: Raster, prefix: Path, *, expected_generation: int
    ) -> Catalog:
        return self._save(map_id, raster, prefix, expected_generation=expected_generation)

    def save_fixed(
        self,
        map_id: str,
        raster: Raster,
        prefix: Path,
        fixed: FixedCheckpoint,
        *,
        expected_checkpoint_id: str | None,
        expected_generation: int,
    ) -> Catalog:
        return self._save(
            map_id,
            raster,
            prefix,
            fixed=fixed,
            expected_checkpoint_id=expected_checkpoint_id,
            expected_generation=expected_generation,
        )

    def _save(
        self,
        map_id: str,
        raster: Raster,
        prefix: Path,
        *,
        expected_generation: int,
        fixed: FixedCheckpoint | None = None,
        expected_checkpoint_id: str | None = None,
    ) -> Catalog:
        graph, scans = (path.read_bytes() for path in graph_files(prefix))
        if not graph or not scans:
            raise OSError("slam_toolbox produced an empty checkpoint")
        if fixed is not None:
            fixed.validate(graph, scans)
        with self._connect(write=True) as db:
            current = db.execute(
                """SELECT m.generation,c.checkpoint_key,c.fixed_payload FROM maps m
                   JOIN map_selection s ON s.map_id=m.id
                   LEFT JOIN map_checkpoints c ON c.id=m.current_checkpoint_id
                   WHERE m.id=? AND m.deleted_at_us IS NULL AND s.generation=?""",
                (map_id, expected_generation),
            ).fetchone()
            if (
                current is None
                or (fixed is None and current[2] is not None)
                or (fixed is not None and current[1] != expected_checkpoint_id)
            ):
                raise ValueError("checkpoint changed or requires a fixed cut")
            checkpoint_id = db.execute(
                """INSERT INTO map_checkpoints
                   (map_id,map_generation,checkpoint_key,saved_at_us,
                    width_cells,height_cells,resolution_m,origin_x_m,origin_y_m,origin_yaw_rad,
                    raster,posegraph,
                    scan_data,grid_id,fixed_payload,payload_sha256,posegraph_sha256,scan_data_sha256)
                   VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)""",
                (
                    map_id,
                    current[0],
                    uuid4().hex,
                    now_us(),
                    *asdict(raster.geometry).values(),
                    b"".join(raster.tiles),
                    graph,
                    scans,
                    raster.grid_id,
                    fixed.payload if fixed else None,
                    fixed.proof.payload_sha256 if fixed else None,
                    fixed.proof.posegraph_sha256 if fixed else None,
                    fixed.proof.scan_data_sha256 if fixed else None,
                ),
            ).lastrowid
            db.execute(
                "UPDATE maps SET version=version+1,current_checkpoint_id=? WHERE id=?",
                (checkpoint_id, map_id),
            )
            return self._catalog(db)

    def clear(self, map_id: str, receipt: Receipt, *, expected_generation: int) -> Catalog:
        """Stage 3 seam: advance generation and receipt, retaining all historical bytes."""
        with self._connect(write=True) as db:
            selected = db.execute("SELECT map_id,generation FROM map_selection").fetchone()
            if (
                selected != (map_id, expected_generation)
                or receipt.generation != expected_generation + 1
            ):
                raise ValueError("map generation changed")
            changed = db.execute(
                """UPDATE maps SET generation=generation+1,version=version+1,
                   current_checkpoint_id=NULL WHERE id=? AND deleted_at_us IS NULL""",
                (map_id,),
            )
            if changed.rowcount != 1:
                raise ValueError("map unavailable")
            db.execute("UPDATE map_selection SET generation=?", (receipt.generation,))
            self._record(db, receipt, map_id=map_id)
            return self._catalog(db)

    def complete_clear(self, receipt: Receipt) -> None:
        """Complete only this committed clear after its clean runtime starts."""
        with self._connect(write=True) as db:
            changed = db.execute(
                "UPDATE map_operations SET error_code=NULL WHERE operation_id=? "
                "AND command=? AND selection_generation=? AND error_code=?",
                (receipt.operation_id, receipt.command, receipt.generation, ErrorCode.UNAVAILABLE),
            )
            if changed.rowcount != 1:
                raise ValueError("clear receipt changed")
