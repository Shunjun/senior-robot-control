"""Durable catalog, operation receipts and paired raster/pose-graph checkpoints."""

import logging
import sqlite3
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from struct import Struct
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapCatalogEntryPayload, MapRefPayload

from minimal_vehicle.checkpoint_files import CheckpointFiles
from minimal_vehicle.database import Database, now_us
from minimal_vehicle.observation_journal import ObservationCut
from minimal_vehicle.raster import Raster
from minimal_vehicle.stable_checkpoint import FixedCheckpoint

_CUT_HEADER = Struct("<8sIQQ32s32s32s32s")
_CUT_MAGIC = b"MVOCUT\0\0"
_CUT_SIZE = _CUT_HEADER.size + 32


def _observation_cut_bytes(cut: ObservationCut, graph: bytes, scans: bytes, fixed: bytes) -> bytes:
    header = _CUT_HEADER.pack(
        _CUT_MAGIC,
        1,
        cut.generation,
        cut.watermark,
        sha256(cut.map_id.encode()).digest(),
        sha256(graph).digest(),
        sha256(scans).digest(),
        sha256(fixed).digest(),
    )
    return header + sha256(header).digest()


def _read_observation_cut(
    payload: bytes,
    map_id: str,
    generation: int,
    graph_hash: bytes,
    scan_hash: bytes,
    fixed_hash: bytes,
) -> ObservationCut:
    if len(payload) != _CUT_SIZE or sha256(payload[:-32]).digest() != payload[-32:]:
        raise ValueError("invalid observation cut length or checksum")
    magic, version, content_generation, watermark, *proof = _CUT_HEADER.unpack(payload[:-32])
    if (
        magic != _CUT_MAGIC
        or version != 1
        or content_generation != generation
        or proof != [sha256(map_id.encode()).digest(), graph_hash, scan_hash, fixed_hash]
    ):
        raise ValueError("observation cut identity or file proof differs")
    return ObservationCut(map_id, generation, watermark)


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
    observation_cut: ObservationCut | None = None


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
        self._files = CheckpointFiles(root)

    def _connect(self, *, write: bool = False):
        return self.database.connect(write=write)

    def open(self) -> Catalog:
        from minimal_vehicle.data_import import import_legacy

        # //Compatible: import the previous catalog once, preserving its original file.
        import_legacy(self.database, robot_id=self._robot_id, maps=self._root / "maps.sqlite3")
        if self._robot_id is not None:
            with self._connect(write=True) as db:
                db.execute("UPDATE map_selection SET robot_id=? WHERE id=1", (self._robot_id,))
        with self._connect(write=True) as db:
            self._recover(db)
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
                """SELECT m.id,m.name,m.version,m.checkpoint_key,m.saved_at_us FROM maps m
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
                """SELECT checkpoint_key,posegraph_path,scan_data_path,grid_id,
                          payload_sha256,posegraph_sha256,scan_data_sha256,generation
                   FROM maps WHERE id=? AND deleted_at_us IS NULL""",
                (map_id,),
            ).fetchone()
            if row is None or row[0] is None:
                raise OSError("missing SLAM checkpoint")
            key, graph_path, scan_path, grid, payload_hash, graph_hash, scan_hash, generation = row
            graph_file = self._files.member(graph_path, ".posegraph")
            scan_file = self._files.member(scan_path, ".data")
            if graph_file.parent != scan_file.parent or graph_file.parent.name != key:
                raise ValueError("checkpoint group differs")
            graph, scans = graph_file.read_bytes(), scan_file.read_bytes()
            if (
                not graph
                or not scans
                or (sha256(graph).digest(), sha256(scans).digest()) != (graph_hash, scan_hash)
            ):
                raise ValueError("checkpoint checksum differs")
            fixed = None
            if payload_hash is not None:
                fixed_file = self._files.member(
                    str(Path(graph_path).with_suffix(".fixed")), ".fixed"
                )
                fixed = FixedCheckpoint.from_storage(
                    fixed_file.read_bytes(), payload_hash, graph_hash, scan_hash, graph, scans
                )
            observation_cut = self._stored_observation_cut(
                map_id, generation, key, graph_path, scan_path, graph_hash, scan_hash, payload_hash
            )
            return StoredCheckpoint(key, graph, scans, grid, fixed, observation_cut)

    def _stored_observation_cut(
        self,
        map_id: str,
        generation: int,
        key: str,
        graph_path: str,
        scan_path: str,
        graph_hash: bytes,
        scan_hash: bytes,
        fixed_hash: bytes | None,
    ) -> ObservationCut | None:
        """Check the small authenticated cut against the SQLite pointer's proofs.

        Save uses this under its writer transaction without reading old graph
        bodies. Full read_checkpoint additionally validates those actual bodies.
        """
        graph = self._files.member(graph_path, ".posegraph")
        scans = self._files.member(scan_path, ".data")
        if graph.parent != scans.parent or graph.parent.name != key:
            raise ValueError("checkpoint group differs")
        payload = self._files.observation_cut(
            str(Path(graph_path).with_suffix(".observation-cut")), _CUT_SIZE
        )
        if payload is None:
            return None
        if fixed_hash is None:
            raise ValueError("observation cut requires a complete fixed checkpoint")
        return _read_observation_cut(payload, map_id, generation, graph_hash, scan_hash, fixed_hash)

    def _recover(self, db: sqlite3.Connection) -> None:
        # Called under the same writer lock as publication, including on reopen.
        references = {
            row[0]
            for row in db.execute(
                "SELECT checkpoint_key FROM maps WHERE checkpoint_key IS NOT NULL"
            )
        }
        self._files.recover(references)

    def _collect_after_commit(self) -> None:
        try:
            with self._connect(write=True) as db:
                self._recover(db)
        except OSError:
            # The new pointer is already durable. Retry owned cleanup on reopen/save.
            logging.getLogger(__name__).warning("checkpoint cleanup deferred", exc_info=True)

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
        observation_cut: ObservationCut | None = None,
    ) -> Catalog:
        """Publish one complete cut; optional input coverage belongs to this group.

        The single caller obtains coverage from journal.synced_cut() and owns
        the proof that this graph/fixed capture includes exactly that input cut.
        Hash binding preserves that claim, without proving SDK application.
        Journal collection is deliberately a separate post-commit caller action.
        """
        return self._save(
            map_id,
            raster,
            prefix,
            fixed=fixed,
            expected_checkpoint_id=expected_checkpoint_id,
            expected_generation=expected_generation,
            observation_cut=observation_cut,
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
        observation_cut: ObservationCut | None = None,
    ) -> Catalog:
        graph, scans = (path.read_bytes() for path in graph_files(prefix))
        if not graph or not scans:
            raise OSError("slam_toolbox produced an empty checkpoint")
        if fixed is not None:
            fixed.validate(graph, scans)
            fixed.validate_raster(raster)
        key = uuid4().hex
        with self._connect(write=True) as db:
            current = db.execute(
                """SELECT m.generation,m.checkpoint_key,m.payload_sha256,
                          m.posegraph_path,m.scan_data_path,m.posegraph_sha256,m.scan_data_sha256
                   FROM maps m
                   JOIN map_selection s ON s.map_id=m.id
                   WHERE m.id=? AND m.deleted_at_us IS NULL AND s.generation=?""",
                (map_id, expected_generation),
            ).fetchone()
            if (
                current is None
                or (fixed is None and current[2] is not None)
                or (fixed is not None and current[1] != expected_checkpoint_id)
            ):
                raise ValueError("checkpoint changed or requires a fixed cut")
            if observation_cut is not None and (
                fixed is None
                or observation_cut.map_id != map_id
                or observation_cut.generation != current[0]
            ):
                raise ValueError("observation cut map content generation differs")
            if current[1] is not None:
                previous_cut = self._stored_observation_cut(
                    map_id,
                    current[0],
                    current[1],
                    current[3],
                    current[4],
                    current[5],
                    current[6],
                    current[2],
                )
                if previous_cut is not None and (
                    observation_cut is None or observation_cut.watermark < previous_cut.watermark
                ):
                    raise ValueError("checkpoint observation coverage cannot regress or disappear")
            self._recover(db)
            members = {"map.posegraph": graph, "map.data": scans}
            if fixed is not None:
                members["map.fixed"] = fixed.payload
                if observation_cut is not None:
                    members["map.observation-cut"] = _observation_cut_bytes(
                        observation_cut, graph, scans, fixed.payload
                    )
            graph_path, scan_path = self._files.install(key, members)
            db.execute(
                """UPDATE maps SET version=version+1,checkpoint_key=?,saved_at_us=?,
                   posegraph_path=?,scan_data_path=?,grid_id=?,payload_sha256=?,
                   posegraph_sha256=?,scan_data_sha256=? WHERE id=?""",
                (
                    key,
                    now_us(),
                    graph_path,
                    scan_path,
                    raster.grid_id,
                    fixed.proof.payload_sha256 if fixed else None,
                    sha256(graph).digest(),
                    sha256(scans).digest(),
                    map_id,
                ),
            )
            catalog = self._catalog(db)
        # A committed pointer always precedes removal of the prior complete group.
        # Failed/interrupted installations are collected under the next writer lock.
        self._collect_after_commit()
        return catalog

    def clear(self, map_id: str, receipt: Receipt, *, expected_generation: int) -> Catalog:
        """Advance the fence and forget the current group before removing owned files."""
        with self._connect(write=True) as db:
            selected = db.execute("SELECT map_id,generation FROM map_selection").fetchone()
            if (
                selected != (map_id, expected_generation)
                or receipt.generation != expected_generation + 1
            ):
                raise ValueError("map generation changed")
            changed = db.execute(
                """UPDATE maps SET generation=generation+1,version=version+1,
                   checkpoint_key=NULL,saved_at_us=NULL,posegraph_path=NULL,scan_data_path=NULL,
                   grid_id=NULL,payload_sha256=NULL,posegraph_sha256=NULL,scan_data_sha256=NULL
                   WHERE id=? AND deleted_at_us IS NULL""",
                (map_id,),
            )
            if changed.rowcount != 1:
                raise ValueError("map unavailable")
            db.execute("UPDATE map_selection SET generation=?", (receipt.generation,))
            self._record(db, receipt, map_id=map_id)
            catalog = self._catalog(db)
        self._collect_after_commit()
        return catalog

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
