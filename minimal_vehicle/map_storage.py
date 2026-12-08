"""Durable catalog, operation receipts and paired raster/pose-graph checkpoints."""

import json
import sqlite3
import time
from collections.abc import Iterator
from contextlib import closing, contextmanager
from dataclasses import asdict, dataclass
from pathlib import Path
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapCatalogEntryPayload, MapRefPayload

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
    """Use one SQLite transaction to commit or delete all parts of an owned map."""

    def __init__(self, root: Path) -> None:
        self._root = root
        self._path = root / "maps.sqlite3"

    @contextmanager
    def _connect(self) -> Iterator[sqlite3.Connection]:
        with closing(sqlite3.connect(self._path)) as db, db:
            db.execute("PRAGMA foreign_keys = ON")
            db.execute("PRAGMA secure_delete = ON")
            yield db

    def open(self) -> Catalog:
        self._root.mkdir(parents=True, exist_ok=True)
        with self._connect() as db:
            db.executescript("""
                CREATE TABLE IF NOT EXISTS maps (
                    id TEXT PRIMARY KEY, name TEXT NOT NULL, version INTEGER NOT NULL DEFAULT 0,
                    checkpoint_id TEXT, saved_at REAL, geometry TEXT, raster BLOB,
                    posegraph BLOB, scan_data BLOB, grid_id TEXT
                );
                CREATE TABLE IF NOT EXISTS selection (
                    singleton INTEGER PRIMARY KEY CHECK(singleton = 1),
                    map_id TEXT REFERENCES maps(id), generation INTEGER NOT NULL
                );
                INSERT OR IGNORE INTO selection VALUES (1, NULL, 0);
                CREATE TABLE IF NOT EXISTS operations (
                    id TEXT PRIMARY KEY, command TEXT NOT NULL,
                    generation INTEGER NOT NULL, error TEXT
                );
                CREATE TABLE IF NOT EXISTS fixed_checkpoint (
                    map_id TEXT PRIMARY KEY REFERENCES maps(id) ON DELETE CASCADE,
                    checkpoint_id TEXT NOT NULL,
                    payload BLOB NOT NULL,
                    payload_sha256 BLOB NOT NULL,
                    posegraph_sha256 BLOB NOT NULL,
                    scan_data_sha256 BLOB NOT NULL
                );
            """)
            return self._catalog(db)

    @staticmethod
    def _catalog(db: sqlite3.Connection) -> Catalog:
        active, generation = db.execute("SELECT map_id, generation FROM selection").fetchone()
        entries = {
            map_id: MapCatalogEntryPayload(
                map_ref=MapRefPayload(map_id=map_id, reference_revision=0),
                name=name,
                version=version,
                checkpoint_id=checkpoint_id,
                saved_at=saved_at,
                home_id=None,
            )
            for map_id, name, version, checkpoint_id, saved_at in db.execute(
                "SELECT id, name, version, checkpoint_id, saved_at FROM maps ORDER BY rowid"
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
        with self._connect() as db:
            if create is not None:
                db.execute("INSERT INTO maps (id, name) VALUES (?, ?)", create)
            db.execute(
                "UPDATE selection SET map_id = ?, generation = ?", (active_id, receipt.generation)
            )
            if delete is not None:
                db.execute("DELETE FROM maps WHERE id = ?", (delete,))
            self._record(db, receipt)
            return self._catalog(db)

    @staticmethod
    def _record(db: sqlite3.Connection, receipt: Receipt) -> None:
        db.execute(
            "INSERT INTO operations VALUES (?, ?, ?, ?)",
            (receipt.operation_id, receipt.command, receipt.generation, receipt.error),
        )

    def record_failure(self, receipt: Receipt) -> None:
        with self._connect() as db:
            self._record(db, receipt)

    def receipt(self, operation_id: str) -> Receipt | None:
        with self._connect() as db:
            row = db.execute(
                "SELECT command, generation, error FROM operations WHERE id = ?",
                (operation_id,),
            ).fetchone()
        if row is None:
            return None
        command, generation, error = row
        return Receipt(
            operation_id, command, generation, ErrorCode(error) if error is not None else None
        )

    def extract_graph(self, map_id: str, prefix: Path) -> None:
        # Compatible: stock restoration also works with no fixed extension.
        with self._connect() as db:
            graph = db.execute(
                "SELECT posegraph, scan_data FROM maps WHERE id = ? AND checkpoint_id IS NOT NULL",
                (map_id,),
            ).fetchone()
        if graph is None or not all(graph):
            raise OSError("missing SLAM checkpoint")
        for path, content in zip(graph_files(prefix), graph, strict=True):
            path.write_bytes(content)

    def read_checkpoint(self, map_id: str) -> StoredCheckpoint:
        with self._connect() as db:
            row = db.execute(
                """SELECT m.checkpoint_id, m.posegraph, m.scan_data, m.grid_id,
                          f.payload, f.payload_sha256, f.posegraph_sha256, f.scan_data_sha256
                   FROM maps m LEFT JOIN fixed_checkpoint f
                     ON f.map_id = m.id AND f.checkpoint_id = m.checkpoint_id
                   WHERE m.id = ? AND m.checkpoint_id IS NOT NULL""",
                (map_id,),
            ).fetchone()
        if row is None or not all(row[1:3]):
            raise OSError("missing SLAM checkpoint")
        checkpoint, graph, scan_data, grid_id, *extension = row
        # Compatible: a newer stock writer may have left an extension for a prior checkpoint.
        fixed = (
            None
            if extension[0] is None
            else FixedCheckpoint.from_storage(*extension, graph, scan_data)
        )
        return StoredCheckpoint(checkpoint, graph, scan_data, grid_id, fixed)

    def save(self, map_id: str, raster: Raster, prefix: Path) -> Catalog:
        # Compatible: preserve the existing stock call and checkpoint layout.
        return self._save(map_id, raster, prefix)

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
        """Commit a native snapshot and the graph files from its supplied cut proof."""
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
        fixed: FixedCheckpoint | None = None,
        expected_checkpoint_id: str | None = None,
        expected_generation: int | None = None,
    ) -> Catalog:
        graph = tuple(path.read_bytes() for path in graph_files(prefix))
        if not all(graph):
            raise OSError("slam_toolbox produced an empty checkpoint")
        if fixed is None:
            fence = """NOT EXISTS (SELECT 1 FROM fixed_checkpoint f
                                   WHERE f.map_id = maps.id
                                   AND f.checkpoint_id = maps.checkpoint_id)"""
            expected = ()
        else:
            fixed.validate(*graph)
            fence = """maps.checkpoint_id IS ? AND EXISTS
                       (SELECT 1 FROM selection WHERE map_id = maps.id AND generation = ?)"""
            expected = (expected_checkpoint_id, expected_generation)
        checkpoint_id = uuid4().hex
        with self._connect() as db:
            changed = db.execute(
                f"""UPDATE maps SET version = version + 1, checkpoint_id = ?, saved_at = ?,
                    geometry = ?, raster = ?, posegraph = ?, scan_data = ?, grid_id = ?
                    WHERE id = ? AND {fence}""",
                (
                    checkpoint_id,
                    time.time(),
                    json.dumps(asdict(raster.geometry)),
                    b"".join(raster.tiles),
                    *graph,
                    raster.grid_id,
                    map_id,
                    *expected,
                ),
            )
            if changed.rowcount != 1:
                raise ValueError("checkpoint changed or requires a fixed cut")
            if fixed is not None:
                db.execute(
                    """INSERT INTO fixed_checkpoint VALUES (?, ?, ?, ?, ?, ?)
                       ON CONFLICT(map_id) DO UPDATE SET checkpoint_id = excluded.checkpoint_id,
                       payload = excluded.payload, payload_sha256 = excluded.payload_sha256,
                       posegraph_sha256 = excluded.posegraph_sha256,
                       scan_data_sha256 = excluded.scan_data_sha256""",
                    (
                        map_id,
                        checkpoint_id,
                        fixed.payload,
                        fixed.proof.payload_sha256,
                        fixed.proof.posegraph_sha256,
                        fixed.proof.scan_data_sha256,
                    ),
                )
            return self._catalog(db)
