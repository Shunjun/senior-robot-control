"""Durable catalog, operation receipts and paired raster/pose-graph checkpoints."""

import logging
import sqlite3
from collections.abc import Callable
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from struct import Struct
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.mapping import MapCatalogEntryPayload, MapRefPayload

from minimal_vehicle.checkpoint_files import CheckpointFiles
from minimal_vehicle.database import Database, now_us
from minimal_vehicle.observation_journal import ObservationCut, ObservationJournal
from minimal_vehicle.raster import Raster
from minimal_vehicle.stable_checkpoint import (
    MAX_RECEIPT,
    MAX_RECORD,
    FixedCheckpoint,
    RuntimeProof,
    verify_observation_context,
)

_CUT_HEADER = Struct("<8sIQQ32s32s32s32s")
_CUT_MAGIC = b"MVOCUT\0\0"
_RUNTIME_PROOF = Struct("<Q32s")
_CUT_SIZE = _CUT_HEADER.size + 32
_MAX_CUT_SIZE = _CUT_SIZE + _RUNTIME_PROOF.size + 4 + MAX_RECEIPT + MAX_RECORD


# 按上下文和运行时证明选择格式版本，编码观测截点并附加摘要。
def _observation_cut_bytes(
    cut: ObservationCut,
    graph: bytes,
    scans: bytes,
    fixed: bytes,
    context: bytes = b"",
    runtime: RuntimeProof | None = None,
) -> bytes:
    # //Compatible: cuts without native continuation retain the exact v1 format.
    header = _CUT_HEADER.pack(
        _CUT_MAGIC,
        3 if runtime else (2 if context else 1),
        cut.generation,
        cut.watermark,
        sha256(cut.map_id.encode()).digest(),
        sha256(graph).digest(),
        sha256(scans).digest(),
        sha256(fixed).digest(),
    )
    body = (
        header + (_RUNTIME_PROOF.pack(runtime.size, runtime.digest) if runtime else b"") + context
    )
    return body + sha256(body).digest()


# 校验截点长度、摘要和版本，拆出地图代次、水位、上下文及可选运行时证明。
def _read_observation_cut(
    payload: bytes,
    map_id: str,
    generation: int,
    graph_hash: bytes,
    scan_hash: bytes,
    fixed_hash: bytes,
) -> tuple[ObservationCut, bytes, RuntimeProof | None]:
    if (
        not _CUT_SIZE <= len(payload) <= _MAX_CUT_SIZE
        or sha256(payload[:-32]).digest() != payload[-32:]
    ):
        raise ValueError("invalid observation cut length or checksum")
    magic, version, content_generation, watermark, *proof = _CUT_HEADER.unpack_from(payload)
    context = payload[_CUT_HEADER.size : -32]
    runtime = None
    if version == 3:
        if len(context) <= _RUNTIME_PROOF.size:
            raise ValueError("truncated runtime cut")
        runtime = RuntimeProof(*_RUNTIME_PROOF.unpack_from(context))
        context = context[_RUNTIME_PROOF.size :]
    if (
        magic != _CUT_MAGIC
        or version not in (1, 2, 3)
        or bool(context) != (version >= 2)
        or content_generation != generation
        or proof != [sha256(map_id.encode()).digest(), graph_hash, scan_hash, fixed_hash]
    ):
        raise ValueError("observation cut identity or file proof differs")
    if context:
        length = int.from_bytes(context[:4], "little")
        if not 0 < length <= MAX_RECEIPT or not 0 < len(context) - 4 - length <= MAX_RECORD:
            raise ValueError("invalid observation recovery context length")
    return ObservationCut(map_id, generation, watermark), context, runtime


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
    observation_context: bytes = b""
    runtime: bytes | None = None


# 从同一前缀派生位姿图和扫描数据路径。
def graph_files(prefix: Path) -> tuple[Path, Path]:
    """The files written and consumed by slam_toolbox Serialize/DeserializePoseGraph."""
    return prefix.with_suffix(".posegraph"), prefix.with_suffix(".data")


class MapStorage:
    """Catalog and immutable checkpoints in the shared vehicle database."""

    # 绑定地图根目录、车辆数据库及检查点文件管理器。
    def __init__(
        self, root: Path, *, database: Database | None = None, robot_id: str | None = None
    ) -> None:
        self._root = root
        self._robot_id = robot_id
        self.database = database or Database(root / "vehicle.db")
        self._path = self.database.path
        self._files = CheckpointFiles(root)

    # 按读写意图取得数据库事务上下文。
    def _connect(self, *, write: bool = False):
        return self.database.connect(write=write)

    # 导入旧数据并清理未引用文件组，返回恢复后的目录。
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

    # 从地图行和选择记录重建条目、当前地图及选择代次。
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

    # 在同一事务中执行增删和选择变更，登记操作回执并返回新目录。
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

    # 把操作标识、地图、命令、代次和错误写入回执表。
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

    # 单独提交失败回执，供重试和查询使用。
    def record_failure(self, receipt: Receipt) -> None:
        with self._connect(write=True) as db:
            self._record(db, receipt)

    # 按操作编号还原命令及错误枚举，无记录时返回空值。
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

    # 按数据库引用读取图和栅格，验证固定证据、观测上下文及运行时证明的一致性。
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
            observation_cut, context, proof, runtime = self._stored_observation_cut(
                map_id, generation, key, graph_path, scan_path, graph_hash, scan_hash, payload_hash
            )
            if context:
                native = verify_observation_context(context, fixed, observation_cut.watermark)
                native.check_map(map_id, generation)
                if native.runtime != proof:
                    raise ValueError("stored runtime proof differs from native receipt")
            return StoredCheckpoint(
                key, graph, scans, grid, fixed, observation_cut, context, runtime
            )

    # 将文件归属声明与数据库摘要交叉核对，仅按有效证明读取运行时数据。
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
    ) -> tuple[ObservationCut | None, bytes, RuntimeProof | None, bytes | None]:
        """Check the small authenticated cut against the SQLite pointer's proofs.

        Save verifies any required runtime under its writer transaction. Full
        read_checkpoint additionally validates the actual graph and fixed bodies.
        """
        graph = self._files.member(graph_path, ".posegraph")
        scans = self._files.member(scan_path, ".data")
        if graph.parent != scans.parent or graph.parent.name != key:
            raise ValueError("checkpoint group differs")
        payload, has_runtime = self._files.observation_cut(
            str(Path(graph_path).with_suffix(".observation-cut")), _MAX_CUT_SIZE
        )
        if payload is None:
            return None, b"", None, None
        if fixed_hash is None:
            raise ValueError("observation cut requires a complete fixed checkpoint")
        cut, context, proof = _read_observation_cut(
            payload, map_id, generation, graph_hash, scan_hash, fixed_hash
        )
        if has_runtime != (proof is not None):
            raise ValueError("checkpoint owner and observation cut disagree about runtime")
        runtime = None
        if proof is not None:
            runtime = proof.read(
                self._files.member(str(Path(graph_path).with_suffix(".runtime")), ".runtime")
            )
        return cut, context, proof, runtime

    # 收集仍被地图引用的组名，再清理其余受管文件。
    def _recover(self, db: sqlite3.Connection) -> None:
        # Called under the same writer lock as publication, including on reopen.
        references = {
            row[0]
            for row in db.execute(
                "SELECT checkpoint_key FROM maps WHERE checkpoint_key IS NOT NULL"
            )
        }
        self._files.recover(references)

    # 提交后另开事务回收旧组，清理失败时记日志留待重试。
    def _collect_after_commit(self) -> None:
        try:
            with self._connect(write=True) as db:
                self._recover(db)
        except (OSError, sqlite3.Error):
            # The new pointer is already durable. Retry owned cleanup on reopen/save.
            logging.getLogger(__name__).warning("checkpoint cleanup deferred", exc_info=True)

    # 按地图内容代次和已提交基线打开容量为 64 MiB 的观测日志。
    def open_journal(self, map_id: str, baseline: int = 0) -> ObservationJournal:
        with self._connect() as db:
            row = db.execute(
                "SELECT generation FROM maps WHERE id=? AND deleted_at_us IS NULL", (map_id,)
            ).fetchone()
        if row is None:
            raise ValueError("missing journal map")
        return ObservationJournal(
            self._root, map_id, row[0], max_bytes=64 << 20, committed_baseline=baseline
        )

    # 将已核验的位姿图和扫描数据写到恢复前缀下。
    def extract_graph(self, map_id: str, prefix: Path) -> None:
        saved = self.read_checkpoint(map_id)
        for path, content in zip(
            graph_files(prefix), (saved.posegraph, saved.scan_data), strict=True
        ):
            path.write_bytes(content)

    # 按预期代次保存普通栅格和图文件。
    def save(
        self, map_id: str, raster: Raster, prefix: Path, *, expected_generation: int
    ) -> Catalog:
        return self._save(map_id, raster, prefix, expected_generation=expected_generation)

    # 将固定栅格、证据及可选观测范围作为同一检查点交给保存流程。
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
        observation_context: bytes = b"",
        before_commit: Callable[[], None] | None = None,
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
            observation_context=observation_context,
            before_commit=before_commit,
        )

    # 核验图与证据组合和代次，安装新文件组后更新数据库引用，提交后回收旧组。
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
        observation_context: bytes = b"",
        before_commit: Callable[[], None] | None = None,
    ) -> Catalog:
        graph, scans = (path.read_bytes() for path in graph_files(prefix))
        if not graph or not scans:
            raise OSError("slam_toolbox produced an empty checkpoint")
        if fixed is not None:
            fixed.validate(graph, scans)
            fixed.validate_raster(raster)
        if not observation_context and (
            prefix.with_suffix(".runtime").exists() or prefix.with_suffix(".journal-cut").exists()
        ):
            raise ValueError("runtime capture requires its authenticated journal receipt")
        runtime, runtime_proof = None, None
        if observation_context:
            if fixed is None or observation_cut is None:
                raise ValueError("recovery context requires a fixed observation cut")
            native = verify_observation_context(
                observation_context, fixed, observation_cut.watermark
            )
            native.check_map(map_id, observation_cut.generation)
            runtime_proof = native.runtime
            if runtime_proof is None:
                raise ValueError("historical native journal receipts are read-only")
            runtime = runtime_proof.read(prefix.with_suffix(".runtime"))
            with prefix.with_suffix(".journal-cut").open("rb") as receipt:
                if receipt.read(MAX_RECEIPT + 1) != native.receipt:
                    raise ValueError("native recovery receipt differs from frozen files")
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
                previous_cut, previous_context, previous_runtime = self._stored_observation_cut(
                    map_id,
                    current[0],
                    current[1],
                    current[3],
                    current[4],
                    current[5],
                    current[6],
                    current[2],
                )[:3]
                if previous_cut is not None and (
                    observation_cut is None
                    or observation_cut.watermark < previous_cut.watermark
                    or (previous_runtime and not runtime_proof)
                    or (previous_context and not observation_context)
                ):
                    raise ValueError("checkpoint observation coverage cannot regress or disappear")
            self._recover(db)
            members = {"map.posegraph": graph, "map.data": scans}
            if fixed is not None:
                members["map.fixed"] = fixed.payload
                if observation_cut is not None:
                    members["map.observation-cut"] = _observation_cut_bytes(
                        observation_cut,
                        graph,
                        scans,
                        fixed.payload,
                        observation_context,
                        runtime_proof,
                    )
            if runtime is not None:
                members["map.runtime"] = runtime
            graph_path, scan_path = self._files.install(key, members)
            if runtime_proof is not None:
                installed = self._stored_observation_cut(
                    map_id,
                    current[0],
                    key,
                    graph_path,
                    scan_path,
                    fixed.proof.posegraph_sha256,
                    fixed.proof.scan_data_sha256,
                    fixed.proof.payload_sha256,
                )[:3]
                if installed != (observation_cut, observation_context, runtime_proof):
                    raise ValueError("installed runtime group differs from frozen cut")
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
            if before_commit is not None:
                before_commit()
        # A committed pointer always precedes removal of the prior complete group.
        # Failed/interrupted installations are collected under the next writer lock.
        self._collect_after_commit()
        return catalog

    # 按代次清空检查点引用并推进代次，事务完成后回收文件。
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

    # 仅在清空操作回执仍匹配时标记新运行环境已就绪。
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
