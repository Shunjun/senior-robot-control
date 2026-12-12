"""Local binding between native checkpoint bytes and a caller-supplied graph cut."""

import json
from dataclasses import dataclass
from hashlib import sha256
from math import isfinite
from pathlib import Path
from struct import Struct
from uuid import UUID

from minimal_vehicle.checkpoint_files import read_regular
from minimal_vehicle.raster import Geometry, Raster

_HEADER = Struct("<8sIQQ")
_TEXT_LENGTH = Struct("<I")
_GRID = Struct("<ddd4q4Q")
_HASH_BYTES = 32


# 检查固定检查点布局与版本，提取图标识、网格参数、证据及校验值。
def _native_header(payload: bytes) -> tuple[tuple[int, str, str], Geometry, int, int]:
    # Mirrors only the native format envelope. Native reconstruction validates
    # the support and mask records before a restored stable layer is installed.
    if len(payload) < _HEADER.size:
        raise ValueError("missing stable checkpoint header")
    magic, version, length, sequence = _HEADER.unpack_from(payload)
    # //Compatible: v1 retains unclassified free masks; v2 carries explicit sources.
    if magic != b"MVFIXED\0" or version not in (1, 2, 3) or length != len(payload):
        raise ValueError("unsupported version or invalid checkpoint length")
    offset = _HEADER.size

    # 按长度读取非空 UTF-8 字段并推进共享偏移量。
    def read_text() -> str:
        nonlocal offset
        if len(payload) - offset < _TEXT_LENGTH.size:
            raise ValueError("truncated checkpoint graph identity")
        (size,) = _TEXT_LENGTH.unpack_from(payload, offset)
        offset += _TEXT_LENGTH.size
        end = offset + size
        if not size or end > len(payload):
            raise ValueError("truncated checkpoint graph identity")
        result = payload[offset:end].decode("utf-8")
        offset = end
        return result

    reference, digest = read_text(), read_text()
    if len(digest) != 64 or any(char not in "0123456789abcdef" for char in digest):
        raise ValueError("invalid checkpoint anchor digest")
    # Origin, extent, four watermarks/checksums and three collection counts.
    if len(payload) - offset < _GRID.size + 3 * 4:
        raise ValueError("incomplete checkpoint")
    resolution, x, y, left, bottom, right, top, _, evidence, _, checksum = _GRID.unpack_from(
        payload, offset
    )
    if resolution != (0.03 if version == 3 else 0.05):
        raise ValueError("incomplete checkpoint or unsupported resolution")
    grid = Geometry(
        right - left, top - bottom, resolution, x + left * resolution, y + bottom * resolution, 0.0
    )
    return (sequence, reference, digest), grid, evidence, checksum


@dataclass(frozen=True)
class FixedCutProof:
    """Facts from the graph owner which captured the same cut as the native payload."""

    graph_sequence: int
    reference_generation: str
    anchor_digest: str
    posegraph_sha256: bytes
    scan_data_sha256: bytes
    payload_sha256: bytes


@dataclass(frozen=True)
class FixedCheckpoint:
    payload: bytes
    proof: FixedCutProof

    # 完整校验头部后返回编码版本。
    @property
    def format_version(self) -> int:
        _native_header(self.payload)
        return _HEADER.unpack_from(self.payload)[1]

    # 用参考代次、图序号和证据修订号标识一次冻结。
    @property
    def identity(self) -> tuple[str, int, int]:
        return (
            self.proof.reference_generation,
            self.proof.graph_sequence,
            _native_header(self.payload)[2],
        )

    # 比对头部与证明，验证固定数据、位姿图和扫描文件的摘要。
    def validate(self, posegraph: bytes, scan_data: bytes) -> None:
        proof = self.proof
        if _native_header(self.payload)[0] != (
            proof.graph_sequence,
            proof.reference_generation,
            proof.anchor_digest,
        ):
            raise ValueError("native checkpoint and graph proof describe different cuts")
        if sha256(self.payload).digest() != proof.payload_sha256:
            raise ValueError("stable checkpoint payload checksum differs")
        if (sha256(posegraph).digest(), sha256(scan_data).digest()) != (
            proof.posegraph_sha256,
            proof.scan_data_sha256,
        ):
            raise ValueError("graph files differ from the fixed checkpoint proof")

    # 核对第三版栅格几何，按行排除候选和非法像素并复算持久数据校验值。
    def validate_raster(self, raster: Raster) -> None:
        if self.format_version != 3:
            return  # //Compatible: historical installs retain their original paired-cut validation.
        _, geometry, _, expected = _native_header(self.payload)
        if raster.geometry != geometry or raster.version != 2:
            raise ValueError("v3 raster geometry or semantic version differs from native cut")
        value = 14695981039346656037
        # Tile rows are traversed in native row-major order without a second dense BLOB.
        for y in range(geometry.height):
            for x in range(raster.columns):
                width = min(32, geometry.width - x * 32)
                tile = raster.tiles[(y // 32) * raster.columns + x]
                for cell in tile[(y % 32) * width : (y % 32 + 1) * width]:
                    if cell not in (0, 1, 2, 4):
                        raise ValueError("candidate or invalid class in v3 durable raster")
                    value = ((value ^ cell) * 1099511628211) & ((1 << 64) - 1)
        if value != expected:
            raise ValueError("v3 raster belongs to a different native evidence cut")

    # 从存储的头部及摘要重建证明，核对图文件后返回检查点。
    @classmethod
    def from_storage(
        cls,
        payload: bytes,
        digest: bytes,
        posegraph_digest: bytes,
        scan_data_digest: bytes,
        posegraph: bytes,
        scan_data: bytes,
    ) -> "FixedCheckpoint":
        result = cls(
            payload,
            FixedCutProof(
                *_native_header(payload)[0],
                posegraph_digest,
                scan_data_digest,
                digest,
            ),
        )
        result.validate(posegraph, scan_data)
        return result

    # 暂存固定数据和按约定顺序拼接的三份摘要。
    def stage_restore(self, prefix: Path) -> None:
        prefix.with_suffix(".fixed").write_bytes(self.payload)
        proof = self.proof
        prefix.with_suffix(".fixed-proof").write_bytes(
            proof.payload_sha256 + proof.posegraph_sha256 + proof.scan_data_sha256,
        )


RECORD_HEADER = Struct("<8sIQ4I")
MAX_RECORD = 1 << 20
MAX_RECEIPT = 32 << 10
MAX_RUNTIME = 32 << 20


# 按记录版本检查交接桥接信息的存在性、序号、摘要和位姿。
def _bridge_valid(meta: dict, sequence: int, modern: bool) -> bool:
    continuation = meta.get("continuation")
    bridge = continuation.get("bridge") if isinstance(continuation, dict) else None
    if not modern:
        return bridge is None
    if not isinstance(bridge, dict):
        return False

    # 检查摘要是否为指定长度的小写十六进制串。
    def digest(text, size):
        return (
            isinstance(text, str)
            and len(text) == size
            and all(c in "0123456789abcdef" for c in text)
        )

    pose = bridge.get("pose")
    return (
        digest(bridge.get("id"), 32)
        and digest(bridge.get("parent"), 64)
        and digest(bridge.get("witness_sha256"), 64)
        and (bridge.get("previous") == "" or digest(bridge.get("previous"), 32))
        and type(bridge.get("through")) is int
        and 0 < bridge["through"] < sequence
        and type(meta.get("source_stamp_ns")) is int
        and type(bridge.get("stamp_ns")) is int
        and 0 < bridge["stamp_ns"] < meta["source_stamp_ns"]
        and isinstance(pose, list)
        and len(pose) == 3
        and all(type(n) in (int, float) and isfinite(n) for n in pose)
    )


# 校验观测记录大小及头部后提取元数据。
def observation_metadata(payload: bytes, sequence: int) -> dict:
    if not RECORD_HEADER.size <= len(payload) <= MAX_RECORD:
        raise ValueError("invalid native observation size")
    magic, version, source, meta, scan, odom, laser = RECORD_HEADER.unpack_from(payload)
    if (
        version not in (1, 2)
        or (magic, source) != (b"MVOBSRC\0", sequence)
        or (
            not min(meta, scan, odom, laser)
            or RECORD_HEADER.size + meta + scan + odom + laser != len(payload)
        )
    ):
        raise ValueError("native observation identity or lengths differ")
    metadata = json.loads(payload[RECORD_HEADER.size : RECORD_HEADER.size + meta])
    if not isinstance(metadata, dict) or not _bridge_valid(metadata, sequence, version == 2):
        raise ValueError("missing observation metadata")
    return metadata


@dataclass(frozen=True)
class RuntimeProof:
    size: int
    digest: bytes

    # 限制运行时文件大小并检查摘要长度。
    def __post_init__(self) -> None:
        if type(self.size) is not int or not 0 < self.size <= MAX_RUNTIME or len(self.digest) != 32:
            raise ValueError("invalid runtime size or digest")

    # 按冻结大小读取普通文件，复核实际长度与摘要。
    def read(self, path: Path) -> bytes:
        content = read_regular(path, self.size)
        if len(content) != self.size or sha256(content).digest() != self.digest:
            raise ValueError("runtime member differs from its frozen proof")
        return content


@dataclass(frozen=True)
class NativeJournalCut:
    owner_id: str
    watermark: int
    receipt: bytes
    runtime: RuntimeProof | None = None

    # 解析限长回执，按版本核对日志水位、图和固定证据，提取运行时证明。
    @classmethod
    def decode(cls, raw: bytes, fixed: FixedCheckpoint, grid_digest: bytes) -> "NativeJournalCut":
        proof = fixed.proof
        if len(raw) > MAX_RECEIPT:
            raise ValueError("oversized native journal cut")
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise ValueError("invalid native journal cut")
        w, assigned, ack = (data.get(k) for k in ("watermark", "assigned_through", "acked_through"))
        owner = data.get("owner_id")
        expected = dict(
            posegraph=proof.posegraph_sha256.hex(),
            data=proof.scan_data_sha256.hex(),
            fixed=proof.payload_sha256.hex(),
            fixed_grid=grid_digest.hex(),
        )
        runtime = None
        if data.get("version") in (3, 4):
            hashes = data.get("proof_sha256")
            digest = hashes.get("runtime") if isinstance(hashes, dict) else None
            if not isinstance(digest, str) or len(digest) != 64 or fixed.format_version != 3:
                raise ValueError("missing runtime proof for five-state cut")
            runtime = RuntimeProof(data.get("runtime_bytes"), bytes.fromhex(digest))
            expected["runtime"] = runtime.digest.hex()
        if (
            type(data.get("version")) is not int
            or data["version"] not in (1, 2, 3, 4)
            or data.get("poisoned") is not False
            or any(type(n) is not int for n in (w, assigned, ack))
            or not 0 <= ack <= w == assigned < 1 << 64
            or w == 0
            or not isinstance(owner, str)
            or str(UUID(owner)) != owner
            or data.get("reference_generation") != proof.reference_generation
            or not isinstance(data.get("continuation"), dict)
            or data.get("proof_sha256") != expected
        ):
            raise ValueError("journal cut differs from frozen graph, raster or completed source")
        if data["version"] >= 2:
            context_hex = data.get("context_hex")
            if (
                not isinstance(data.get("map_id"), str)
                or not data["map_id"]
                or type(data.get("content_generation")) is not int
                or not 0 <= data["content_generation"] < 1 << 64
                or not isinstance(context_hex, str)
                or not 0 < len(context_hex) <= 16384
                or sha256(bytes.fromhex(context_hex)).hexdigest() != data.get("context_sha256")
            ):
                raise ValueError("invalid v2 map identity or recovery context digest")
            meta = json.loads(bytes.fromhex(context_hex))
            if (
                not isinstance(meta, dict)
                or not _bridge_valid(meta, w, data["version"] == 4)
                or (
                    runtime is not None
                    and (
                        not isinstance(meta.get("evidence_epoch_id"), str)
                        or not meta["evidence_epoch_id"]
                    )
                )
                or meta.get("owner_id") != owner
                or meta.get("map_id") != data["map_id"]
                or type(meta.get("content_generation")) is not int
                or meta["content_generation"] != data["content_generation"]
                or meta.get("reference_generation") != proof.reference_generation
                or meta.get("anchor_digest") != proof.anchor_digest
                or type(meta.get("graph_after")) is not int
                or meta["graph_after"] != proof.graph_sequence
                or type(meta.get("evidence_after")) is not int
                or meta["evidence_after"] != fixed.identity[2]
                or meta.get("continuation") != data["continuation"]
            ):
                raise ValueError("terminal context differs from frozen graph or evidence")
        return cls(owner, w, raw, runtime)

    # 对携带地图身份的回执核验地图编号和内容代次。
    def check_map(self, map_id: str, generation: int) -> None:
        cut = json.loads(self.receipt)
        if cut["version"] >= 2 and (cut["map_id"], cut["content_generation"]) != (
            map_id,
            generation,
        ):
            raise ValueError("native journal cut belongs to a different map content generation")

    # 核对水位记录和冻结回执，将带长度的回执与原始记录拼接。
    def bind_record(self, record: bytes) -> bytes:
        meta = observation_metadata(record, self.watermark)
        cut = json.loads(self.receipt)
        if (
            meta.get("owner_id") != self.owner_id
            or meta.get("reference_generation") != cut["reference_generation"]
            or meta.get("continuation") != cut["continuation"]
            or meta.get("fixed_status") != 0
            or meta.get("error") != ""
        ):
            raise ValueError("journal cut differs from its terminal observation")
        source_version = RECORD_HEADER.unpack_from(record)[1]
        if (source_version == 2) != (cut["version"] == 4) or (
            source_version == 2 and sha256(record).hexdigest() != cut.get("record_sha256")
        ):
            raise ValueError("bridge cut differs from its exact terminal observation")
        if cut["version"] >= 2:
            size = RECORD_HEADER.unpack_from(record)[3]
            if (
                bytes.fromhex(cut["context_hex"])
                != record[RECORD_HEADER.size : RECORD_HEADER.size + size]
                or meta.get("map_id") != cut["map_id"]
                or type(meta.get("content_generation")) is not int
                or meta["content_generation"] != cut["content_generation"]
            ):
                raise ValueError("v2 continuation does not contain the original W metadata")
        return _TEXT_LENGTH.pack(len(self.receipt)) + self.receipt + record


# 拆分持久上下文并复核栅格、截点水位和关联观测记录。
def verify_observation_context(
    context: bytes, fixed: FixedCheckpoint, watermark: int
) -> NativeJournalCut:
    if not 4 < len(context) <= 4 + MAX_RECEIPT + MAX_RECORD or fixed.format_version != 3:
        raise ValueError("invalid recovery context for fixed checkpoint")
    (size,) = _TEXT_LENGTH.unpack_from(context)
    if not 0 < size <= MAX_RECEIPT or 4 + size >= len(context):
        raise ValueError("invalid recovery receipt length")
    raw = context[4 : 4 + size]
    data = json.loads(raw)
    hashes = data.get("proof_sha256") if isinstance(data, dict) else None
    grid = hashes.get("fixed_grid") if isinstance(hashes, dict) else None
    if not isinstance(grid, str) or len(grid) != 64:
        raise ValueError("missing recovery pixel digest")
    cut = NativeJournalCut.decode(raw, fixed, bytes.fromhex(grid))
    if cut.watermark != watermark:
        raise ValueError("recovery context has a different watermark")
    cut.bind_record(context[4 + size :])
    return cut


@dataclass(frozen=True)
class FixedCapture:
    """The synchronous native cut and its raster, from one private SDK prefix."""

    fixed: FixedCheckpoint
    raster: Raster
    journal_cut: NativeJournalCut | None = None

    # 读取冻结证明及配套文件，按版本还原栅格，需要日志时核验截点和运行时文件。
    @classmethod
    def read(
        cls, prefix: Path, previous: Raster | None = None, *, journal: bool = False
    ) -> "FixedCapture":
        receipt = prefix.with_suffix(".fixed-proof").read_bytes()
        if len(receipt) != 4 * _HASH_BYTES:
            raise ValueError("invalid native checkpoint receipt")
        digests = [receipt[i : i + _HASH_BYTES] for i in range(0, len(receipt), _HASH_BYTES)]
        graph = prefix.with_suffix(".posegraph").read_bytes()
        scans = prefix.with_suffix(".data").read_bytes()
        pixels = prefix.with_suffix(".fixed-grid").read_bytes()
        if not graph or not scans or sha256(pixels).digest() != digests[3]:
            raise ValueError("native checkpoint files do not match the receipt")
        payload = prefix.with_suffix(".fixed").read_bytes()
        fixed = FixedCheckpoint.from_storage(payload, *digests[:3], graph, scans)
        geometry = _native_header(payload)[1]
        if fixed.format_version == 3 and 3 in pixels:
            raise ValueError("runtime candidate in durable native cut")
        cut = None
        if journal:
            with prefix.with_suffix(".journal-cut").open("rb") as stream:
                cut = NativeJournalCut.decode(stream.read(MAX_RECEIPT + 1), fixed, digests[3])
            if cut.runtime is not None:
                cut.runtime.read(prefix.with_suffix(".runtime"))
        return cls(
            fixed,
            Raster.build(geometry, pixels, previous, version=2 if fixed.format_version == 3 else 1),
            cut,
        )
