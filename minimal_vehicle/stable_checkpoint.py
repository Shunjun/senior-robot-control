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

# //Compatible Native code verifies v3 and v4 projections against the same envelope.
CELL_FORMATS = (3, 4, 5)
_HEADER = Struct("<8sIQQ")
_TEXT_LENGTH = Struct("<I")
_GRID = Struct("<ddd4q4Q")
_HASH_BYTES = 32


def _native_header(payload: bytes) -> tuple[tuple[int, str, str], Geometry, int, int]:
    # Mirrors only the native format envelope. Native reconstruction validates
    # the support and mask records before a restored stable layer is installed.
    if len(payload) < _HEADER.size:
        raise ValueError("missing stable checkpoint header")
    magic, version, length, sequence = _HEADER.unpack_from(payload)
    if magic != b"MVFIXED\0" or version not in CELL_FORMATS or length != len(payload):
        raise ValueError("unsupported version or invalid checkpoint length")
    offset = _HEADER.size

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
    if resolution != 0.03:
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

    @property
    def format_version(self) -> int:
        _native_header(self.payload)
        return _HEADER.unpack_from(self.payload)[1]

    @property
    def identity(self) -> tuple[str, int, int]:
        return (
            self.proof.reference_generation,
            self.proof.graph_sequence,
            _native_header(self.payload)[2],
        )

    def _verified_geometry(self) -> Geometry:
        proof = self.proof
        identity, geometry, _, _ = _native_header(self.payload)
        if identity != (
            proof.graph_sequence,
            proof.reference_generation,
            proof.anchor_digest,
        ):
            raise ValueError("native checkpoint and graph proof describe different cuts")
        if sha256(self.payload).digest() != proof.payload_sha256:
            raise ValueError("stable checkpoint payload checksum differs")
        return geometry

    def validate(self, posegraph: bytes, scan_data: bytes) -> None:
        self._verified_geometry()
        proof = self.proof
        if (sha256(posegraph).digest(), sha256(scan_data).digest()) != (
            proof.posegraph_sha256,
            proof.scan_data_sha256,
        ):
            raise ValueError("graph files differ from the fixed checkpoint proof")

    def restore_raster(
        self, previous: Raster | None = None, *, expected_grid_id: str | None = None
    ) -> Raster:
        """Rebuild a v5 grid from the authenticated checkpoint, without a sidecar."""
        geometry = self._verified_geometry()
        if self.format_version != 5:
            raise ValueError("no packed raster in this checkpoint version")
        pixels = self.payload[-(geometry.width * geometry.height) :]
        raster = Raster.build(geometry, pixels, previous, version=3)
        self.validate_raster(raster)
        if expected_grid_id is not None and expected_grid_id != raster.grid_id:
            raise ValueError("packed raster differs from stored grid id")
        return raster

    def validate_raster(self, raster: Raster) -> None:
        _, geometry, _, expected = _native_header(self.payload)
        dual = self.format_version == 5
        if raster.geometry != geometry or raster.version != (3 if dual else 2):
            raise ValueError("cell raster geometry or semantic version differs from native cut")
        value = 14695981039346656037
        if dual:
            marker = len(self.payload) - len(raster.encoded_cells) - 1
            if (
                marker < 0
                or self.payload[marker] not in (3, 4)
                or not self.payload.endswith(raster.encoded_cells)
            ):
                raise ValueError("packed grid differs from stable checkpoint")
            for byte in (5, self.payload[marker]):
                value = ((value ^ byte) * 1099511628211) & ((1 << 64) - 1)
        # Tile rows are traversed in native row-major order without a second dense BLOB.
        for y in range(geometry.height):
            for x in range(raster.columns):
                width = min(32, geometry.width - x * 32)
                tile = raster.tiles[(y // 32) * raster.columns + x]
                for cell in tile[(y % 32) * width : (y % 32 + 1) * width]:
                    if (cell & 15) not in (0, 1, 2, 4) or cell >> 4 > (3 if dual else 0):
                        raise ValueError("candidate or invalid class in durable cell raster")
                    value = ((value ^ cell) * 1099511628211) & ((1 << 64) - 1)
        if value != expected:
            raise ValueError("cell raster belongs to a different native evidence cut")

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

    def stage_restore(self, prefix: Path) -> None:
        prefix.with_suffix(".fixed").write_bytes(self.payload)
        proof = self.proof
        prefix.with_suffix(".fixed-proof").write_bytes(
            proof.payload_sha256 + proof.posegraph_sha256 + proof.scan_data_sha256,
        )


RECORD_HEADER = Struct("<8sIQ4I")
MAX_RECORD = 16 << 20  # Native outbox, including v4 terrain records.
MAX_RECEIPT = 32 << 10
MAX_RUNTIME = 32 << 20


def _anchor_valid(meta: dict[str, object], sequence: int, version: int) -> bool:
    continuation = meta.get("continuation")
    if not isinstance(continuation, dict):
        return version < 4
    # //Compatible v4 carries the stationary witness, v5 a new odometry epoch.
    if version < 4:
        return "bridge" not in continuation and "reanchor" not in continuation
    key = "reanchor" if version == 5 else "bridge"
    bridge = continuation.get(key)
    if not isinstance(bridge, dict) or {"bridge", "reanchor"} <= continuation.keys():
        return False
    if version == 5 and (
        "witness_sha256" in bridge
        or bridge.get("id") != meta.get("evidence_epoch_id")
        or type(bridge.get("frames")) is not int
        or bridge["frames"] != 3
        or meta.get("algorithm_version") not in (1, 2)
    ):
        return False

    def digest(text: object, size: int) -> bool:
        return (
            isinstance(text, str)
            and len(text) == size
            and all(c in "0123456789abcdef" for c in text)
        )

    pose = bridge.get("pose")
    stamp = meta.get("source_stamp_ns")
    return (
        digest(bridge.get("id"), 32)
        and digest(bridge.get("parent"), 64)
        and digest(bridge.get("evidence_sha256" if version == 5 else "witness_sha256"), 64)
        and (bridge.get("previous") == "" or digest(bridge.get("previous"), 32))
        and type(bridge.get("through")) is int
        and 0 < bridge["through"] < sequence
        and type(stamp) is int
        and type(bridge.get("stamp_ns")) is int
        and 0 < bridge["stamp_ns"] < stamp
        and isinstance(pose, list)
        and len(pose) == 3
        and all(type(n) in (int, float) and isfinite(n) for n in pose)
    )


def replayable_fixed(meta: dict) -> bool:
    """Check terminal shape here. Native replay must reproduce the actual refusal."""
    status = meta.get("fixed_status")
    # //Compatible Applied records predate the explicit fixed protocol.
    protocol = meta.get("fixed_protocol", 1)
    if type(status) is not int or type(protocol) is not int or protocol != 1:
        return False
    if status == 0:
        return "fixed_rejection" not in meta and meta.get("error", "") == ""
    if (
        status != 3
        or "fixed_protocol" not in meta
        or meta.get("fixed_rejection")
        not in (
            "hit_footprint",
            "world_tail",
            "local_tail",
            "ray_span",
            "invalid_ray",
            "candidate_ray",
            "projection",
            "raster_extent",
        )
        or meta.get("error") != ""
        or meta.get("legacy") is not False
        or meta.get("sdk_callback_entered") is not True
        or meta.get("receipted_replay") is not False
        or type(meta.get("sdk_registered")) is not bool
        or type(meta.get("sdk_addscan_entered")) is not bool
        or type(meta.get("sdk_unique_id")) is not int
        or any(
            type(meta.get(key)) is not int or not 0 <= meta[key] < 1 << 64
            for key in (
                "graph_before",
                "graph_after",
                "evidence_before",
                "evidence_after",
                "persistent_before",
                "persistent_after",
                "sdk_anchor_count",
                "source_stamp_ns",
                "sampled_steady_ns",
            )
        )
    ):
        return False
    for key in ("anchor_digest", "persistent_state_sha256"):
        digest = meta.get(key)
        if (
            not isinstance(digest, str)
            or len(digest) != 64
            or any(c not in "0123456789abcdef" for c in digest)
        ):
            return False
    continuation = meta.get("continuation")
    if not isinstance(continuation, dict):
        return False
    basis = continuation.get("basis")
    if not isinstance(basis, dict) or type(basis.get("anchor_id")) is not int:
        return False
    if (
        any(
            type(continuation.get(key)) is not int or not 0 < continuation[key] < 1 << 64
            for key in ("gate_calls", "gate_stamp_ns")
        )
        or continuation.get("source_stamp_ns") != meta["source_stamp_ns"]
        or continuation.get("sampled_steady_ns") != meta["sampled_steady_ns"]
        or continuation["gate_stamp_ns"] > meta["source_stamp_ns"]
        or (
            meta["sdk_addscan_entered"] and continuation["gate_stamp_ns"] != meta["source_stamp_ns"]
        )
        or meta["persistent_before"] > meta["evidence_before"]
        or meta["persistent_after"] > meta["evidence_after"]
    ):
        return False
    registered = meta["sdk_registered"]
    if registered:
        if not meta["sdk_addscan_entered"] or meta["sdk_unique_id"] != basis["anchor_id"]:
            return False
    elif meta["sdk_unique_id"] != -1:
        return False
    if (
        basis["anchor_id"] < 0
        or not meta["sdk_anchor_count"]
        or not meta["graph_after"]
        or meta["graph_after"] != meta["graph_before"] + registered
    ):
        return False
    if meta["evidence_after"] == meta["evidence_before"]:
        return meta["persistent_after"] == meta["persistent_before"]
    return (
        registered
        and meta["persistent_after"] == meta["evidence_after"] == meta["evidence_before"] + 1
    )


def observation_metadata(payload: bytes, sequence: int) -> dict:
    if not RECORD_HEADER.size <= len(payload) <= MAX_RECORD:
        raise ValueError("invalid native observation size")
    magic, version, source, meta, scan, odom, laser = RECORD_HEADER.unpack_from(payload)
    if (
        version not in (3, 4)
        or (version == 3 and len(payload) > 1 << 20)  # //Compatible
        or (magic, source) != (b"MVOBSRC\0", sequence)
        or (
            not min(meta, scan, odom, laser)
            or meta > 8192
            or RECORD_HEADER.size + meta + scan + odom + laser + 32 != len(payload)
        )
    ):
        raise ValueError("native observation identity or lengths differ")
    metadata = json.loads(payload[RECORD_HEADER.size : RECORD_HEADER.size + meta])
    if not isinstance(metadata, dict):
        raise ValueError("missing observation metadata")
    continuation = metadata.get("continuation")
    if (
        sha256(memoryview(payload)[:-32]).digest() != payload[-32:]
        or not isinstance(continuation, dict)
        or type(metadata.get("algorithm_version")) is not int
        or metadata["algorithm_version"] != version - 2
        or metadata.get("laser_frame") != "mv_circle_end_projection"
        or type(metadata.get("projection_bins")) is not int
        or not 0 < metadata["projection_bins"] <= 65535
        or not isinstance(metadata.get("installation_hex"), str)
        or not 0 < len(metadata["installation_hex"]) <= 512
        or len(metadata["installation_hex"]) % 2
        or any(c not in "0123456789abcdef" for c in metadata["installation_hex"])
        or any(
            type(metadata.get(key)) is not int or not 0 < metadata[key] < 1 << 64
            for key in ("circle", "prediction_version", "source_stamp_ns")
        )
        or any(
            not isinstance(metadata.get(key), str) or not 0 < len(metadata[key]) <= 128
            for key in ("source", "prediction_source", "sensor_frame", "body_frame")
        )
    ):
        raise ValueError("invalid compensated observation identity or digest")
    if version == 4 and (
        type(metadata.get("depth_generation")) is not int
        or not 0 <= metadata["depth_generation"] < 1 << 64
        or type(metadata.get("depth_through_ns")) is not int
        or not 0 <= metadata["depth_through_ns"] <= metadata["source_stamp_ns"]
        or metadata.get("map_write_version") != 5
    ):
        raise ValueError("invalid terrain observation frontier")
    cut_version = 5 if "reanchor" in continuation else 4 if "bridge" in continuation else 3
    if not _anchor_valid(metadata, sequence, cut_version):
        raise ValueError("missing observation metadata")
    return metadata


@dataclass(frozen=True)
class RuntimeProof:
    size: int
    digest: bytes

    def __post_init__(self) -> None:
        if type(self.size) is not int or not 0 < self.size <= MAX_RUNTIME or len(self.digest) != 32:
            raise ValueError("invalid runtime size or digest")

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
        hashes = data.get("proof_sha256")
        digest = hashes.get("runtime") if isinstance(hashes, dict) else None
        if (
            not isinstance(digest, str)
            or len(digest) != 64
            or fixed.format_version not in CELL_FORMATS
        ):
            raise ValueError("missing runtime proof for five-state cut")
        runtime = RuntimeProof(data.get("runtime_bytes"), bytes.fromhex(digest))
        expected["runtime"] = runtime.digest.hex()
        if (
            type(data.get("version")) is not int
            or data["version"] not in (3, 4, 5)
            or data.get("poisoned") is not False
            or type(w) is not int
            or type(assigned) is not int
            or type(ack) is not int
            or not 0 <= ack <= w == assigned < 1 << 64
            or w == 0
            or not isinstance(owner, str)
            or str(UUID(owner)) != owner
            or data.get("reference_generation") != proof.reference_generation
            or not isinstance(data.get("continuation"), dict)
            or data.get("proof_sha256") != expected
        ):
            raise ValueError("journal cut differs from frozen graph, raster or completed source")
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
            raise ValueError("invalid map identity or recovery context digest")
        meta = json.loads(bytes.fromhex(context_hex))
        if (
            not isinstance(meta, dict)
            or not _anchor_valid(meta, w, data["version"])
            or not replayable_fixed(meta)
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

    def check_map(self, map_id: str, generation: int) -> None:
        cut = json.loads(self.receipt)
        if (cut["map_id"], cut["content_generation"]) != (
            map_id,
            generation,
        ):
            raise ValueError("native journal cut belongs to a different map content generation")

    def bind_record(self, record: bytes) -> bytes:
        meta = observation_metadata(record, self.watermark)
        cut = json.loads(self.receipt)
        if (
            meta.get("owner_id") != self.owner_id
            or meta.get("reference_generation") != cut["reference_generation"]
            or meta.get("continuation") != cut["continuation"]
            or not replayable_fixed(meta)
            or meta.get("error") != ""
        ):
            raise ValueError("journal cut differs from its terminal observation")
        if not _anchor_valid(meta, self.watermark, cut["version"]) or sha256(
            record
        ).hexdigest() != cut.get("record_sha256"):
            raise ValueError("cut differs from its exact terminal observation")
        size = RECORD_HEADER.unpack_from(record)[3]
        if (
            bytes.fromhex(cut["context_hex"])
            != record[RECORD_HEADER.size : RECORD_HEADER.size + size]
            or meta.get("map_id") != cut["map_id"]
            or type(meta.get("content_generation")) is not int
            or meta["content_generation"] != cut["content_generation"]
        ):
            raise ValueError("continuation does not contain the original W metadata")
        return _TEXT_LENGTH.pack(len(self.receipt)) + self.receipt + record


def verify_observation_context(
    context: bytes, fixed: FixedCheckpoint, watermark: int
) -> NativeJournalCut:
    if (
        not 4 < len(context) <= 4 + MAX_RECEIPT + MAX_RECORD
        or fixed.format_version not in CELL_FORMATS
    ):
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
        if fixed.format_version == 5:
            raster = fixed.restore_raster(previous)
            if pixels != raster.encoded_cells:
                raise ValueError("fixed grid differs from packed checkpoint")
        # //Compatible v3/v4 carry five-state pixels in the sidecar only.
        elif 3 in pixels:
            raise ValueError("runtime candidate in durable native cut")
        else:
            raster = Raster.build(geometry, pixels, previous, version=2)
        cut = None
        if journal:
            with prefix.with_suffix(".journal-cut").open("rb") as stream:
                cut = NativeJournalCut.decode(stream.read(MAX_RECEIPT + 1), fixed, digests[3])
            if cut.runtime is not None:
                cut.runtime.read(prefix.with_suffix(".runtime"))
        return cls(fixed, raster, cut)
