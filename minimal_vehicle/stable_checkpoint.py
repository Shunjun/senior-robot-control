"""Local binding between native checkpoint bytes and a caller-supplied graph cut."""

from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from struct import Struct

from minimal_vehicle.raster import Geometry, Raster

_HEADER = Struct("<8sIQQ")
_TEXT_LENGTH = Struct("<I")
_GRID = Struct("<ddd4q4Q")
_HASH_BYTES = 32


def _native_header(payload: bytes) -> tuple[tuple[int, str, str], Geometry, int]:
    # Mirrors only the native format envelope. Native reconstruction validates
    # the support and mask records before a restored stable layer is installed.
    if len(payload) < _HEADER.size:
        raise ValueError("missing stable checkpoint header")
    magic, version, length, sequence = _HEADER.unpack_from(payload)
    # //Compatible: v1 retains unclassified free masks; v2 carries explicit sources.
    if magic != b"MVFIXED\0" or version not in (1, 2) or length != len(payload):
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
    resolution, x, y, left, bottom, right, top, _, evidence, _, _ = _GRID.unpack_from(
        payload, offset
    )
    if resolution != 0.05:
        raise ValueError("incomplete checkpoint or unsupported resolution")
    grid = Geometry(
        right - left, top - bottom, resolution, x + left * resolution, y + bottom * resolution, 0.0
    )
    return (sequence, reference, digest), grid, evidence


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
    def identity(self) -> tuple[str, int, int]:
        return (
            self.proof.reference_generation,
            self.proof.graph_sequence,
            _native_header(self.payload)[2],
        )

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


@dataclass(frozen=True)
class FixedCapture:
    """The synchronous native cut and its raster, from one private SDK prefix."""

    fixed: FixedCheckpoint
    raster: Raster

    @classmethod
    def read(cls, prefix: Path, previous: Raster | None = None) -> "FixedCapture":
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
        return cls(fixed, Raster.build(geometry, pixels, previous))
