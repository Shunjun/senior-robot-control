"""Immutable qualified facts and the private, replace-only current-scan mailbox.

The basis is a copy of the graph owner's verified cut, never a localization owner.
Readers compare revision (not ScanKey): invalidation and retirement may have no scan.
Steady coordinates are meaningful only on the recorded host boot.
"""

import json
import math
import os
import stat
import threading
import time
from collections.abc import Sequence
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from typing import TYPE_CHECKING, Generic, Literal, TypeAlias, TypeVar, overload

from senior_perception.vision.raw_capture import RawCaptureHeader, capture_from_message

from vehicle_core.config import DeviceProfile
from vehicle_core.sample_time import SampleTime
from vehicle_core.values import Pose2D

if TYPE_CHECKING:
    from senior_perception.learning_view import LearningFilterView

    from senior_mapping.messages import SourceWire
    from senior_mapping.workspace import WorkspaceGrid

ScanSource: TypeAlias = tuple[str, str, str, int, int, str, str]

# The existing serialized-slot byte budget is independent of scan beam count.
MAX_SLOT_BYTES = 672 * 1024


def _text(value: str, limit: int) -> None:
    if not isinstance(value, str) or not value:
        raise ValueError("scan metadata text must be nonempty")


def _u64(value: int) -> None:
    if type(value) is not int or not 0 <= value < 1 << 64:
        raise ValueError("scan metadata is not uint64")


@dataclass(frozen=True)
class ScanKey:
    backend_boot: str
    bridge_boot_id: str
    source_epoch: str = field(compare=False)
    capture_generation: int
    clock_generation: int
    raw_gid: str = field(compare=False)
    bridge_gid: str = field(compare=False)
    sequence: int = field(compare=False)
    stamp_ns: int | None = None

    def __post_init__(self) -> None:
        _text(self.backend_boot, 36)
        _text(self.bridge_boot_id, 64)
        for value in (self.capture_generation, self.clock_generation, self.sequence):
            _u64(value)
        if self.stamp_ns is not None and (
            type(self.stamp_ns) is not int or not 0 <= self.stamp_ns < 1 << 63
        ):
            raise ValueError("invalid capture stamp")

    @classmethod
    def of(cls, boot: str, capture: RawCaptureHeader) -> "ScanKey":
        return cls(
            boot,
            capture.bridge_boot_id,
            capture.source_epoch,
            capture.capture_generation,
            capture.time.clock_generation,
            capture.raw_gid,
            capture.bridge_gid,
            capture.sequence,
            capture.stamp_ns,
        )

    @property
    def source(self) -> ScanSource:
        return (
            self.backend_boot,
            self.bridge_boot_id,
            "",
            self.capture_generation,
            self.clock_generation,
            "",
            "",
        )

    @property
    def source_payload(self) -> "SourceWire":
        return {
            "backend_boot": self.backend_boot,
            "bridge_boot_id": self.bridge_boot_id,
            "source_epoch": "",
            "capture_generation": self.capture_generation,
            "clock_generation": self.clock_generation,
            "raw_gid": "",
            "bridge_gid": "",
        }


@dataclass(frozen=True)
class Beam:
    index: int
    origin_odom: tuple[float, float]
    endpoint_odom: tuple[float, float] | None
    kind: Literal["hit", "self", "invalid", "clear"]
    clear_limit_m: float | None = None

    def __post_init__(self) -> None:
        if (
            type(self.index) is not int
            or self.index < 0
            or self.kind not in ("hit", "self", "invalid", "clear")
            or len(self.origin_odom) != 2
            or not all(math.isfinite(v) for v in self.origin_odom)
            or (self.kind == "hit" and self.endpoint_odom is None)
        ):
            raise ValueError("invalid beam")
        if self.endpoint_odom is not None and (
            len(self.endpoint_odom) != 2 or not all(math.isfinite(v) for v in self.endpoint_odom)
        ):
            raise ValueError("invalid endpoint")
        if self.clear_limit_m is not None and not math.isfinite(self.clear_limit_m):
            raise ValueError("invalid clear limit")


@dataclass(frozen=True)
class QualifiedScan:
    key: ScanKey
    capture: RawCaptureHeader
    geometry_id: str
    odom_base: Pose2D
    beams: tuple[Beam, ...]
    valid_until_steady_ns: int
    host_boot_id: str

    def __post_init__(self) -> None:
        _text(self.host_boot_id, 36)
        _text(self.geometry_id, 128)
        _text(self.capture.frame_id, 128)
        if (
            self.key != ScanKey.of(self.key.backend_boot, self.capture)
            or not self.capture.valid
            or tuple(beam.index for beam in self.beams) != tuple(range(len(self.beams)))
            or self.valid_until_steady_ns != self.capture.time.sample_steady_ns + 500_000_000
        ):
            raise ValueError("qualified scan identity or deadline changed")


def _point(point: tuple[float, float], pose: Pose2D) -> tuple[float, float]:
    x, y = point
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return pose.x + c * x - s * y, pose.y + s * x + c * y


def decode_qualified_scan(
    message: object,
    profile: DeviceProfile,
    *,
    learning_view: "LearningFilterView | None",
    host_boot_id: str,
) -> QualifiedScan:
    # //Compatible: base imports do not load optional safety geometry until decoding.
    from senior_perception.external_motion_features import external_feature_ranges
    from senior_perception.raw_safety_observation import SafetyScanView
    from senior_perception.self_filter import ScanObservation, filter_self

    from senior_mapping.messages import sdk_field, sdk_float, sdk_int, sdk_text

    scan = sdk_field(message, "scan")
    raw = SafetyScanView(scan)
    capture = capture_from_message(sdk_field(scan, "capture"))
    status, angle_sign = sdk_int(message, "status"), sdk_int(message, "raw_ray_angle_sign")
    geometry_id = sdk_text(message, "geometry_id")
    if (
        status != 1
        or not capture.valid
        or angle_sign not in (-1, 1)
        or not raw.ranges
        or not geometry_id
    ):
        raise ValueError("unqualified scan")
    mount, odom = sdk_field(message, "base_lidar"), sdk_field(message, "odom_base")
    q = sdk_field(mount, "rotation")
    qx, qy, qz, qw = (sdk_float(q, axis) for axis in ("x", "y", "z", "w"))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    translation = sdk_field(mount, "translation")
    mount_x, mount_y = sdk_float(translation, "x"), sdk_float(translation, "y")
    base = Pose2D(sdk_float(odom, "x"), sdk_float(odom, "y"), sdk_float(odom, "theta"))
    if not all(math.isfinite(v) for v in (base.x, base.y, base.yaw, mount_x, mount_y, yaw)):
        raise ValueError("nonfinite qualified geometry")
    # filter_self requires positive angular order. Reverse only for filtering, then
    # map every result back to the original raw beam index, including inverted mounts.
    inverted = angle_sign == -1
    ranges = tuple(
        float(v) if math.isfinite(v) and v < raw.range_max else math.nan for v in raw.ranges
    )  # no protocol proof for finite max or no-return
    first = (
        -(raw.angle_min + (len(ranges) - 1) * raw.angle_increment) if inverted else raw.angle_min
    )
    seconds = capture.time.stamp_ns / 1e9
    observation = ScanObservation(
        ranges[::-1] if inverted else ranges,
        first,
        raw.angle_increment,
        raw.range_min,
        raw.range_max,
        seconds,
        "ros",
        Pose2D(mount_x, mount_y, yaw),
        seconds,
        "base_link",
        seconds,
        transform_static=True,
    )
    filtered = filter_self(observation, profile)
    external = external_feature_ranges(filtered, learning_view)
    beams = []
    for ray in filtered.rays:
        kind = ray.kind
        if kind == "hit" and not math.isfinite(external[ray.index]):
            kind = "self"
        index = len(ranges) - 1 - ray.index if inverted else ray.index
        beams.append(
            Beam(
                index,
                _point(ray.origin, base),
                None if ray.endpoint is None else _point(ray.endpoint, base),
                kind,
            )
        )
    return QualifiedScan(
        ScanKey.of(sdk_text(message, "backend_boot"), capture),
        capture,
        geometry_id,
        base,
        tuple(sorted(beams, key=lambda b: b.index)),
        capture.time.sample_steady_ns + 500_000_000,
        host_boot_id,
    )


def project_hits(scan: QualifiedScan, map_to_odom: Pose2D) -> tuple[tuple[float, float], ...]:
    return tuple(
        _point(b.endpoint_odom, map_to_odom)
        for b in scan.beams
        if b.kind == "hit" and b.endpoint_odom is not None
    )


@dataclass(frozen=True)
class ReferenceBasis:
    map_id: str
    reference_revision: int
    reference_generation: str
    graph_sequence: int
    anchor_digest: str
    anchor_id: str
    map_basis: Pose2D
    odom_basis: Pose2D

    def __post_init__(self) -> None:
        for value in (self.map_id, self.reference_generation, self.anchor_id):
            _text(value, 128)
        if (
            not isinstance(self.anchor_digest, str)
            or len(self.anchor_digest) != 64
            or any(char not in "0123456789abcdef" for char in self.anchor_digest)
        ):
            raise ValueError("anchor digest must be SHA256 lowercase hex")
        _u64(self.reference_revision)
        _u64(self.graph_sequence)

    @property
    def token(self) -> tuple[str, int, str]:
        return self.map_id, self.reference_revision, self.reference_generation


@dataclass(frozen=True)
class ScanEnvelope:
    schema: int
    revision: int
    status: Literal["valid", "invalid", "retired"]
    reason: str
    session_nonce: str
    host_boot_id: str
    backend_boot: str
    key: ScanKey | None
    acceptance_floor: ScanKey | None
    acceptance_floor_steady_ns: int
    basis: ReferenceBasis | None
    valid_until_steady_ns: int
    scan: QualifiedScan | None


@dataclass(frozen=True)
class SlotRead:
    changed: bool
    envelope: ScanEnvelope | None = None


def _wire_record(value: object, names: str) -> dict[str, object]:
    if not isinstance(value, dict) or set(value) != set(names.split()):
        raise ValueError("contract fields changed")
    return {str(key): item for key, item in value.items()}


def _wire_text(value: object) -> str:
    if not isinstance(value, str):
        raise ValueError("text required")
    return value


def _wire_int(value: object) -> int:
    if type(value) is not int:
        raise ValueError("integer required")
    return value


def _wire_bool(value: object) -> bool:
    if type(value) is not bool:
        raise ValueError("boolean required")
    return value


def _wire_real(value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("number required")
    return value


def _wire_array(value: object) -> Sequence[object]:
    if not isinstance(value, (list, tuple)):
        raise ValueError("array required")
    return value


def _wire_point(value: object) -> tuple[float, float]:
    pair = _wire_array(value)
    if len(pair) != 2:
        raise ValueError("two coordinates required")
    return _wire_real(pair[0]), _wire_real(pair[1])


def _wire_pose(value: object) -> Pose2D:
    row = _wire_record(value, "x y yaw")
    return Pose2D(_wire_real(row["x"]), _wire_real(row["y"]), _wire_real(row["yaw"]))


def _wire_time(value: object) -> SampleTime:
    row = _wire_record(
        value, "stamp_ns received_ros_ns received_steady_ns sample_steady_ns clock_generation"
    )
    return SampleTime(
        _wire_int(row["stamp_ns"]),
        _wire_int(row["received_ros_ns"]),
        _wire_int(row["received_steady_ns"]),
        _wire_int(row["sample_steady_ns"]),
        _wire_int(row["clock_generation"]),
    )


def _wire_key(value: object) -> ScanKey | None:
    if value is None:
        return None
    # //Compatible: old serialized scan keys omitted the optional source stamp.
    if isinstance(value, dict) and "stamp_ns" not in value:
        value = {**value, "stamp_ns": None}
    row = _wire_record(
        value,
        "backend_boot bridge_boot_id source_epoch capture_generation "
        "clock_generation raw_gid bridge_gid sequence stamp_ns",
    )
    return ScanKey(
        backend_boot=_wire_text(row["backend_boot"]),
        bridge_boot_id=_wire_text(row["bridge_boot_id"]),
        source_epoch=_wire_text(row["source_epoch"]),
        capture_generation=_wire_int(row["capture_generation"]),
        clock_generation=_wire_int(row["clock_generation"]),
        raw_gid=_wire_text(row["raw_gid"]),
        bridge_gid=_wire_text(row["bridge_gid"]),
        sequence=_wire_int(row["sequence"]),
        stamp_ns=None if row["stamp_ns"] is None else _wire_int(row["stamp_ns"]),
    )


def _wire_source(value: object) -> "SourceWire | None":
    if value is None:
        return None
    row = _wire_record(
        value,
        "backend_boot bridge_boot_id source_epoch capture_generation "
        "clock_generation raw_gid bridge_gid",
    )
    result: SourceWire = dict(
        backend_boot=_wire_text(row["backend_boot"]),
        bridge_boot_id=_wire_text(row["bridge_boot_id"]),
        source_epoch=_wire_text(row["source_epoch"]),
        capture_generation=_wire_int(row["capture_generation"]),
        clock_generation=_wire_int(row["clock_generation"]),
        raw_gid=_wire_text(row["raw_gid"]),
        bridge_gid=_wire_text(row["bridge_gid"]),
    )
    ScanKey(
        result["backend_boot"],
        result["bridge_boot_id"],
        result["source_epoch"],
        result["capture_generation"],
        result["clock_generation"],
        result["raw_gid"],
        result["bridge_gid"],
        0,
    )
    return result


def _wire_bounds(value: object) -> tuple[float, float, float, float] | None:
    if value is None:
        return None
    raw = _wire_array(value)
    if len(raw) != 4:
        raise ValueError("invalid update bounds")
    bounds = (_wire_real(raw[0]), _wire_real(raw[1]), _wire_real(raw[2]), _wire_real(raw[3]))
    if not all(math.isfinite(v) for v in bounds) or bounds[0] > bounds[2] or bounds[1] > bounds[3]:
        raise ValueError("invalid update bounds")
    return bounds


def _wire_basis(value: object) -> ReferenceBasis | None:
    if value is None:
        return None
    row = _wire_record(
        value,
        "map_id reference_revision reference_generation graph_sequence "
        "anchor_digest anchor_id map_basis odom_basis",
    )
    return ReferenceBasis(
        map_id=_wire_text(row["map_id"]),
        reference_revision=_wire_int(row["reference_revision"]),
        reference_generation=_wire_text(row["reference_generation"]),
        graph_sequence=_wire_int(row["graph_sequence"]),
        anchor_digest=_wire_text(row["anchor_digest"]),
        anchor_id=_wire_text(row["anchor_id"]),
        map_basis=_wire_pose(row["map_basis"]),
        odom_basis=_wire_pose(row["odom_basis"]),
    )


def _wire_scan(value: object) -> QualifiedScan | None:
    if value is None:
        return None
    row = _wire_record(
        value, "key capture geometry_id odom_base beams valid_until_steady_ns host_boot_id"
    )
    capture = _wire_record(
        row["capture"],
        "time frame_id raw_gid bridge_gid source_epoch bridge_boot_id "
        "capture_generation sequence valid reason",
    )
    header = RawCaptureHeader(
        time=_wire_time(capture["time"]),
        frame_id=_wire_text(capture["frame_id"]),
        raw_gid=_wire_text(capture["raw_gid"]),
        bridge_gid=_wire_text(capture["bridge_gid"]),
        source_epoch=_wire_text(capture["source_epoch"]),
        bridge_boot_id=_wire_text(capture["bridge_boot_id"]),
        capture_generation=_wire_int(capture["capture_generation"]),
        sequence=_wire_int(capture["sequence"]),
        valid=_wire_bool(capture["valid"]),
        reason=_wire_text(capture["reason"]),
    )
    beams = []
    for value in _wire_array(row["beams"]):
        # //Compatible: the original Beam codec allowed an omitted clear limit.
        if isinstance(value, dict) and "clear_limit_m" not in value:
            value = {**value, "clear_limit_m": None}
        beam = _wire_record(value, "index origin_odom endpoint_odom kind clear_limit_m")
        kind = _wire_text(beam["kind"])
        if kind not in ("hit", "self", "invalid", "clear"):
            raise ValueError("invalid beam kind")
        beams.append(
            Beam(
                _wire_int(beam["index"]),
                _wire_point(beam["origin_odom"]),
                None if beam["endpoint_odom"] is None else _wire_point(beam["endpoint_odom"]),
                "hit"
                if kind == "hit"
                else "self"
                if kind == "self"
                else "invalid"
                if kind == "invalid"
                else "clear",
                None if beam["clear_limit_m"] is None else _wire_real(beam["clear_limit_m"]),
            )
        )
    key = _wire_key(row["key"])
    if key is None:
        raise ValueError("qualified scan requires key")
    return QualifiedScan(
        key,
        header,
        _wire_text(row["geometry_id"]),
        _wire_pose(row["odom_base"]),
        tuple(beams),
        _wire_int(row["valid_until_steady_ns"]),
        _wire_text(row["host_boot_id"]),
    )


def _decode(value: object) -> ScanEnvelope:
    row = _wire_record(
        value,
        "schema revision status reason session_nonce host_boot_id backend_boot "
        "key acceptance_floor acceptance_floor_steady_ns basis "
        "valid_until_steady_ns scan",
    )
    status = _wire_text(row["status"])
    if status not in ("valid", "invalid", "retired"):
        raise ValueError("invalid scan status")
    return ScanEnvelope(
        schema=_wire_int(row["schema"]),
        revision=_wire_int(row["revision"]),
        status="valid" if status == "valid" else "invalid" if status == "invalid" else "retired",
        reason=_wire_text(row["reason"]),
        session_nonce=_wire_text(row["session_nonce"]),
        host_boot_id=_wire_text(row["host_boot_id"]),
        backend_boot=_wire_text(row["backend_boot"]),
        key=_wire_key(row["key"]),
        acceptance_floor=_wire_key(row["acceptance_floor"]),
        acceptance_floor_steady_ns=_wire_int(row["acceptance_floor_steady_ns"]),
        basis=_wire_basis(row["basis"]),
        valid_until_steady_ns=_wire_int(row["valid_until_steady_ns"]),
        scan=_wire_scan(row["scan"]),
    )


class LatestScanSlot:
    """One encoder/writer and one replaceable candidate; no scan RPC or archive fsync.

    The serial writer cannot replace a published retirement with an older in-flight
    write. A reference transition publishes invalid and pins the last admitted key
    as its floor; it never reprojects the previous scan under a new R.
    """

    def __init__(self, path: Path, *, nonce: str, backend_boot: str, host_boot_id: str) -> None:
        for value in (nonce, backend_boot, host_boot_id):
            _text(value, 36)
        self.path = path
        directory = path.parent.lstat()
        if (
            not stat.S_ISDIR(directory.st_mode)
            or directory.st_uid != os.getuid()
            or directory.st_mode & 0o077
        ):
            raise ValueError("scan directory must be private and non-symlink")
        self.nonce, self.boot, self.host = nonce, backend_boot, host_boot_id
        self._condition = threading.Condition()
        self._revision = 0
        self._basis: ReferenceBasis | None = None
        self._last: ScanKey | None = None
        self._floor: ScanKey | None = None
        self._floor_steady_ns = 0
        self._retired = self._closed = self._busy = False
        self._pending: ScanEnvelope | None = None
        self.error: str | None = None
        self._thread = threading.Thread(target=self._run, name="latest-mapping-scan")
        self._thread.start()
        self.invalidate("starting")

    def _offer(
        self,
        status: Literal["valid", "invalid", "retired"],
        scan: QualifiedScan | None,
        reason: str,
    ) -> None:
        if len(reason.encode("utf-8")) > 64:
            raise ValueError("scan reason exceeds bound")
        self._revision += 1
        self._pending = ScanEnvelope(
            1,
            self._revision,
            status,
            reason,
            self.nonce,
            self.host,
            self.boot,
            None if scan is None else scan.key,
            self._floor,
            self._floor_steady_ns,
            self._basis,
            0 if scan is None else scan.valid_until_steady_ns,
            scan,
        )
        self._condition.notify()

    def install_reference(
        self, basis: ReferenceBasis, *, floor_steady_ns: int | None = None
    ) -> None:
        with self._condition:
            if self._closed:
                return
            if self._basis is None or self._basis.token != basis.token:
                self._floor = self._last
                self._floor_steady_ns = (
                    time.monotonic_ns() if floor_steady_ns is None else floor_steady_ns
                )
                self._retired = False
                self._basis = basis
                self._offer("invalid", None, "reference_changed")
            else:
                self._basis = basis

    def write(self, scan: QualifiedScan) -> bool:
        with self._condition:
            if (
                self._closed
                or self._retired
                or scan.key.backend_boot != self.boot
                or scan.host_boot_id != self.host
                or scan.capture.time.sample_steady_ns <= self._floor_steady_ns
            ):
                return False
            if self._last == scan.key:
                return False  # Coalesce the identical immutable sample; never renew its deadline.
            self._last = scan.key
            self._offer("valid", scan, "")
            return True

    def invalidate(self, reason: str = "invalid") -> None:
        with self._condition:
            if not self._closed and not self._retired:
                self._offer("invalid", None, reason)

    def retire(self) -> None:
        with self._condition:
            if not self._closed and not self._retired:
                self._retired = True
                self._floor = self._last
                self._offer("retired", None, "retired")

    def _run(self) -> None:
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending is not None or self._closed)
                if self._pending is None:
                    return
                row, self._pending, self._busy = self._pending, None, True
            temporary = self.path.with_suffix(".tmp")
            try:
                payload = json.dumps(asdict(row), allow_nan=False, separators=(",", ":")).encode()
                if len(payload) > MAX_SLOT_BYTES:
                    raise ValueError("scan encoding exceeds calculated bound")
                fd = os.open(
                    temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o600
                )
                with os.fdopen(fd, "wb") as stream:
                    os.fchmod(stream.fileno(), 0o600)
                    stream.write(payload)
                # Only this worker replaces the inode; later revisions always win.
                os.replace(temporary, self.path)
                self.error = None
            except (OSError, ValueError) as exc:
                self.error = str(exc)
            finally:
                with self._condition:
                    self._busy = False
                    self._condition.notify_all()

    def flush(self) -> None:
        """Lifecycle/test barrier, never called from the scan callback."""
        with self._condition:
            self._condition.wait_for(lambda: self._pending is None and not self._busy)
        if self.error:
            raise OSError(self.error)

    def read_after(self, revision: int) -> SlotRead:
        return read_latest_scan(
            self.path, revision, nonce=self.nonce, backend_boot=self.boot, host_boot_id=self.host
        )

    def close(self) -> None:
        self.retire()
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self._thread.join()


def read_latest_scan(
    path: Path, revision: int, *, nonce: str, backend_boot: str, host_boot_id: str
) -> SlotRead:
    """Open one bounded inode; consumers also fence basis against their graph cut."""
    directory_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        directory = os.fstat(directory_fd)
        if directory.st_uid != os.getuid() or directory.st_mode & 0o077:
            raise ValueError("untrusted scan directory")
        try:
            fd = os.open(
                path.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory_fd
            )
        except FileNotFoundError:
            return SlotRead(False)
    finally:
        os.close(directory_fd)
    with os.fdopen(fd, "rb") as stream:
        info = os.fstat(stream.fileno())
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != os.getuid()
            or info.st_mode & 0o077
            or info.st_size > MAX_SLOT_BYTES
        ):
            raise ValueError("untrusted scan inode")
        payload = stream.read(MAX_SLOT_BYTES + 1)
    if len(payload) > MAX_SLOT_BYTES:
        raise ValueError("scan inode grew beyond budget")
    row = _decode(json.loads(payload))
    if (
        row.schema != 1
        or row.session_nonce != nonce
        or row.backend_boot != backend_boot
        or row.host_boot_id != host_boot_id
        or row.status not in ("valid", "invalid", "retired")
    ):
        raise ValueError("scan envelope identity changed")
    _u64(row.revision)
    _u64(row.acceptance_floor_steady_ns)
    if row.status == "valid":
        if (
            row.scan is None
            or row.key is None
            or row.key != row.scan.key
            or row.key.backend_boot != backend_boot
            or row.scan.host_boot_id != host_boot_id
            or row.valid_until_steady_ns != row.scan.valid_until_steady_ns
            or row.scan.capture.time.sample_steady_ns <= row.acceptance_floor_steady_ns
        ):
            raise ValueError("scan envelope payload or reference floor changed")
    elif row.scan is not None or row.key is not None or row.valid_until_steady_ns != 0:
        raise ValueError("invalid scan envelope retained a payload")
    return SlotRead(row.revision > revision, row if row.revision > revision else None)


# Small startup-owned navigation contract, independent from the full scan mailbox.
MAX_CONTRACT_BYTES = 8192


@dataclass(frozen=True)
class CostmapGeometry:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float

    def __post_init__(self) -> None:
        for v in (self.width, self.height):
            _u64(v)
            if not v:
                raise ValueError("empty costmap geometry")
        if (
            self.width * self.height > 1048576
            or not all(
                type(v) in (int, float) and math.isfinite(v)
                for v in (self.resolution, self.origin_x, self.origin_y)
            )
            or self.resolution <= 0
        ):
            raise ValueError("invalid costmap geometry")

    @classmethod
    def of(cls, grid: "WorkspaceGrid") -> "CostmapGeometry":
        return cls(grid.width, grid.height, grid.resolution, grid.origin.x, grid.origin.y)


@dataclass(frozen=True)
class ReferenceAuthorization:
    schema: int = 1
    run_nonce: str = ""
    host_boot_id: str = ""
    owner_instance: str = ""
    revision: int = 0
    authority_epoch: int = 0
    status: str = "bootstrap"
    reason: str = ""
    map_id: str = ""
    reference_revision: int = 0
    reference_generation: str = ""
    backend_boot: str = ""
    source: "SourceWire | None" = None
    selection_token: str = ""
    selection_generation: int = 0
    acceptance_floor: ScanKey | None = None
    acceptance_floor_steady_ns: int = 0
    navigation_floor_steady_ns: int = 0
    fixed_revision: int = 0
    graph_sequence: int = 0
    anchor_digest: str = ""
    expected_grid_id: str = ""
    geometry: CostmapGeometry | None = None
    coverage_domain_epoch: int = 0
    global_instance_permit: str = ""
    local_instance_permit: str = ""
    lease_until_steady_ns: int = 0


@dataclass(frozen=True)
class CurrentLayerCoverage:
    schema: int = 1
    run_nonce: str = ""
    host_boot_id: str = ""
    owner_instance: str = ""
    authority_epoch: int = 0
    role: str = "global"
    role_instance_permit: str = ""
    plugin_instance: str = ""
    cycle: int = 0
    status: str = "invalid"
    reason: str = ""
    map_id: str = ""
    reference_revision: int = 0
    reference_generation: str = ""
    backend_boot: str = ""
    key: ScanKey | None = None
    sample_steady_ns: int = 0
    scan_deadline_steady_ns: int = 0
    coverage_domain_epoch: int = 0
    geometry: CostmapGeometry | None = None
    expected_fixed_revision: int = 0
    expected_grid_id: str = ""
    cycle_started_steady_ns: int = 0
    cycle_completed_steady_ns: int = 0
    valid_until_steady_ns: int = 0
    master_frame: str = ""
    master_geometry: CostmapGeometry | None = None
    updated_bounds: tuple[float, float, float, float] | None = None
    global_all_hits_covered: bool = False
    local_in_window_hits_covered: bool = False
    transform_valid: bool = False
    cleanup_complete: bool = False


def _contract_key(value: object) -> ScanKey:
    row = _wire_record(
        value,
        "backend_boot bridge_boot_id source_epoch capture_generation "
        "clock_generation raw_gid bridge_gid sequence stamp_ns",
    )
    return ScanKey(
        backend_boot=_wire_text(row["backend_boot"]),
        bridge_boot_id=_wire_text(row["bridge_boot_id"]),
        source_epoch=_wire_text(row["source_epoch"]),
        capture_generation=_wire_int(row["capture_generation"]),
        clock_generation=_wire_int(row["clock_generation"]),
        raw_gid=_wire_text(row["raw_gid"]),
        bridge_gid=_wire_text(row["bridge_gid"]),
        sequence=_wire_int(row["sequence"]),
        stamp_ns=None if row["stamp_ns"] is None else _wire_int(row["stamp_ns"]),
    )


def _geometry(value: object) -> CostmapGeometry:
    row = _wire_record(value, "width height resolution origin_x origin_y")
    return CostmapGeometry(
        width=_wire_int(row["width"]),
        height=_wire_int(row["height"]),
        resolution=_wire_real(row["resolution"]),
        origin_x=_wire_real(row["origin_x"]),
        origin_y=_wire_real(row["origin_y"]),
    )


def _authorization(value: object) -> ReferenceAuthorization:
    row = _wire_record(
        value,
        "schema run_nonce host_boot_id owner_instance revision authority_epoch "
        "status reason map_id reference_revision reference_generation "
        "backend_boot source selection_token selection_generation "
        "acceptance_floor acceptance_floor_steady_ns navigation_floor_steady_ns "
        "fixed_revision graph_sequence anchor_digest expected_grid_id geometry "
        "coverage_domain_epoch global_instance_permit local_instance_permit "
        "lease_until_steady_ns",
    )
    return ReferenceAuthorization(
        schema=_wire_int(row["schema"]),
        run_nonce=_wire_text(row["run_nonce"]),
        host_boot_id=_wire_text(row["host_boot_id"]),
        owner_instance=_wire_text(row["owner_instance"]),
        revision=_wire_int(row["revision"]),
        authority_epoch=_wire_int(row["authority_epoch"]),
        status=_wire_text(row["status"]),
        reason=_wire_text(row["reason"]),
        map_id=_wire_text(row["map_id"]),
        reference_revision=_wire_int(row["reference_revision"]),
        reference_generation=_wire_text(row["reference_generation"]),
        backend_boot=_wire_text(row["backend_boot"]),
        source=_wire_source(row["source"]),
        selection_token=_wire_text(row["selection_token"]),
        selection_generation=_wire_int(row["selection_generation"]),
        acceptance_floor=_wire_key(row["acceptance_floor"]),
        acceptance_floor_steady_ns=_wire_int(row["acceptance_floor_steady_ns"]),
        navigation_floor_steady_ns=_wire_int(row["navigation_floor_steady_ns"]),
        fixed_revision=_wire_int(row["fixed_revision"]),
        graph_sequence=_wire_int(row["graph_sequence"]),
        anchor_digest=_wire_text(row["anchor_digest"]),
        expected_grid_id=_wire_text(row["expected_grid_id"]),
        geometry=None if row["geometry"] is None else _geometry(row["geometry"]),
        coverage_domain_epoch=_wire_int(row["coverage_domain_epoch"]),
        global_instance_permit=_wire_text(row["global_instance_permit"]),
        local_instance_permit=_wire_text(row["local_instance_permit"]),
        lease_until_steady_ns=_wire_int(row["lease_until_steady_ns"]),
    )


def _coverage(value: object) -> CurrentLayerCoverage:
    row = _wire_record(
        value,
        "schema run_nonce host_boot_id owner_instance authority_epoch role "
        "role_instance_permit plugin_instance cycle status reason map_id "
        "reference_revision reference_generation backend_boot key "
        "sample_steady_ns scan_deadline_steady_ns coverage_domain_epoch "
        "geometry expected_fixed_revision expected_grid_id "
        "cycle_started_steady_ns cycle_completed_steady_ns "
        "valid_until_steady_ns master_frame master_geometry updated_bounds "
        "global_all_hits_covered local_in_window_hits_covered transform_valid "
        "cleanup_complete",
    )
    return CurrentLayerCoverage(
        schema=_wire_int(row["schema"]),
        run_nonce=_wire_text(row["run_nonce"]),
        host_boot_id=_wire_text(row["host_boot_id"]),
        owner_instance=_wire_text(row["owner_instance"]),
        authority_epoch=_wire_int(row["authority_epoch"]),
        role=_wire_text(row["role"]),
        role_instance_permit=_wire_text(row["role_instance_permit"]),
        plugin_instance=_wire_text(row["plugin_instance"]),
        cycle=_wire_int(row["cycle"]),
        status=_wire_text(row["status"]),
        reason=_wire_text(row["reason"]),
        map_id=_wire_text(row["map_id"]),
        reference_revision=_wire_int(row["reference_revision"]),
        reference_generation=_wire_text(row["reference_generation"]),
        backend_boot=_wire_text(row["backend_boot"]),
        key=_wire_key(row["key"]),
        sample_steady_ns=_wire_int(row["sample_steady_ns"]),
        scan_deadline_steady_ns=_wire_int(row["scan_deadline_steady_ns"]),
        coverage_domain_epoch=_wire_int(row["coverage_domain_epoch"]),
        geometry=None if row["geometry"] is None else _geometry(row["geometry"]),
        expected_fixed_revision=_wire_int(row["expected_fixed_revision"]),
        expected_grid_id=_wire_text(row["expected_grid_id"]),
        cycle_started_steady_ns=_wire_int(row["cycle_started_steady_ns"]),
        cycle_completed_steady_ns=_wire_int(row["cycle_completed_steady_ns"]),
        valid_until_steady_ns=_wire_int(row["valid_until_steady_ns"]),
        master_frame=_wire_text(row["master_frame"]),
        master_geometry=None
        if row["master_geometry"] is None
        else _geometry(row["master_geometry"]),
        updated_bounds=_wire_bounds(row["updated_bounds"]),
        global_all_hits_covered=_wire_bool(row["global_all_hits_covered"]),
        local_in_window_hits_covered=_wire_bool(row["local_in_window_hits_covered"]),
        transform_valid=_wire_bool(row["transform_valid"]),
        cleanup_complete=_wire_bool(row["cleanup_complete"]),
    )


def _contract_text_value(value: str) -> None:
    if not isinstance(value, str) or len(value.encode()) > 128:
        raise ValueError("contract text exceeds bound")


def _validate_contract(record: ReferenceAuthorization | CurrentLayerCoverage) -> None:
    if isinstance(record, ReferenceAuthorization):
        for value in (
            record.schema,
            record.revision,
            record.authority_epoch,
            record.reference_revision,
            record.selection_generation,
            record.acceptance_floor_steady_ns,
            record.navigation_floor_steady_ns,
            record.fixed_revision,
            record.graph_sequence,
            record.coverage_domain_epoch,
            record.lease_until_steady_ns,
        ):
            _u64(value)
        for text in (
            record.run_nonce,
            record.host_boot_id,
            record.owner_instance,
            record.status,
            record.reason,
            record.map_id,
            record.reference_generation,
            record.backend_boot,
            record.selection_token,
            record.anchor_digest,
            record.expected_grid_id,
            record.global_instance_permit,
            record.local_instance_permit,
        ):
            _contract_text_value(text)
        if record.acceptance_floor is not None:
            record.acceptance_floor.__post_init__()
    else:
        for value in (
            record.schema,
            record.authority_epoch,
            record.cycle,
            record.reference_revision,
            record.sample_steady_ns,
            record.scan_deadline_steady_ns,
            record.coverage_domain_epoch,
            record.expected_fixed_revision,
            record.cycle_started_steady_ns,
            record.cycle_completed_steady_ns,
            record.valid_until_steady_ns,
        ):
            _u64(value)
        for text in (
            record.run_nonce,
            record.host_boot_id,
            record.owner_instance,
            record.role,
            record.role_instance_permit,
            record.plugin_instance,
            record.status,
            record.reason,
            record.map_id,
            record.reference_generation,
            record.backend_boot,
            record.expected_grid_id,
            record.master_frame,
        ):
            _contract_text_value(text)
        for value in (
            record.global_all_hits_covered,
            record.local_in_window_hits_covered,
            record.transform_valid,
            record.cleanup_complete,
        ):
            _wire_bool(value)
        if record.key is not None:
            record.key.__post_init__()
        if record.master_geometry is not None:
            record.master_geometry.__post_init__()
        _wire_bounds(record.updated_bounds)
    if record.geometry is not None:
        record.geometry.__post_init__()
    if type(record.schema) is not int or record.schema != 1:
        raise ValueError("unsupported navigation contract")
    if not all((record.run_nonce, record.host_boot_id, record.owner_instance)):
        raise ValueError("missing contract identity")
    if isinstance(record, ReferenceAuthorization):
        if record.status not in ("bootstrap", "selected", "revoked"):
            raise ValueError("invalid authorization status")
        if record.status != "selected" and record.lease_until_steady_ns:
            raise ValueError("unselected authorization has lease")
    else:
        if record.role not in ("global", "local") or record.status not in (
            "ready",
            "pending",
            "invalid",
            "disabled",
            "retired",
        ):
            raise ValueError("invalid coverage status")
        if record.status == "ready" and (
            record.key is None
            or record.geometry is None
            or record.master_geometry is None
            or record.updated_bounds is None
            or not record.plugin_instance
            or not 0 < record.cycle_started_steady_ns <= record.cycle_completed_steady_ns
            or not record.cycle_completed_steady_ns < record.valid_until_steady_ns
            or record.valid_until_steady_ns
            > min(
                record.scan_deadline_steady_ns,
                record.sample_steady_ns + 500000000,
                record.cycle_started_steady_ns + 500000000,
            )
        ):
            raise ValueError("invalid completed coverage deadline")


@overload
def _contract_decode(row: object, record_type: type[ScanKey]) -> ScanKey: ...


@overload
def _contract_decode(row: object, record_type: type[CostmapGeometry]) -> CostmapGeometry: ...


@overload
def _contract_decode(
    row: object, record_type: type[ReferenceAuthorization]
) -> ReferenceAuthorization: ...


@overload
def _contract_decode(
    row: object, record_type: type[CurrentLayerCoverage]
) -> CurrentLayerCoverage: ...


def _contract_decode(
    row: object,
    record_type: type[ScanKey]
    | type[CostmapGeometry]
    | type[ReferenceAuthorization]
    | type[CurrentLayerCoverage],
) -> ScanKey | CostmapGeometry | ReferenceAuthorization | CurrentLayerCoverage:
    if record_type is ScanKey:
        return _contract_key(row)
    if record_type is CostmapGeometry:
        return _geometry(row)
    record = _authorization(row) if record_type is ReferenceAuthorization else _coverage(row)
    _validate_contract(record)
    return record


def _unique_contract_pairs(pairs: list[tuple[str, object]]) -> dict[str, object]:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate contract field")
        result[key] = value
    return result


def _contract_directory(path: Path) -> int:
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    info = os.fstat(fd)
    if info.st_uid != os.getuid() or info.st_mode & 0o077:
        os.close(fd)
        raise ValueError("untrusted navigation directory")
    return fd


RecordT = TypeVar("RecordT", ScanKey, CostmapGeometry, ReferenceAuthorization, CurrentLayerCoverage)
SlotRecordT = TypeVar("SlotRecordT", ReferenceAuthorization, CurrentLayerCoverage)


def read_contract_record(path: Path, record_type: type[RecordT]) -> RecordT | None:
    directory = _contract_directory(path.parent)
    try:
        try:
            fd = os.open(path.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory)
        except FileNotFoundError:
            return None
    finally:
        os.close(directory)
    with os.fdopen(fd, "rb") as stream:
        info = os.fstat(stream.fileno())
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid != os.getuid()
            or (info.st_mode & 0o077 or info.st_size > MAX_CONTRACT_BYTES)
        ):
            raise ValueError("untrusted navigation record")
        payload = stream.read(MAX_CONTRACT_BYTES + 1)
    if len(payload) > MAX_CONTRACT_BYTES:
        raise ValueError("navigation record exceeds 8KiB")
    return _contract_decode(
        json.loads(payload, object_pairs_hook=_unique_contract_pairs), record_type
    )


@overload
def _snapshot_contract(record: ReferenceAuthorization) -> ReferenceAuthorization: ...


@overload
def _snapshot_contract(record: CurrentLayerCoverage) -> CurrentLayerCoverage: ...


def _snapshot_contract(
    record: ReferenceAuthorization | CurrentLayerCoverage,
) -> ReferenceAuthorization | CurrentLayerCoverage:
    if isinstance(record, ReferenceAuthorization):
        return replace(record, source=_wire_source(record.source))
    return replace(record, updated_bounds=_wire_bounds(record.updated_bounds))


class ContractSlot(Generic[SlotRecordT]):
    """One writer plus one replaceable pending immutable record; no callback file I/O."""

    def __init__(self, path: Path, record_type: type[SlotRecordT]) -> None:
        self.path = path
        self.record_type: type[SlotRecordT] = record_type
        self._directory = _contract_directory(path.parent)
        self._condition = threading.Condition()
        self._pending: SlotRecordT | None = None
        self._offered_revision = -1
        self._closed = self._busy = False
        self.error: str | None = None
        self._thread = threading.Thread(target=self._run, name="navigation-authorization")
        self._thread.start()

    def offer(self, record: SlotRecordT) -> None:
        if type(record) is not self.record_type:
            raise ValueError("contract record type changed")
        _validate_contract(record)
        # Snapshot only the mutable source; no internal DTO/JSON validation roundtrip.
        row = _snapshot_contract(record)
        with self._condition:
            if not self._closed:
                if isinstance(row, ReferenceAuthorization):
                    if row.revision <= self._offered_revision:
                        return
                    self._offered_revision = row.revision
                self._pending = row
                self._condition.notify()

    def _run(self) -> None:
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending is not None or self._closed)
                if self._pending is None:
                    return
                record, self._pending, self._busy = self._pending, None, True
            temporary = self.path.name + ".tmp"
            try:
                payload = json.dumps(
                    asdict(record), allow_nan=False, separators=(",", ":")
                ).encode()
                if len(payload) > MAX_CONTRACT_BYTES:
                    raise ValueError("navigation encoding exceeds 8KiB")
                fd = os.open(
                    temporary,
                    os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW,
                    0o600,
                    dir_fd=self._directory,
                )
                with os.fdopen(fd, "wb") as stream:
                    os.fchmod(stream.fileno(), 0o600)
                    stream.write(payload)
                os.replace(
                    temporary,
                    self.path.name,
                    src_dir_fd=self._directory,
                    dst_dir_fd=self._directory,
                )
                self.error = None
            except (ValueError, OSError) as exc:
                self.error = str(exc)
            finally:
                with self._condition:
                    self._busy = False
                    self._condition.notify_all()

    def flush(self) -> None:
        with self._condition:
            self._condition.wait_for(lambda: self._pending is None and not self._busy)
        if self.error:
            raise OSError(self.error)

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self._thread.join()
        os.close(self._directory)
