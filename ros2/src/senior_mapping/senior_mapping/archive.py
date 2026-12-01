"""Portable SLAM map bundle. Tasks, secrets, and vehicle config stay out."""

import asyncio
import errno
import hashlib
import json
import math
import os
import stat
import tempfile
import zipfile
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path, PurePosixPath
from typing import IO, Protocol, runtime_checkable

from senior_mapping.references import AnchorPose, SlamSnapshot
from senior_mapping.store import MapReferenceStore
from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.values import MapRef, Pose2D

BUNDLE_FORMAT_VERSION = 2
BACKEND_VERSION = "slam_toolbox 2.6.10"
ROS_VERSION = "humble"
SLAM_VERSION = "2.6.10"
COORDINATE_CONVENTION = "right_handed_xy_yaw"
STABLE_LAYER = "occupancy/occupancy.json"
_MAX_MEMBERS = 1024
_READ_CHUNK = 65_536
MAX_BUNDLE_BYTES = 67_108_864


@dataclass(frozen=True)
class Georeference:
    status: str
    datum: str | None = None
    height_datum: str | None = None
    translation_m: tuple[float, float, float] | None = None
    rotation: tuple[float, float, float, float] | None = None
    heading_convention: str | None = None
    quality: str | None = None
    source: str | None = None


@dataclass(frozen=True)
class BundleWaypoint:
    waypoint_id: str
    kind: str
    pose: Pose2D
    map_ref: MapRef
    anchor_id: str
    source_robot_id: str


@dataclass(frozen=True)
class BundleManifest:
    format_version: int
    file_hashes: tuple[tuple[str, str], ...]
    backend_version: str
    map_ref: MapRef
    stable_layer: str
    anchors: tuple[AnchorPose, ...]
    georeference: Georeference
    waypoints: tuple[BundleWaypoint, ...]
    ros_version: str
    slam_version: str
    coordinate_convention: str
    last_pose_hint: Pose2D | None
    startup_pose: Pose2D | None
    source_robot_id: str
    tasks_included: bool
    sensor_summary: tuple[tuple[str, str], ...]


class PoseGraphSource(Protocol):
    def map_ref(self) -> MapRef: ...

    def last_pose_hint(self) -> Pose2D | None: ...

    def painted_cells(self) -> tuple[tuple[int, int], ...]: ...

    async def write(self, directory: Path) -> tuple[str, ...]: ...

    async def read(self, directory: Path) -> None: ...

    async def reset(self) -> None: ...


@runtime_checkable
class ConsistentCapture(Protocol):
    """Capture graph and callback snapshot while both belong to one frozen generation.

    The backend must fence graph changes and the anchor/occupancy ingestion path for
    the entire capture. A local no-change check alone is not proof of that fence.
    """

    async def capture_consistent(
        self, directory: Path, snapshot: Callable[[], SlamSnapshot]
    ) -> SlamSnapshot: ...


@runtime_checkable
class ConsistentSnapshotVerifier(Protocol):
    """Verify graph and snapshot have authoritative common-generation provenance.

    A checksum or MapRef supplied by a bundle is not proof. The backend must validate
    the actual graph anchor identities/poses and their binding to the snapshot.
    """

    async def verify_consistent(self, directory: Path, snapshot: SlamSnapshot) -> bool: ...


class MapArchive:
    def __init__(
        self,
        pose_graph: PoseGraphSource,
        *,
        source_robot_id: str,
        georeference: Georeference | None = None,
        home_waypoint_id: str | None = None,
        sensor_summary: tuple[tuple[str, str], ...] = (),
        max_uncompressed_bytes: int = MAX_BUNDLE_BYTES,
        capture_timeout_ms: float = 1000,
        verification_timeout_ms: float = 250,
    ) -> None:
        self._pose_graph = pose_graph
        self._source_robot_id = source_robot_id
        self._georeference = georeference
        self._home_waypoint_id = home_waypoint_id
        self._sensor_summary = sensor_summary
        self._max_uncompressed_bytes = max_uncompressed_bytes
        if not math.isfinite(capture_timeout_ms) or capture_timeout_ms <= 0:
            raise ValueError("map capture timeout must be finite and positive")
        self._capture_timeout_seconds = capture_timeout_ms / 1000
        if not math.isfinite(verification_timeout_ms) or verification_timeout_ms <= 0:
            raise ValueError("map verification timeout must be finite and positive")
        self._verification_timeout_seconds = verification_timeout_ms / 1000
        self._capture_work: asyncio.Task[tuple[SlamSnapshot, dict[str, bytes]]] | None = None

    async def export_bundle(
        self, store: MapReferenceStore, map_ref: MapRef, destination: Path
    ) -> BundleManifest:
        graph_ref = self._pose_graph.map_ref()
        if graph_ref != map_ref or store.map_ref != map_ref:
            raise DomainError(ErrorCode.CONFLICT, "pose graph and occupancy revisions differ")
        if destination.exists():
            raise DomainError(ErrorCode.CONFLICT, "bundle destination already exists")

        with tempfile.TemporaryDirectory() as raw:
            staging = Path(raw)
            snapshot, graph_files = await self._capture_snapshot(store, staging / "pose_graph")
            if snapshot.map_ref != map_ref:
                raise DomainError(ErrorCode.CONFLICT, "pose graph and occupancy revisions differ")
            return await self._write_captured(snapshot, graph_files, destination, staging)

    async def export_checkpoint(
        self, snapshot: SlamSnapshot, graph_directory: Path, destination: Path
    ) -> BundleManifest:
        """Export a pinned immutable cut after the original graph verifier checks it."""
        files = await self._verified_graph_files(graph_directory, snapshot)
        with tempfile.TemporaryDirectory() as raw:
            return await self._write_captured(snapshot, files, destination, Path(raw))

    async def _write_captured(
        self, snapshot: SlamSnapshot, files: dict[str, bytes], destination: Path, staging: Path
    ) -> BundleManifest:
        work = asyncio.create_task(
            asyncio.to_thread(self._export_captured, snapshot, files, destination, staging)
        )
        try:
            return await asyncio.shield(work)
        except asyncio.CancelledError:
            # Keep the immutable cut, staging tree and caller's checkpoint lease
            # alive until its single actual disk writer has settled.
            await work
            raise

    def _export_captured(
        self,
        snapshot: SlamSnapshot,
        graph_files: dict[str, bytes],
        destination: Path,
        staging: Path,
    ) -> BundleManifest:
        map_ref = snapshot.map_ref
        georeference = self._georeference or Georeference("unreferenced")
        waypoints = tuple(
            BundleWaypoint(
                item.waypoint.waypoint_id,
                "home" if item.waypoint.waypoint_id == self._home_waypoint_id else "waypoint",
                item.waypoint.pose,
                map_ref,
                item.waypoint.anchor_id,
                self._source_robot_id,
            )
            for item in snapshot.waypoint_bindings
        )
        layers = staging / "layers"
        occupancy = layers / "occupancy"
        snapshot.write(occupancy)
        waypoint_bytes = _dumps({"waypoints": [_waypoint_json(item) for item in waypoints]})
        (layers / "waypoints.json").write_bytes(waypoint_bytes)
        payloads = {f"pose_graph/{name}": data for name, data in graph_files.items()}
        remaining = self._max_uncompressed_bytes - sum(map(len, graph_files.values()))
        grid_budget = remaining - (occupancy / "occupancy.json").stat().st_size
        _write_grid(snapshot, layers / "grid", grid_budget - len(waypoint_bytes))
        payloads.update(_file_bytes(layers, remaining))
        digests = {name: hashlib.sha256(payload).hexdigest() for name, payload in payloads.items()}
        manifest = BundleManifest(
            BUNDLE_FORMAT_VERSION if snapshot.fixed is not None else 1,
            tuple(sorted(digests.items())),
            BACKEND_VERSION,
            map_ref,
            STABLE_LAYER,
            snapshot.anchors,
            georeference,
            waypoints,
            ROS_VERSION,
            SLAM_VERSION,
            COORDINATE_CONVENTION,
            self._pose_graph.last_pose_hint(),
            None,
            self._source_robot_id,
            False,
            self._sensor_summary,
        )
        files = dict(payloads)
        files["manifest.json"] = _dumps(_manifest_json(manifest))
        if len(files) > _MAX_MEMBERS or sum(map(len, files.values())) > (
            self._max_uncompressed_bytes
        ):
            raise DomainError(ErrorCode.VALIDATION, "bundle exceeds the size limit")
        _write_zip(destination, files)
        return manifest

    async def capture_snapshot(
        self, store: MapReferenceStore, directory: Path, *, review_required: bool | None = None
    ) -> SlamSnapshot:
        snapshot, _ = await self._capture_snapshot(
            store, directory, review_required=review_required
        )
        return snapshot

    async def _capture_snapshot(
        self, store: MapReferenceStore, directory: Path, *, review_required: bool | None = None
    ) -> tuple[SlamSnapshot, dict[str, bytes]]:
        capture = getattr(self._pose_graph, "capture_consistent", None)
        if not callable(capture) or not isinstance(self._pose_graph, ConsistentCapture):
            raise DomainError(ErrorCode.UNAVAILABLE, "consistent map capture is unavailable")
        if self._capture_work is not None:
            raise DomainError(ErrorCode.CONFLICT, "prior map capture has not settled")
        expected_ref = store.map_ref
        start_sequence = store.change_sequence
        snapshots: list[SlamSnapshot] = []
        capture_open = True

        def snapshot() -> SlamSnapshot:
            if not capture_open:
                raise DomainError(ErrorCode.OPERATION_UNKNOWN, "map capture window is closed")
            if snapshots:
                raise DomainError(ErrorCode.OPERATION_UNKNOWN, "map capture callback repeated")
            captured = store.snapshot(Path("pose_graph"), self._pose_graph.painted_cells())
            if review_required is not None:
                captured = replace(captured, review_required=review_required)
            snapshots.append(captured)
            return captured

        backend = self._pose_graph

        async def capture_and_verify() -> tuple[SlamSnapshot, dict[str, bytes]]:
            captured = await backend.capture_consistent(directory, snapshot)
            if not capture_open:
                raise DomainError(ErrorCode.OPERATION_UNKNOWN, "map capture window is closed")
            if (
                len(snapshots) != 1
                or captured is not snapshots[0]
                or captured.map_ref != expected_ref
                or store.change_sequence != start_sequence
            ):
                raise DomainError(ErrorCode.OPERATION_UNKNOWN, "map changed during capture")
            return captured, await self._verified_graph_files(directory, captured)

        with store.freeze_for_capture():
            task = asyncio.create_task(capture_and_verify())
            self._capture_work = task
            task.add_done_callback(self._finish_capture)
            try:
                done, _ = await asyncio.wait({task}, timeout=self._capture_timeout_seconds)
                if not done:
                    raise DomainError(ErrorCode.OPERATION_UNKNOWN, "map capture timed out")
                return task.result()
            finally:
                capture_open = False
                if not task.done():
                    task.cancel()

    def _finish_capture(self, task: asyncio.Task[tuple[SlamSnapshot, dict[str, bytes]]]) -> None:
        if self._capture_work is task:
            self._capture_work = None
        if not task.cancelled():
            task.exception()

    async def verify_snapshot(self, directory: Path, snapshot: SlamSnapshot) -> None:
        await self._verified_graph_files(directory, snapshot)

    async def _verified_graph_files(
        self, directory: Path, snapshot: SlamSnapshot
    ) -> dict[str, bytes]:
        if not callable(getattr(self._pose_graph, "verify_consistent", None)) or not isinstance(
            self._pose_graph, ConsistentSnapshotVerifier
        ):
            raise DomainError(ErrorCode.UNAVAILABLE, "map snapshot verification is unavailable")
        original = await asyncio.to_thread(_file_bytes, directory, self._max_uncompressed_bytes)
        verifier = self._pose_graph
        try:
            verified = await asyncio.wait_for(
                verifier.verify_consistent(directory, snapshot),
                timeout=self._verification_timeout_seconds,
            )
        except asyncio.TimeoutError as exc:  # //Compatible: Python 3.10 timeout type.
            raise DomainError(
                ErrorCode.OPERATION_UNKNOWN, "map snapshot verification timed out"
            ) from exc
        current = await asyncio.to_thread(_file_bytes, directory, self._max_uncompressed_bytes)
        if verified is not True or original != current:
            raise DomainError(ErrorCode.OPERATION_UNKNOWN, "map snapshot generation is unconfirmed")
        return original

    async def write_pose_graph(self, directory: Path) -> tuple[str, ...]:
        return await self._pose_graph.write(directory)

    async def read_pose_graph(self, directory: Path) -> None:
        await self._pose_graph.read(directory)

    async def reset_pose_graph(self) -> None:
        await self._pose_graph.reset()

    async def validate_and_extract(self, path: Path, directory: Path) -> BundleManifest:
        manifest, files = self.inspect_bundle(path, max_bytes=self._max_uncompressed_bytes)
        _materialize(directory, files)
        return manifest

    @staticmethod
    def inspect_bundle(
        path: Path | IO[bytes], *, max_bytes: int = MAX_BUNDLE_BYTES
    ) -> tuple[BundleManifest, dict[str, bytes]]:
        """Validate archive structure, bounds and checksums without loading the pose graph."""
        try:
            archive = zipfile.ZipFile(path)
        except zipfile.BadZipFile as exc:
            raise DomainError(ErrorCode.VALIDATION, "bundle is not a zip archive") from exc
        with archive:
            files = MapArchive._read_bounded_members(archive, max_bytes)
        manifest_bytes = files.get("manifest.json")
        if manifest_bytes is None:
            raise DomainError(ErrorCode.VALIDATION, "bundle manifest is missing")
        try:
            manifest_body = _object(json.loads(manifest_bytes))
        except json.JSONDecodeError as exc:
            raise DomainError(ErrorCode.VALIDATION, "bundle manifest is not json") from exc
        declared = _hash_map(manifest_body.get("file_hashes"))
        actual = {
            name: hashlib.sha256(payload).hexdigest()
            for name, payload in files.items()
            if name != "manifest.json"
        }
        if declared != actual:
            raise DomainError(ErrorCode.VALIDATION, "bundle file hash mismatch")
        _check_content_hash(manifest_body)
        if files.get(STABLE_LAYER) is None:
            raise DomainError(ErrorCode.VALIDATION, "stable occupancy layer is missing")
        if not any(name.startswith("pose_graph/") and not name.endswith("/") for name in files):
            raise DomainError(ErrorCode.VALIDATION, "pose graph is missing")
        if "grid/map.yaml" not in files or "grid/map.pgm" not in files:
            raise DomainError(ErrorCode.VALIDATION, "grid map is missing")
        waypoint_bytes = files.get("waypoints.json")
        if waypoint_bytes is None:
            raise DomainError(ErrorCode.VALIDATION, "waypoints are missing")
        try:
            waypoint_body = _object(json.loads(waypoint_bytes))
        except json.JSONDecodeError as exc:
            raise DomainError(ErrorCode.VALIDATION, "waypoints are not json") from exc
        hashed_waypoints = _waypoint_list({"waypoints": manifest_body.get("waypoints")})
        loaded_waypoints = _waypoint_list(waypoint_body)
        if hashed_waypoints != loaded_waypoints:
            raise DomainError(ErrorCode.VALIDATION, "waypoints do not match the manifest")
        manifest = _manifest_from_json(manifest_body, hashed_waypoints)
        from senior_mapping.references import load_snapshot

        try:
            snapshot = load_snapshot(files[STABLE_LAYER])
            if (
                snapshot.map_ref != manifest.map_ref
                or snapshot.anchors != manifest.anchors
                or (snapshot.fixed is not None) != (manifest.format_version == 2)
            ):
                raise ValueError("bundle mixes layer versions/identities")
        except (ValueError, TypeError) as exc:
            raise DomainError(ErrorCode.VALIDATION, "bundle authoritative cut is invalid") from exc
        if manifest.tasks_included:
            raise DomainError(ErrorCode.VALIDATION, "tasks are not part of a map bundle")
        for waypoint in manifest.waypoints:
            if waypoint.map_ref != manifest.map_ref:
                raise DomainError(
                    ErrorCode.VALIDATION, "waypoint map does not match the bundle map"
                )
            if waypoint.source_robot_id != manifest.source_robot_id:
                raise DomainError(
                    ErrorCode.VALIDATION, "waypoint source does not match the bundle source"
                )
        return manifest, files

    def _read_members(self, archive: zipfile.ZipFile) -> dict[str, bytes]:
        return self._read_bounded_members(archive, self._max_uncompressed_bytes)

    @staticmethod
    def _read_bounded_members(archive: zipfile.ZipFile, max_bytes: int) -> dict[str, bytes]:
        infos = archive.infolist()
        if len(infos) > _MAX_MEMBERS:
            raise DomainError(ErrorCode.VALIDATION, "bundle has too many members")
        declared = 0
        names: set[str] = set()
        for info in infos:
            _reject_member(info.filename, info)
            if info.is_dir() and info.file_size:
                raise DomainError(ErrorCode.VALIDATION, "bundle directory contains data")
            normalized = PurePosixPath(info.filename).as_posix()
            if normalized in names:
                raise DomainError(ErrorCode.VALIDATION, "bundle path is duplicated")
            names.add(normalized)
            declared += info.file_size
            if info.file_size > max_bytes or declared > max_bytes:
                raise DomainError(ErrorCode.VALIDATION, "bundle exceeds the size limit")

        files: dict[str, bytes] = {}
        total = 0
        try:
            for info in infos:
                if info.is_dir():
                    continue
                parts: list[bytes] = []
                with archive.open(info) as member:
                    while True:
                        chunk = member.read(min(_READ_CHUNK, max_bytes - total + 1))
                        if not chunk:
                            break
                        total += len(chunk)
                        if total > max_bytes:
                            raise DomainError(ErrorCode.VALIDATION, "bundle exceeds the size limit")
                        parts.append(chunk)
                files[info.filename] = b"".join(parts)
        except (zipfile.BadZipFile, EOFError, RuntimeError) as exc:
            raise DomainError(ErrorCode.VALIDATION, "bundle member is unreadable") from exc
        return files


def _reject_member(name: str, info: zipfile.ZipInfo) -> None:
    mode = (info.external_attr >> 16) & 0xFFFF
    if not name or "\x00" in name or "\\" in name or stat.S_ISLNK(mode):
        raise DomainError(ErrorCode.VALIDATION, "bundle member is not a regular file")
    relative = PurePosixPath(name)
    if relative.is_absolute() or ".." in relative.parts or relative == PurePosixPath("."):
        raise DomainError(ErrorCode.VALIDATION, "bundle path escapes the archive")
    canonical = relative.as_posix() + ("/" if name.endswith("/") else "")
    if name != canonical:
        raise DomainError(ErrorCode.VALIDATION, "bundle path is not canonical")


def _file_bytes(root: Path, limit: int) -> dict[str, bytes]:
    files: dict[str, bytes] = {}
    remaining = limit
    if root.is_symlink():
        raise DomainError(ErrorCode.VALIDATION, "bundle tree cannot be a symlink")
    for path in root.rglob("*"):
        try:
            entry = path.lstat()
        except (FileNotFoundError, NotADirectoryError) as exc:
            raise DomainError(ErrorCode.OPERATION_UNKNOWN, "bundle member changed") from exc
        mode = entry.st_mode
        if stat.S_ISDIR(mode):
            continue
        if not stat.S_ISREG(mode):
            raise DomainError(ErrorCode.VALIDATION, "bundle member is not a regular file")
        if len(files) >= _MAX_MEMBERS:
            raise DomainError(ErrorCode.VALIDATION, "bundle has too many members")
        try:
            fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        except OSError as exc:
            if exc.errno in (errno.ENOENT, errno.ENOTDIR, errno.ELOOP):
                raise DomainError(ErrorCode.OPERATION_UNKNOWN, "bundle member changed") from exc
            raise
        with os.fdopen(fd, "rb") as stream:
            opened = os.fstat(stream.fileno())
            if not stat.S_ISREG(opened.st_mode) or not os.path.samestat(entry, opened):
                raise DomainError(ErrorCode.OPERATION_UNKNOWN, "bundle member changed")
            payload = stream.read(remaining + 1)
        if len(payload) > remaining:
            raise DomainError(ErrorCode.VALIDATION, "bundle exceeds the size limit")
        remaining -= len(payload)
        files[path.relative_to(root).as_posix()] = payload
    return files


def _write_zip(destination: Path, files: dict[str, bytes]) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as raw:
        partial = Path(raw) / "bundle.zip"
        with partial.open("wb") as stream:
            with zipfile.ZipFile(stream, "w") as bundle:
                for name in sorted(files):
                    bundle.writestr(name, files[name])
            stream.flush()
            os.fsync(stream.fileno())
        try:
            os.link(partial, destination)
        except FileExistsError as exc:
            raise DomainError(ErrorCode.CONFLICT, "bundle destination already exists") from exc
        fd = os.open(destination.parent, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def _materialize(directory: Path, files: dict[str, bytes]) -> None:
    root = directory.resolve()
    for name, payload in files.items():
        target = directory.joinpath(*PurePosixPath(name).parts)
        resolved = target.resolve()
        if resolved != root and root not in resolved.parents:
            raise DomainError(ErrorCode.VALIDATION, "bundle path escapes the archive")
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(payload)


def _dumps(body: object) -> bytes:
    return json.dumps(body).encode("utf-8")


def _waypoint_json(waypoint: BundleWaypoint) -> dict[str, object]:
    return {
        "waypoint_id": waypoint.waypoint_id,
        "kind": waypoint.kind,
        "x": waypoint.pose.x,
        "y": waypoint.pose.y,
        "yaw": waypoint.pose.yaw,
        "map_id": waypoint.map_ref.map_id,
        "reference_revision": waypoint.map_ref.reference_revision,
        "anchor_id": waypoint.anchor_id,
        "source_robot_id": waypoint.source_robot_id,
    }


def _geo_json(geo: Georeference) -> dict[str, object]:
    if geo.status == "unreferenced":
        return {"status": "unreferenced"}
    body: dict[str, object] = {"status": geo.status}
    if geo.datum is not None:
        body["datum"] = geo.datum
    if geo.height_datum is not None:
        body["height_datum"] = geo.height_datum
    if geo.translation_m is not None:
        body["translation_m"] = list(geo.translation_m)
    if geo.rotation is not None:
        body["rotation"] = list(geo.rotation)
    if geo.heading_convention is not None:
        body["heading_convention"] = geo.heading_convention
    if geo.quality is not None:
        body["quality"] = geo.quality
    if geo.source is not None:
        body["source"] = geo.source
    return body


def _anchor_json(anchor: AnchorPose) -> dict[str, object]:
    pose = anchor.pose
    return {
        "anchor_id": anchor.anchor_id,
        "available": anchor.available and pose is not None,
        "x": None if pose is None else pose.x,
        "y": None if pose is None else pose.y,
        "yaw": None if pose is None else pose.yaw,
    }


def _pose_json(pose: Pose2D | None) -> dict[str, float] | None:
    if pose is None:
        return None
    return {"x": pose.x, "y": pose.y, "yaw": pose.yaw}


def _manifest_json(manifest: BundleManifest) -> dict[str, object]:
    body: dict[str, object] = {
        "format_version": manifest.format_version,
        "backend_version": manifest.backend_version,
        "map_ref": {
            "map_id": manifest.map_ref.map_id,
            "reference_revision": manifest.map_ref.reference_revision,
        },
        "stable_layer": manifest.stable_layer,
        "anchors": [_anchor_json(anchor) for anchor in manifest.anchors],
        "georeference": _geo_json(manifest.georeference),
        "waypoints": [_waypoint_json(item) for item in manifest.waypoints],
        "ros_version": manifest.ros_version,
        "slam_version": manifest.slam_version,
        "coordinate_convention": manifest.coordinate_convention,
        "last_pose_hint": _pose_json(manifest.last_pose_hint),
        "startup_pose": _pose_json(manifest.startup_pose),
        "source_robot_id": manifest.source_robot_id,
        "tasks_included": manifest.tasks_included,
        "sensor_summary": [list(item) for item in manifest.sensor_summary],
    }
    body["content_hash"] = hashlib.sha256(_canonical(body)).hexdigest()
    body["file_hashes"] = dict(manifest.file_hashes)
    return body


def _check_content_hash(body: dict[str, object]) -> None:
    declared = body.get("content_hash")
    if not isinstance(declared, str) or not declared:
        raise DomainError(ErrorCode.VALIDATION, "manifest behavior checksum is missing")
    covered = {
        key: value for key, value in body.items() if key not in {"content_hash", "file_hashes"}
    }
    actual = hashlib.sha256(_canonical(covered)).hexdigest()
    if actual != declared:
        raise DomainError(ErrorCode.VALIDATION, "manifest behavior checksum mismatch")


def _canonical(body: dict[str, object]) -> bytes:
    return json.dumps(body, sort_keys=True, separators=(",", ":")).encode("utf-8")


def _write_grid(snapshot: SlamSnapshot, directory: Path, byte_budget: int) -> None:
    width = snapshot.grid.width
    height = snapshot.grid.height
    cell = snapshot.cell_size_m
    if type(width) is not int or type(height) is not int or width < 0 or height < 0:
        raise DomainError(ErrorCode.VALIDATION, "grid dimensions are invalid")
    if cell <= 0.0 or not math.isfinite(cell):
        raise DomainError(ErrorCode.VALIDATION, "grid cell size is invalid")
    pixel_count = width * height
    if pixel_count > byte_budget:
        raise DomainError(ErrorCode.VALIDATION, "grid exceeds the remaining bundle size limit")
    header = f"P5\n{width} {height}\n255\n".encode()
    origin = f"[{snapshot.grid.origin_x}, {snapshot.grid.origin_y}, 0.0]"
    yaml_bytes = (
        "image: map.pgm\n"
        f"resolution: {cell}\n"
        f"origin: {origin}\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
    ).encode()
    if pixel_count + len(header) + len(yaml_bytes) > byte_budget:
        raise DomainError(ErrorCode.VALIDATION, "grid exceeds the remaining bundle size limit")

    origin_x = math.floor(snapshot.grid.origin_x / cell)
    origin_y = math.floor(snapshot.grid.origin_y / cell)
    occupied: set[tuple[int, int]] = set()
    for evidence in snapshot.occupancy.cells:
        px = evidence.cell[0] - origin_x
        py = evidence.cell[1] - origin_y
        if 0 <= px < width and 0 <= py < height:
            occupied.add((px, py))
    if snapshot.fixed is not None:
        authoritative = snapshot.fixed.grid
        if (
            authoritative.width,
            authoritative.height,
            authoritative.resolution,
            authoritative.origin.x,
            authoritative.origin.y,
        ) != (width, height, cell, snapshot.grid.origin_x, snapshot.grid.origin_y):
            raise DomainError(ErrorCode.CONFLICT, "export geometry differs from fixed cut")
    pixels = bytearray()
    if pixel_count:
        for row in range(height):
            py = height - 1 - row
            for x in range(width):
                if snapshot.fixed is None:
                    pixels.append(0 if (x, py) in occupied else 205)
                else:
                    pixels.append(
                        {100: 0, 0: 254, 255: 205}[snapshot.fixed.grid.cells[py * width + x]]
                    )
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / "map.pgm").open("wb") as stream:
        stream.write(header)
        stream.write(pixels)
    (directory / "map.yaml").write_bytes(yaml_bytes)


def _manifest_from_json(
    body: dict[str, object], waypoints: tuple[BundleWaypoint, ...]
) -> BundleManifest:
    if _whole(body.get("format_version")) not in (1, BUNDLE_FORMAT_VERSION):
        raise DomainError(ErrorCode.VALIDATION, "unsupported bundle format")
    if body.get("tasks_included") is not False:
        raise DomainError(ErrorCode.VALIDATION, "tasks are not part of a map bundle")
    stable_layer = _text(body.get("stable_layer"))
    if stable_layer != STABLE_LAYER:
        raise DomainError(ErrorCode.VALIDATION, "unsupported stable layer")
    startup = body.get("startup_pose")
    return BundleManifest(
        _whole(body.get("format_version")),
        tuple(sorted(_hash_map(body.get("file_hashes")).items())),
        _text(body.get("backend_version")),
        _map_ref(_object(body.get("map_ref"))),
        stable_layer,
        tuple(_anchor(item) for item in _list(body.get("anchors"))),
        _georeference(body.get("georeference")),
        waypoints,
        _text(body.get("ros_version")),
        _text(body.get("slam_version")),
        _text(body.get("coordinate_convention")),
        None if body.get("last_pose_hint") is None else _pose(_object(body.get("last_pose_hint"))),
        None if startup is None else _pose(_object(startup)),
        _text(body.get("source_robot_id")),
        False,
        _sensor_summary(body.get("sensor_summary")),
    )


def _waypoint_list(body: dict[str, object]) -> tuple[BundleWaypoint, ...]:
    return tuple(_waypoint(item) for item in _list(body.get("waypoints")))


def _waypoint(value: object) -> BundleWaypoint:
    body = _object(value)
    return BundleWaypoint(
        _text(body.get("waypoint_id")),
        _text(body.get("kind")),
        Pose2D(_real(body.get("x")), _real(body.get("y")), _real(body.get("yaw"))),
        MapRef(_text(body.get("map_id")), _whole(body.get("reference_revision"))),
        _text(body.get("anchor_id")),
        _text(body.get("source_robot_id")),
    )


def _georeference(value: object) -> Georeference:
    body = _object(value)
    status = _text(body.get("status"))
    if status == "unreferenced":
        return Georeference("unreferenced")
    return Georeference(
        status,
        None if body.get("datum") is None else _text(body.get("datum")),
        None if body.get("height_datum") is None else _text(body.get("height_datum")),
        None if body.get("translation_m") is None else _triple(body.get("translation_m")),
        None if body.get("rotation") is None else _quad(body.get("rotation")),
        None if body.get("heading_convention") is None else _text(body.get("heading_convention")),
        None if body.get("quality") is None else _text(body.get("quality")),
        None if body.get("source") is None else _text(body.get("source")),
    )


def _anchor(value: object) -> AnchorPose:
    body = _object(value)
    available = body.get("available") is True
    if body.get("x") is None or body.get("y") is None or body.get("yaw") is None:
        return AnchorPose(_text(body.get("anchor_id")), None, False)
    return AnchorPose(
        _text(body.get("anchor_id")),
        Pose2D(_real(body.get("x")), _real(body.get("y")), _real(body.get("yaw"))),
        available,
    )


def _hash_map(value: object) -> dict[str, str]:
    body = _object(value)
    hashes: dict[str, str] = {}
    for name, digest in body.items():
        if not isinstance(digest, str) or not digest:
            raise DomainError(ErrorCode.VALIDATION, "file hash is missing")
        hashes[name] = digest
    return hashes


def _sensor_summary(value: object) -> tuple[tuple[str, str], ...]:
    rows: list[tuple[str, str]] = []
    for item in _list(value):
        pair = _list(item)
        if len(pair) != 2:
            raise DomainError(ErrorCode.VALIDATION, "sensor summary entry is invalid")
        rows.append((_text(pair[0]), _text(pair[1])))
    return tuple(rows)


def _map_ref(body: dict[str, object]) -> MapRef:
    return MapRef(_text(body.get("map_id")), _whole(body.get("reference_revision")))


def _pose(body: dict[str, object]) -> Pose2D:
    return Pose2D(_real(body.get("x")), _real(body.get("y")), _real(body.get("yaw")))


def _triple(value: object) -> tuple[float, float, float]:
    items = _list(value)
    if len(items) != 3:
        raise DomainError(ErrorCode.VALIDATION, "expected three georeference values")
    return (_real(items[0]), _real(items[1]), _real(items[2]))


def _quad(value: object) -> tuple[float, float, float, float]:
    items = _list(value)
    if len(items) != 4:
        raise DomainError(ErrorCode.VALIDATION, "expected four georeference values")
    return (_real(items[0]), _real(items[1]), _real(items[2]), _real(items[3]))


def _object(value: object) -> dict[str, object]:
    if not isinstance(value, dict):
        raise DomainError(ErrorCode.VALIDATION, "expected object")
    body: dict[str, object] = {}
    for key, item in value.items():
        if not isinstance(key, str):
            raise DomainError(ErrorCode.VALIDATION, "expected string key")
        body[key] = item
    return body


def _list(value: object) -> tuple[object, ...]:
    if not isinstance(value, list):
        raise DomainError(ErrorCode.VALIDATION, "expected list")
    return tuple(value)


def _text(value: object) -> str:
    if not isinstance(value, str) or not value.strip():
        raise DomainError(ErrorCode.VALIDATION, "expected text")
    return value


def _whole(value: object) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise DomainError(ErrorCode.VALIDATION, "expected integer")
    return value


def _real(value: object) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise DomainError(ErrorCode.VALIDATION, "expected number")
    return float(value)
