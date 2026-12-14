"""Cloud-owned cache of shared snapshot payloads; never a vehicle state owner."""

import time
from collections.abc import Callable
from dataclasses import dataclass

from senior_contracts.snapshot import LocalObservations, ScanLayerPayload, scan_point_count
from senior_contracts.wire import SnapshotEnvelope, SnapshotPayload

_ScanScope = tuple[tuple[str, int, str], tuple[str, str]]


def _invalid_scan(layer: ScanLayerPayload) -> ScanLayerPayload:
    shown = layer.model_copy(deep=True)
    shown.valid, shown.remaining_s, shown.preview_count = False, 0.0, 0
    return shown


def snapshot_envelope(
    snapshot: SnapshotPayload,
    *,
    robot_id: str,
    session_id: str,
    connection_epoch: int,
    request_id: str,
    seq: int,
    expires_at: float,
    stale: bool = False,
    last_synced_at: float | None = None,
) -> SnapshotEnvelope:
    """Project the cloud copy using the original visibility and omission rules."""
    payload = snapshot.model_copy(deep=True)
    payload.stale = stale
    payload.last_synced_at = last_synced_at
    if stale:
        payload.route_progress = None
    if stale or not payload.connected:
        payload.local_observations = None
    if stale or not payload.connected or not payload.localized or payload.map_generation is None:
        payload.robot_pose = None
        payload.scan_points = []
        if payload.scan_layer is not None:
            payload.scan_layer = _invalid_scan(payload.scan_layer)
    if "navigation_ready" in snapshot.model_fields_set:
        payload.navigation_ready = snapshot.navigation_ready and snapshot.connected and not stale
    return SnapshotEnvelope(
        v=1,
        robot_id=robot_id,
        session_id=session_id,
        connection_epoch=connection_epoch,
        request_id=request_id,
        seq=seq,
        expires_at=expires_at,
        type="snapshot",
        payload=payload,
    )


@dataclass(frozen=True)
class CloudSnapshot:
    snapshot: SnapshotPayload
    last_synced_at: float
    stale: bool
    sequence: int = 0


@dataclass(frozen=True)
class _LocalDeadline:
    source: str
    sequence: int
    sampled_at: float
    deadline: float


class SnapshotCache:
    """Owned by the relay; offline and elapsed staleness never grant readiness."""

    def __init__(
        self,
        *,
        stale_after: float = 5.0,
        clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        if stale_after <= 0:
            raise ValueError("stale_after must be positive")
        self._stale_after = stale_after
        self._clock = clock
        self._monotonic = monotonic
        self._session_epoch: dict[str, int] = {}
        self._snapshot_sequence: dict[str, int] = {}
        self._scan_scope: dict[str, _ScanScope] = {}
        self._scan_sequence: dict[str, int] = {}
        self._scan_deadline: dict[str, float] = {}
        self._local_deadlines: dict[str, dict[str, _LocalDeadline]] = {}
        self._entries: dict[str, tuple[SnapshotPayload, float]] = {}
        self._offline: set[str] = set()

    def begin_session(self, robot_id: str, epoch: int) -> None:
        """Called only after the relay replaces its authenticated agent Connection."""
        self._session_epoch[robot_id] = epoch
        self._snapshot_sequence[robot_id] = 0
        self._scan_deadline[robot_id] = self._monotonic()
        self._local_deadlines[robot_id] = {}
        entry = self._entries.get(robot_id)
        if entry is not None:
            payload, synced = entry
            payload = payload.model_copy(deep=True)
            payload.scan_points = []
            payload.local_observations = None
            if payload.scan_layer is not None:
                payload.scan_layer = _invalid_scan(payload.scan_layer)
            self._entries[robot_id] = payload, synced

    def store(self, envelope: SnapshotEnvelope) -> CloudSnapshot | None:
        robot_id = envelope.robot_id
        payload = envelope.payload
        if robot_id not in self._session_epoch:
            self.begin_session(robot_id, envelope.connection_epoch)
        if envelope.connection_epoch != self._session_epoch[robot_id]:
            return self._view(robot_id)
        sequence = envelope.seq
        previous_sequence = self._snapshot_sequence[robot_id]
        if sequence > 2**53 - 1 or (previous_sequence > 0 and sequence <= previous_sequence):
            return self._view(robot_id)
        # //Compatible: seq0 is an unordered legacy scalar snapshot, never qualified Q.
        if sequence == 0 and (
            payload.scan_layer is not None or payload.local_observations is not None
        ):
            return self._view(robot_id)
        # //Compatible: the former vehicle projection rejected blank map identities.
        references = (payload.map_ref, None if payload.home is None else payload.home.map_ref)
        for reference in references:
            if reference is not None and not reference.map_id.strip():
                raise ValueError("invalid map reference")
        stored = payload.model_copy(deep=True)
        self._accept_scan(robot_id, stored)
        self._accept_local(robot_id, stored)
        self._snapshot_sequence[robot_id] = sequence
        self._entries[robot_id] = (stored, self._clock())
        self._offline.discard(robot_id)
        view = self._view(robot_id)
        assert view is not None
        return view

    def _accept_local(self, robot_id: str, payload: SnapshotPayload) -> None:
        now = self._monotonic()
        visible = payload.local_observations if payload.connected and not payload.stale else None
        records = self._local_deadlines[robot_id]
        if visible is None and not records:
            return
        accepted: dict[str, object] = {}
        for kind in ("odometry", "lidar"):
            sample = getattr(visible, kind, None)
            previous = records.get(kind)
            if sample is None:
                if previous is not None:
                    records[kind] = _LocalDeadline(
                        previous.source, previous.sequence, previous.sampled_at, now
                    )
                continue
            deadline = now + sample.remaining_s
            if previous is not None:
                if previous.source == sample.source_id and previous.sequence == sample.sequence:
                    if previous.sampled_at != sample.sampled_at:
                        continue
                    deadline = min(deadline, previous.deadline)
                elif sample.sampled_at <= previous.sampled_at or (
                    previous.source == sample.source_id and sample.sequence < previous.sequence
                ):
                    continue
            records[kind] = _LocalDeadline(
                sample.source_id, sample.sequence, sample.sampled_at, deadline
            )
            if deadline > now:
                accepted[kind] = sample
        payload.local_observations = (
            LocalObservations.model_validate(accepted) if accepted else None
        )

    def _accept_scan(self, robot_id: str, payload: SnapshotPayload) -> None:
        now = self._monotonic()
        layer = payload.scan_layer
        if layer is None:
            self._scan_deadline[robot_id] = now
            return
        ref = (layer.map_ref.map_id, layer.map_ref.reference_revision, layer.map_generation)
        source = (layer.backend_boot, layer.source_id)
        scope = (ref, source)
        previous = self._scan_scope.get(robot_id)
        rejected = False
        if previous == scope and layer.sequence < self._scan_sequence[robot_id]:
            rejected = True
        if payload.map_ref != layer.map_ref or payload.map_generation != layer.map_generation:
            rejected = True
        if rejected:
            payload.scan_points = []
            payload.scan_layer = _invalid_scan(layer)
            return
        deadline = now + layer.remaining_s if layer.valid else now
        if previous == scope and layer.sequence == self._scan_sequence[robot_id]:
            deadline = min(deadline, self._scan_deadline[robot_id])
        else:
            self._scan_scope[robot_id] = scope
            self._scan_sequence[robot_id] = layer.sequence
        if not payload.connected or not payload.localized or payload.stale:
            deadline = now
        self._scan_deadline[robot_id] = deadline

    def mark_offline(self, robot_id: str) -> None:
        self._offline.add(robot_id)
        self._scan_deadline[robot_id] = self._monotonic()
        records = self._local_deadlines.get(robot_id, {})
        now = self._monotonic()
        for kind, sample in records.items():
            records[kind] = _LocalDeadline(sample.source, sample.sequence, sample.sampled_at, now)

    def get(self, robot_id: str) -> CloudSnapshot | None:
        return self._view(robot_id)

    def _view(self, robot_id: str) -> CloudSnapshot | None:
        entry = self._entries.get(robot_id)
        if entry is None:
            return None
        snapshot, synced = entry
        stale = robot_id in self._offline or self._clock() - synced > self._stale_after
        shown = snapshot.model_copy(deep=True)
        shown.connected = snapshot.connected and not stale
        shown.local_observations = self._view_local(robot_id, shown)
        if stale:
            shown.robot_pose = None
            shown.scan_points = []
        layer = shown.scan_layer
        if layer is not None:
            remaining = max(
                0.0,
                min(layer.remaining_s, self._scan_deadline.get(robot_id, 0.0) - self._monotonic()),
            )
            valid = (
                layer.valid and not stale and shown.connected and shown.localized and remaining > 0
            )
            if not valid:
                shown.scan_points = []
            layer.remaining_s = remaining if valid else 0.0
            layer.valid = valid
            layer.preview_count = scan_point_count(shown.scan_points)
        if "navigation_ready" in snapshot.model_fields_set:
            shown.navigation_ready = snapshot.navigation_ready and not stale
        return CloudSnapshot(shown, synced, stale, self._snapshot_sequence.get(robot_id, 0))

    def _view_local(self, robot_id: str, payload: SnapshotPayload) -> LocalObservations | None:
        if not payload.connected or payload.local_observations is None:
            return None
        now = self._monotonic()
        records = self._local_deadlines[robot_id]
        current = {}
        for kind in ("odometry", "lidar"):
            sample = getattr(payload.local_observations, kind)
            if sample is not None:
                remaining = min(sample.remaining_s, records[kind].deadline - now)
                if remaining > 0:
                    current[kind] = sample.model_copy(update={"remaining_s": remaining})
        return LocalObservations.model_validate(current) if current else None
