"""Live sockets: bounded outboxes, agent epochs, and command forwarding."""

import asyncio
import json
import logging
import secrets
import time
from collections.abc import Awaitable, Callable
from dataclasses import dataclass, field
from typing import Literal

from fastapi import WebSocket
from pydantic import ValidationError
from senior_contracts.errors import ErrorCode
from senior_contracts.imu_calibration import (
    ImuCalibrationStartEnvelope,
    ImuCalibrationStatusEnvelope,
)
from senior_contracts.raster_binary import MAGIC, decode_batch
from senior_contracts.responses import Failure
from senior_contracts.responses import TypedResponseEnvelope as ResponseEnvelope
from senior_contracts.settings import SettingsApplyRequest as SettingsApplyEnvelope
from senior_contracts.transport import ControlConnection, HeartbeatReply
from senior_contracts.wire import (
    DEVICE_REVOKED_CLOSE_CODE,
    HEARTBEAT_WINDOW_SECONDS,
    WORKSPACE_REQUEST_TYPES,
    EmptyPayload,
    Envelope,
    HeartbeatRequest,
    LearningStartEnvelope,
    LearningStatusEnvelope,
    ManualIntentEnvelope,
    MapCatalogEnvelope,
    ModuleRestartEnvelope,
    ModuleRestartStatusEnvelope,
    ModuleStatusEnvelope,
    SettingsGetEnvelope,
    SettingsResultEnvelope,
    SimpleEnvelope,
    SnapshotEnvelope,
    VideoCandidateEnvelope,
    VideoCloseEnvelope,
    VideoEnvelope,
    VideoSdpEnvelope,
    WorkspaceReadRequest,
    serialize_envelope,
    validate_frame,
)
from senior_contracts.workspace import MapManifestRequest, MapTileRequest, RasterReadOwner

from cloud.limits import CloudLimits
from cloud.ports import DequeFactory, FrameQueue
from cloud.snapshots import SnapshotCache, snapshot_envelope

logger = logging.getLogger("cloud.runtime_relay")

SAFETY_TYPES = frozenset({"drive.stop", "safety.estop"})
AUTHORITY_TYPES = frozenset({"control.acquire", "control.release"})
VIDEO = "video"
VIDEO_CLOSE = "video.close"
SNAPSHOT = "snapshot"
CONNECTION = "control.connection"
WORKSPACE = "workspace"
WORKSPACE_REPLY_SECONDS = 5.0
# Five default backoffs (31s), five failed handshakes (up to 25s) and heartbeat margin.
RECONNECT_GRACE_SECONDS = 60.0
SNAPSHOT_TTL_SECONDS = 60.0
VIDEO_CLOSE_TTL_SECONDS = 300.0
PROTECTED_TYPES = SAFETY_TYPES | AUTHORITY_TYPES | {VIDEO_CLOSE, CONNECTION}

CLOSE_NORMAL = 1000
CLOSE_POLICY = 1008
CLOSE_BAD_FRAME = 1007
CLOSE_TOO_BIG = 1009
CLOSE_OVERLOAD = 1013
CLOSE_SUPERSEDED = 4000


class Outbox:
    """Bounded frame queue. Manual intent frames coalesce; safety frames evict others.

    Video signaling has its own kind. It never replaces a manual intent, it is the first thing
    a full queue gives up for any other frame, and it is refused rather than evicting one.
    A pushed snapshot replaces any snapshot still queued: only the newest cache state matters.
    A video close is the exception: it evicts video and survives both a stop and a socket close,
    because it is what makes the vehicle stop sending pictures.
    """

    def __init__(
        self,
        limit: int,
        *,
        on_discard: Callable[[str, bytes], None] | None = None,
        diagnostic_name: str = "cloud.transport_outbox",
        deque_factory: DequeFactory,
    ) -> None:
        self._limit = limit
        self._on_discard = on_discard
        self._items: FrameQueue = deque_factory(diagnostic_name, limit)
        self._event = asyncio.Event()
        self._close_code: int | None = None

    @property
    def pending(self) -> int:
        return len(self._items)

    @property
    def closed(self) -> bool:
        return self._close_code is not None

    def put(self, frame: bytes, kind: str, *, stop: SimpleEnvelope | None = None) -> bool:
        """Queue a frame; False means the caller must report overload."""
        if self._close_code is not None:
            return False
        if stop is not None:
            self._discard_stopped_intent(stop)
        elif kind in SAFETY_TYPES or kind in AUTHORITY_TYPES:
            self.discard_intent()
        if kind in ("drive.intent", SNAPSHOT, CONNECTION):
            self._discard_matching(lambda queued: queued == kind, overwritten=True)
        if len(self._items) >= self._limit and not self._evict(kind):
            self._items.reject()
            return False
        if kind in SAFETY_TYPES:
            # Give safety frames priority without reversing their command sequence.
            index = next(
                (
                    index
                    for index, (queued, _) in enumerate(self._items)
                    if queued not in SAFETY_TYPES
                ),
                len(self._items),
            )
            self._items.insert(index, (kind, frame))
        elif kind == WORKSPACE:
            self._items.append((kind, frame))
        else:
            index = next(
                (index for index, (queued, _) in enumerate(self._items) if queued == WORKSPACE),
                len(self._items),
            )
            self._items.insert(index, (kind, frame))
        self._event.set()
        return True

    def _queued_video(self, session_id: str, epoch: int) -> list[int]:
        indices = []
        for index, (kind, raw) in enumerate(self._items):
            if kind == VIDEO:
                frame = json.loads(raw)
                if frame["session_id"] == session_id and frame["connection_epoch"] == epoch:
                    indices.append(index)
        return indices

    def discard_video(self, session_id: str, epoch: int) -> None:
        for index in reversed(self._queued_video(session_id, epoch)):
            self._drop(index, overwritten=True)

    def replace_video(self, session_id: str, epoch: int, retirement: bytes, offer: bytes) -> bool:
        """Admit the ordered pair without evicting control work or partially retiring a route."""
        obsolete = self._queued_video(session_id, epoch)
        if self.closed or self.pending - len(obsolete) + 2 > self._limit:
            return False
        for index in reversed(obsolete):
            self._drop(index, overwritten=True)
        self.put(retirement, VIDEO_CLOSE)
        self.put(offer, VIDEO)
        return True

    def _discard_stopped_intent(self, stop: SimpleEnvelope) -> None:
        for index, (kind, raw) in enumerate(self._items):
            if kind != "drive.intent":
                continue
            intent = json.loads(raw)
            if (
                intent["session_id"] == stop.session_id
                and intent["connection_epoch"] == stop.connection_epoch
                and intent.get("controller_generation") == stop.controller_generation
                and intent["payload"]["authority_id"] == stop.payload.authority_id
                and intent["payload"]["gesture"] <= stop.payload.gesture
            ):
                self._drop(index)
            return

    def discard_intent(self) -> bytes | None:
        for index, (kind, frame) in enumerate(self._items):
            if kind in {"drive.intent"}:
                self._drop(index)
                return frame
        return None

    def _drop(self, index: int, *, overwritten: bool = False) -> None:
        kind, frame = self._items[index]
        self._items.discard_index(index, overwritten=overwritten)
        if self._on_discard is not None:
            self._on_discard(kind, frame)

    def _discard_matching(
        self, matches: Callable[[str], bool], *, overwritten: bool = False
    ) -> None:
        for index in range(len(self._items) - 1, -1, -1):
            if matches(self._items[index][0]):
                self._drop(index, overwritten=overwritten)

    def _evict(self, incoming: str) -> bool:
        if incoming in {VIDEO, WORKSPACE}:
            return False
        for index, (kind, _) in enumerate(self._items):
            if kind == WORKSPACE:
                self._drop(index)
                return True
        for index, (kind, _) in enumerate(self._items):
            if kind == VIDEO:
                self._drop(index)
                return True
        for index, (kind, _) in enumerate(self._items):
            if kind in {"drive.intent"}:
                self._drop(index)
                return True
        if incoming in PROTECTED_TYPES:
            for index, (kind, _) in enumerate(self._items):
                if kind not in PROTECTED_TYPES:
                    self._drop(index)
                    return True
        return False

    def close(self, code: int) -> None:
        if self._close_code is None:
            self._close_code = code
            self._discard_matching(lambda kind: kind != VIDEO_CLOSE)
            self._event.set()

    async def get(self) -> bytes | int:
        """Next frame, or the close code once the outbox is closed and drained."""
        while True:
            if self._items:
                return self._items.popleft()[1]
            if self._close_code is not None:
                return self._close_code
            self._event.clear()
            await self._event.wait()


@dataclass(eq=False)
class Connection:
    role: Literal["agent", "control"]
    robot_id: str
    outbox: Outbox
    epoch: int = 0
    session_hash: str | None = None
    video_session_id: str | None = None
    video_offer_request_id: str | None = None
    video_offer_epoch: int = 0
    video_offer_seq: int = -1
    retired_video_session_id: str | None = None
    heartbeat_at: float | None = None
    started_at: float = 0.0
    highest_seq: int = 0
    controller_generation: int = 0
    manual_session: str | None = None
    manual_requests: dict[str, tuple[str, int, str]] = field(default_factory=dict)
    settings_requests: dict[str, tuple[str, int, str]] = field(default_factory=dict)
    safety_session: str = field(default_factory=lambda: "safety-" + secrets.token_hex(16))
    """Signaling id of this socket's video offer. Answers and candidates route by it."""

    def reconnect_deadline(self, now: float) -> float:
        if self.heartbeat_at is None:
            return 0.0
        disconnected_at = min(now, self.heartbeat_at + HEARTBEAT_WINDOW_SECONDS)
        return disconnected_at + RECONNECT_GRACE_SECONDS


@dataclass
class _WorkspaceRequest:
    controller: Connection
    envelope: WorkspaceReadRequest | MapCatalogEnvelope
    deadline: float = field(default_factory=lambda: time.monotonic() + WORKSPACE_REPLY_SECONDS)


@dataclass
class _Link:
    agent: Connection | None = None
    epoch: int = 0
    controllers: set[Connection] = field(default_factory=set)
    workspace_request: _WorkspaceRequest | None = None
    reconnect_until: float = 0.0
    controller_generation: int = 0
    raster_sequence: int = 0


class Hub:
    def __init__(
        self,
        limits: CloudLimits,
        snapshots: SnapshotCache | None = None,
        *,
        deque_factory: DequeFactory,
    ) -> None:
        self._deque_factory = deque_factory
        self._limits = limits
        self.snapshots = snapshots if snapshots is not None else SnapshotCache()
        self._links: dict[str, _Link] = {}

    def _stop_viewer_video(self, connection: Connection) -> None:
        """Tell the agent that this viewer's video is over; the media does not pass through here."""
        frame = self._video_retirement(connection)
        connection.video_offer_request_id = None
        if frame is None:
            return
        link = self._links.get(connection.robot_id)
        agent = link.agent if link is not None else None
        if agent is None or connection.video_offer_epoch != agent.epoch:
            return
        if not agent.outbox.put(frame, VIDEO_CLOSE):
            logger.warning("video close could not be queued for robot %s", connection.robot_id)

    @staticmethod
    def _video_retirement(connection: Connection) -> bytes | None:
        if connection.video_session_id is None or connection.video_offer_request_id is None:
            return None
        return serialize_envelope(
            VideoCloseEnvelope(
                v=1,
                robot_id=connection.robot_id,
                session_id=connection.video_session_id,
                connection_epoch=connection.video_offer_epoch,
                request_id=connection.video_offer_request_id,
                seq=0,
                expires_at=time.time() + VIDEO_CLOSE_TTL_SECONDS,
                type="video.close",
                payload=EmptyPayload(),
            )
        )

    def _link(self, robot_id: str) -> _Link:
        link = self._links.get(robot_id)
        if link is None:
            link = self._links[robot_id] = _Link()
        return link

    def is_online(self, robot_id: str) -> bool:
        link = self._links.get(robot_id)
        agent = link.agent if link is not None else None
        return (
            agent is not None
            and not agent.outbox.closed
            and agent.heartbeat_at is not None
            and 0 <= time.monotonic() - agent.heartbeat_at < HEARTBEAT_WINDOW_SECONDS
        )

    def is_reconnecting(self, robot_id: str) -> bool:
        link = self._links.get(robot_id)
        if link is None or self.is_online(robot_id):
            return False
        now = time.monotonic()
        deadline = link.agent.reconnect_deadline(now) if link.agent else 0.0
        return now < max(link.reconnect_until, deadline)

    def _push_connection(self, robot_id: str, only: Connection | None = None) -> None:
        """Transport identity is available even before the first vehicle report."""
        link = self._links[robot_id]
        frame = (
            ControlConnection(
                v=1,
                type="control.connection",
                robot_id=robot_id,
                connection_epoch=link.agent.epoch if link.agent is not None else 0,
            )
            .model_dump_json()
            .encode()
        )
        for controller in list(link.controllers) if only is None else [only]:
            if not controller.outbox.put(frame, CONNECTION):
                controller.outbox.close(CLOSE_OVERLOAD)

    def _push_snapshot(self, robot_id: str, only: Connection | None = None) -> None:
        """Send the cache's view of a robot to its control sockets, or to the one given.

        The frame carries the cache's own ``stale`` and ``last_synced_at``, and the epoch of the
        connected agent. With no agent the epoch is 0, which no agent owns.
        """
        cached = self.snapshots.get(robot_id)
        link = self._links.get(robot_id)
        if cached is None or link is None:
            return
        agent = link.agent
        envelope = snapshot_envelope(
            cached.snapshot,
            robot_id=robot_id,
            session_id="cloud-cache",
            connection_epoch=agent.epoch if agent is not None else 0,
            request_id="cloud-cache",
            seq=cached.sequence,
            expires_at=time.time() + SNAPSHOT_TTL_SECONDS,
            stale=cached.stale,
            last_synced_at=cached.last_synced_at,
        )
        for controller in list(link.controllers) if only is None else [only]:
            public = envelope.model_copy(deep=True)
            if public.payload.vehicle_ui is not None:
                owner = (
                    cached.snapshot.manual_controller_generation == controller.controller_generation
                    and agent is not None
                    and cached.snapshot.manual_agent_epoch == agent.epoch
                )
                if not owner:
                    public.payload.vehicle_ui.manual_authority = None
            public.payload.manual_controller_generation = None
            public.payload.manual_agent_epoch = None
            if not controller.outbox.put(serialize_envelope(public), SNAPSHOT):
                controller.outbox.close(CLOSE_OVERLOAD)

    def attach_agent(self, robot_id: str, *, epoch: int | None = None) -> Connection:
        """The n-th live agent socket of a robot owns epoch n; the older one is closed."""
        link = self._link(robot_id)
        if epoch is None:
            epoch = link.epoch + 1
        if epoch <= link.epoch:
            raise ValueError("connection epoch must increase")
        link.epoch = epoch
        connection = Connection(
            "agent",
            robot_id,
            Outbox(
                self._limits.outbox_frames,
                diagnostic_name="cloud.agent_outbox",
                deque_factory=self._deque_factory,
                on_discard=lambda kind, raw: self._settle_discarded_command(
                    link, kind, raw, robot_id
                ),
            ),
            link.epoch,
            started_at=time.monotonic(),
        )
        previous, link.agent = link.agent, connection
        self.snapshots.begin_session(robot_id, connection.epoch)
        link.workspace_request = None
        if previous is not None:
            if previous.heartbeat_at is not None:
                link.reconnect_until = previous.reconnect_deadline(connection.started_at)
            previous.outbox.close(CLOSE_SUPERSEDED)
        self._push_connection(robot_id)
        self._push_snapshot(robot_id)
        return connection

    def expire_stale_agent(self, connection: Connection) -> None:
        link = self._links.get(connection.robot_id)
        if link is None or link.agent is not connection:
            return
        last = (
            connection.heartbeat_at
            if connection.heartbeat_at is not None
            else connection.started_at
        )
        now = time.monotonic()
        if now - last >= HEARTBEAT_WINDOW_SECONDS:
            self.detach(connection)

    def attach_controller(self, robot_id: str, session_hash: str) -> Connection | None:
        link = self._link(robot_id)
        if len(link.controllers) >= self._limits.max_controllers_per_robot:
            return None
        connection = Connection(
            "control",
            robot_id,
            Outbox(
                self._limits.outbox_frames,
                diagnostic_name="cloud.control_outbox",
                deque_factory=self._deque_factory,
            ),
            session_hash=session_hash,
        )
        link.controller_generation += 1
        connection.controller_generation = link.controller_generation
        link.controllers.add(connection)
        self._push_connection(robot_id, only=connection)
        self._push_snapshot(robot_id, only=connection)
        return connection

    def detach(self, connection: Connection) -> None:
        link = self._links.get(connection.robot_id)
        if link is not None:
            link.controllers.discard(connection)
            if (
                connection.role == "control"
                and link.agent is not None
                and connection.manual_session is not None
            ):
                link.agent.outbox.discard_intent()
                self._retire_manual(link, connection)
            if link.agent is connection:
                if connection.heartbeat_at is not None:
                    link.reconnect_until = connection.reconnect_deadline(time.monotonic())
                link.agent = None
                link.workspace_request = None
                self.snapshots.mark_offline(connection.robot_id)
                self._push_connection(connection.robot_id)
                self._push_snapshot(connection.robot_id)
        self._stop_viewer_video(connection)
        connection.outbox.close(CLOSE_NORMAL)

    def _retire_manual(self, link: _Link, controller: Connection) -> None:
        agent = link.agent
        if agent is not None and controller.manual_session is not None:
            retire = SimpleEnvelope(
                v=1,
                type="control.release",
                robot_id=controller.robot_id,
                session_id=controller.manual_session,
                connection_epoch=agent.epoch,
                controller_generation=controller.controller_generation,
                request_id="retire-" + secrets.token_hex(16),
                seq=controller.highest_seq + 1,
                expires_at=time.time() + 1,
                payload=EmptyPayload(),
            )
            if not agent.outbox.put(serialize_envelope(retire), "control.release"):
                agent.outbox.close(CLOSE_OVERLOAD)
            controller.manual_session = None
            return

    def revoke_robot(self, robot_id: str) -> None:
        link = self._links.get(robot_id)
        if link is None:
            return
        for controller in link.controllers:
            self._stop_viewer_video(controller)
            controller.outbox.close(CLOSE_POLICY)
        link.reconnect_until = 0.0
        if link.agent is not None:
            link.agent.heartbeat_at = None
            link.agent.outbox.close(DEVICE_REVOKED_CLOSE_CODE)

    def close_session(self, session_hash: str) -> None:
        for link in self._links.values():
            for controller in link.controllers:
                if controller.session_hash == session_hash:
                    self._stop_viewer_video(controller)
                    controller.outbox.close(CLOSE_POLICY)

    def close_all(self) -> None:
        for link in self._links.values():
            for controller in link.controllers:
                self._stop_viewer_video(controller)
                controller.outbox.close(CLOSE_NORMAL)
            if link.agent is not None:
                link.agent.outbox.close(CLOSE_NORMAL)

    def handle_agent_frame(self, connection: Connection, raw: bytes) -> None:
        link = self._links.get(connection.robot_id)
        if link is None or link.agent is not connection or connection.outbox.closed:
            return
        # Enforce the deadline on ingress too: watcher scheduling cannot revive an expired epoch.
        self.expire_stale_agent(connection)
        if connection.outbox.closed:
            return
        if len(raw) > self._limits.max_ws_message_bytes:
            connection.outbox.close(CLOSE_TOO_BIG)
            return
        try:
            binary = raw.startswith(MAGIC)
            data = None if binary else json.loads(raw)
            if isinstance(data, dict) and data.get("type") == "heartbeat.request":
                heartbeat = HeartbeatRequest.model_validate(data)
                if (
                    heartbeat.robot_id != connection.robot_id
                    or heartbeat.connection_epoch != connection.epoch
                ):
                    connection.outbox.close(CLOSE_POLICY)
                    return
                now = time.monotonic()
                reply = HeartbeatReply(
                    v=1,
                    type="heartbeat.reply",
                    robot_id=heartbeat.robot_id,
                    connection_epoch=heartbeat.connection_epoch,
                    nonce=heartbeat.nonce,
                    sent_at=heartbeat.sent_at,
                    server_time=time.time(),
                )
                if not connection.outbox.put(reply.model_dump_json().encode(), "heartbeat"):
                    connection.outbox.close(CLOSE_OVERLOAD)
                    return
                connection.heartbeat_at = now
                link.reconnect_until = 0.0
                return
            envelope = (
                decode_batch(raw, connection.robot_id)
                if binary
                else validate_frame(raw, connection.robot_id)
            )
        except (ValueError, ValidationError):
            connection.outbox.close(CLOSE_BAD_FRAME)
            return
        if envelope.connection_epoch != connection.epoch and isinstance(
            envelope,
            (
                SnapshotEnvelope,
                ResponseEnvelope,
                VideoSdpEnvelope,
                VideoCandidateEnvelope,
                VideoCloseEnvelope,
            ),
        ):
            return
        if isinstance(envelope, SnapshotEnvelope):
            self.snapshots.store(envelope)
            self._push_snapshot(connection.robot_id)
            return
        if isinstance(envelope, (VideoSdpEnvelope, VideoCandidateEnvelope, VideoCloseEnvelope)):
            if envelope.type == "video.offer":
                connection.outbox.close(CLOSE_POLICY)
                return
            # Signaling belongs to the one viewer whose offer opened this id. A frame that does
            # not fit is dropped: ICE and the viewer's retry recover, and the control socket,
            # which also carries stop and heartbeat replies, stays open.
            ending = envelope.type == "video.close"
            for controller in list(link.controllers):
                if (
                    controller.video_session_id == envelope.session_id
                    and controller.video_offer_epoch == connection.epoch
                    and controller.video_offer_request_id == envelope.request_id
                ):
                    controller.outbox.put(raw, VIDEO_CLOSE if ending else VIDEO)
                    if ending:
                        controller.video_offer_request_id = None
            return
        if not isinstance(envelope, ResponseEnvelope):
            connection.outbox.close(CLOSE_POLICY)
            return
        if envelope.payload.request_type.startswith(
            ("settings.", "learning.", "module.", "imu.calibration.")
        ):
            self._route_settings_reply(link, envelope)
            return
        if envelope.payload.request_type in WORKSPACE_REQUEST_TYPES:
            pending = link.workspace_request
            if pending is not None and (
                envelope.payload.request_type == pending.envelope.type
                and envelope.request_id == pending.envelope.request_id
                and envelope.session_id == pending.envelope.session_id
                and envelope.seq == pending.envelope.seq
            ):
                if binary:
                    request = pending.envelope
                    if (
                        not isinstance(request, MapManifestRequest)
                        or not request.payload.raster_read
                        or request.payload.raster_read.release
                    ):
                        return
                link.workspace_request = None
                if time.monotonic() < pending.deadline:
                    pending.controller.outbox.put(raw, WORKSPACE)
            return
        if envelope.payload.request_type in {"control.acquire", "control.release"} or (
            envelope.payload.request_type == "drive.stop"
            and envelope.controller_generation is not None
        ):
            if self._route_manual_reply(link, envelope):
                return
            return
        for controller in list(link.controllers):
            if not controller.outbox.put(raw, "response"):
                controller.outbox.close(CLOSE_OVERLOAD)

    def _route_settings_reply(self, link: _Link, envelope: ResponseEnvelope) -> None:
        for controller in link.controllers:
            if (
                envelope.controller_generation == controller.controller_generation
                and controller.settings_requests.get(envelope.request_id)
                == (envelope.session_id, envelope.seq, envelope.payload.request_type)
            ):
                controller.settings_requests.pop(envelope.request_id)
                public = envelope.model_copy(deep=True)
                public.controller_generation = None
                if not controller.outbox.put(serialize_envelope(public), "response"):
                    controller.outbox.close(CLOSE_OVERLOAD)
                return

    def _route_manual_reply(self, link: _Link, envelope: ResponseEnvelope) -> bool:
        for controller in list(link.controllers):
            pending = controller.manual_requests.get(envelope.request_id)
            if envelope.controller_generation == controller.controller_generation and pending == (
                envelope.session_id,
                envelope.seq,
                envelope.payload.request_type,
            ):
                controller.manual_requests.pop(envelope.request_id)
                public = envelope.model_copy(deep=True)
                public.controller_generation = None
                if not controller.outbox.put(serialize_envelope(public), "response"):
                    controller.outbox.close(CLOSE_OVERLOAD)
                return True
        return False

    def _settle_discarded_command(self, link: _Link, kind: str, raw: bytes, robot_id: str) -> None:
        if kind.startswith(("settings.", "learning.", "module.", "imu.calibration.")):
            request = validate_frame(raw, robot_id)
            assert isinstance(
                request,
                (
                    ModuleStatusEnvelope,
                    ModuleRestartEnvelope,
                    ModuleRestartStatusEnvelope,
                    SettingsGetEnvelope,
                    SettingsApplyEnvelope,
                    SettingsResultEnvelope,
                    ImuCalibrationStartEnvelope,
                    ImuCalibrationStatusEnvelope,
                    LearningStartEnvelope,
                    LearningStatusEnvelope,
                ),
            )
            # Only queued, never-transmitted work is rejected here. In-flight
            # settings still require the vehicle's durable receipt or result query.
            self._route_settings_reply(
                link,
                ResponseEnvelope(
                    v=1,
                    robot_id=request.robot_id,
                    session_id=request.session_id,
                    connection_epoch=request.connection_epoch,
                    controller_generation=request.controller_generation,
                    request_id=request.request_id,
                    seq=request.seq,
                    expires_at=request.expires_at,
                    type="response",
                    payload=Failure(request_type=request.type, ok=False, error=ErrorCode.CONFLICT),
                ),
            )
            return

    def handle_control_frame(self, connection: Connection, raw: bytes) -> None:
        link = self._links.get(connection.robot_id)
        if link is None or connection not in link.controllers or connection.outbox.closed:
            return
        if len(raw) > self._limits.max_ws_message_bytes:
            connection.outbox.close(CLOSE_TOO_BIG)
            return
        try:
            data = json.loads(raw)
            claimed = data["robot_id"]
            if not isinstance(claimed, str):
                raise ValueError("robot_id must be text")
            if "controller_generation" in data or "raster_owner" in data:
                raise ValueError("controller identity is relay-owned")
            envelope = validate_frame(raw, claimed)
        except (ValueError, KeyError, TypeError):
            connection.outbox.close(CLOSE_BAD_FRAME)
            return
        if isinstance(envelope, SnapshotEnvelope):
            connection.outbox.close(CLOSE_POLICY)
            return
        if envelope.seq == 2**63 - 1:
            self._reject(connection, envelope, ErrorCode.VALIDATION)
            return
        connection.highest_seq = max(connection.highest_seq, envelope.seq)
        if (
            envelope.robot_id != connection.robot_id
            or isinstance(envelope, ResponseEnvelope)
            or envelope.type == "video.answer"
        ):
            self._reject(connection, envelope, ErrorCode.VALIDATION)
            return
        if (
            envelope.type
            not in {
                "control.acquire",
                "control.release",
                "drive.intent",
                *SAFETY_TYPES,
            }
            and envelope.expires_at < time.time()
        ):
            self._reject(connection, envelope, ErrorCode.TIMEOUT)
            return
        agent = link.agent
        if agent is not None:
            self.expire_stale_agent(agent)
        if agent is None or agent.outbox.closed:
            self._reject(connection, envelope, ErrorCode.OFFLINE)
            return
        if (
            link.reconnect_until
            and agent.heartbeat_at is None
            and envelope.type in AUTHORITY_TYPES | {"drive.intent"}
        ):
            self._reject(connection, envelope, ErrorCode.OFFLINE)
            return
        native_manual = (
            isinstance(envelope, ManualIntentEnvelope)
            or (
                isinstance(envelope, SimpleEnvelope)
                and envelope.type in {"control.release", "drive.stop"}
                and envelope.payload.authority_id is not None
            )
            or envelope.type in {"control.acquire", "control.release"}
        )
        if native_manual:
            if (
                "controller_generation" in data
                or envelope.connection_epoch != agent.epoch
                or (
                    connection.manual_session is not None
                    and connection.manual_session != envelope.session_id
                )
            ):
                self._reject(connection, envelope, ErrorCode.CONFLICT)
                return
            if isinstance(envelope, SimpleEnvelope) and envelope.type == "control.release":
                if envelope.payload.authority_id is None:
                    self._reject(connection, envelope, ErrorCode.VALIDATION)
                    return
            if (
                isinstance(envelope, ManualIntentEnvelope)
                and envelope.seq <= connection.highest_seq - 1
            ):
                self._reject(connection, envelope, ErrorCode.CONFLICT)
                return
            connection.manual_session = envelope.session_id
            # native_manual above admits only these two concrete envelope shapes.
            if not isinstance(envelope, (ManualIntentEnvelope, SimpleEnvelope)):
                raise AssertionError("unexpected native manual envelope")
            envelope = envelope.model_copy()
            envelope.controller_generation = connection.controller_generation
            if isinstance(envelope, ManualIntentEnvelope):
                # Latest-value stream: no request registration or synthetic settlement.
                agent.outbox.put(serialize_envelope(envelope), envelope.type)
                return
            if len(connection.manual_requests) >= 64:
                self._reject(connection, envelope, ErrorCode.CONFLICT)
                return
            if not agent.outbox.put(
                serialize_envelope(envelope),
                envelope.type,
                stop=envelope if envelope.type == "drive.stop" else None,
            ):
                self._reject(connection, envelope, ErrorCode.CONFLICT)
            else:
                connection.manual_requests[envelope.request_id] = (
                    envelope.session_id,
                    envelope.seq,
                    envelope.type,
                )
            return
        if isinstance(envelope, (WorkspaceReadRequest, MapCatalogEnvelope)):
            pending_read = link.workspace_request
            if envelope.connection_epoch != agent.epoch or (
                pending_read is not None and time.monotonic() < pending_read.deadline
            ):
                self._reject(connection, envelope, ErrorCode.CONFLICT)
                return
            if (
                isinstance(envelope, MapManifestRequest)
                and envelope.payload.raster_read is not None
            ) or (isinstance(envelope, MapTileRequest) and envelope.payload.read_id is not None):
                link.raster_sequence += 1
                envelope.raster_owner = RasterReadOwner(
                    epoch=agent.epoch,
                    controller_generation=connection.controller_generation,
                    active_controllers=sorted(
                        peer.controller_generation for peer in link.controllers
                    ),
                    sequence=link.raster_sequence,
                )
                raw = serialize_envelope(envelope)
            # //Compatible: legacy workspace frames still pass through unchanged.
            if not agent.outbox.put(raw, WORKSPACE):
                self._reject(connection, envelope, ErrorCode.CONFLICT)
                return
            link.workspace_request = _WorkspaceRequest(connection, envelope)
            return
        if envelope.type in SAFETY_TYPES:
            if any(
                other is not connection and other.manual_session == envelope.session_id
                for other in link.controllers
            ):
                envelope = envelope.model_copy(deep=True)
                envelope.session_id = connection.safety_session
            # A safety-only command can target the authenticated current socket without
            # relying on a browser snapshot; it can never grant motion authority.
            envelope = envelope.model_copy(deep=True)
            envelope.connection_epoch = agent.epoch
            raw = serialize_envelope(envelope)
        if isinstance(
            envelope,
            (
                ModuleStatusEnvelope,
                ModuleRestartEnvelope,
                ModuleRestartStatusEnvelope,
                SettingsGetEnvelope,
                SettingsApplyEnvelope,
                SettingsResultEnvelope,
                ImuCalibrationStartEnvelope,
                ImuCalibrationStatusEnvelope,
                LearningStartEnvelope,
                LearningStatusEnvelope,
            ),
        ):
            if envelope.connection_epoch != agent.epoch or len(connection.settings_requests) >= 8:
                self._reject(connection, envelope, ErrorCode.CONFLICT)
                return
            envelope = envelope.model_copy()
            envelope.controller_generation = connection.controller_generation
            raw = serialize_envelope(envelope)
        kind: str = envelope.type
        if isinstance(envelope, (VideoSdpEnvelope, VideoCandidateEnvelope, VideoCloseEnvelope)):
            self._handle_video_offer_or_signal(connection, link, agent, envelope, raw)
            return
        if not agent.outbox.put(raw, kind):
            self._reject(connection, envelope, ErrorCode.CONFLICT)
        elif isinstance(
            envelope,
            (
                ModuleStatusEnvelope,
                ModuleRestartEnvelope,
                ModuleRestartStatusEnvelope,
                SettingsGetEnvelope,
                SettingsApplyEnvelope,
                SettingsResultEnvelope,
                ImuCalibrationStartEnvelope,
                ImuCalibrationStatusEnvelope,
                LearningStartEnvelope,
                LearningStatusEnvelope,
            ),
        ):
            connection.settings_requests[envelope.request_id] = (
                envelope.session_id,
                envelope.seq,
                envelope.type,
            )

    def _handle_video_offer_or_signal(
        self,
        connection: Connection,
        link: _Link,
        agent: Connection,
        envelope: VideoSdpEnvelope | VideoCandidateEnvelope | VideoCloseEnvelope,
        raw: bytes,
    ) -> None:
        if envelope.connection_epoch != agent.epoch:
            self._reject(connection, envelope, ErrorCode.CONFLICT)
            return
        if connection.retired_video_session_id == envelope.session_id:
            self._reject(connection, envelope, ErrorCode.UNAVAILABLE)
            return
        same_epoch = connection.video_offer_epoch == envelope.connection_epoch
        if envelope.type == "video.offer":
            if same_epoch and envelope.seq <= connection.video_offer_seq:
                self._reject(connection, envelope, ErrorCode.VALIDATION)
                return
            self._open_video(connection, link, agent, envelope, raw)
            return
        # //Compatible: legacy browser sessions may use a different request ID per frame.
        if (
            not same_epoch
            or connection.video_session_id != envelope.session_id
            or connection.video_offer_request_id is None
            or envelope.seq < connection.video_offer_seq
            or (
                envelope.session_id.startswith("video-")
                and connection.video_offer_request_id != envelope.request_id
            )
        ):
            self._reject(connection, envelope, ErrorCode.VALIDATION)
            return
        ending = envelope.type == "video.close"
        if not agent.outbox.put(raw, VIDEO_CLOSE if ending else VIDEO):
            self._reject(connection, envelope, ErrorCode.CONFLICT)
        elif ending:
            connection.video_offer_request_id = None

    def _open_video(
        self,
        connection: Connection,
        link: _Link,
        agent: Connection,
        offer: VideoSdpEnvelope,
        raw: bytes,
    ) -> None:
        owner = next(
            (
                controller
                for controller in link.controllers
                if controller.video_offer_epoch == agent.epoch
                and controller.video_offer_request_id is not None
            ),
            None,
        )
        if (
            owner is not None
            and owner is not connection
            and connection.session_hash != owner.session_hash
        ):
            self._reject(connection, offer, ErrorCode.UNAVAILABLE)
            return

        if owner is not None and (
            owner is not connection or owner.video_session_id != offer.session_id
        ):
            previous_session = owner.video_session_id
            retirement = self._video_retirement(owner)
            assert previous_session is not None and retirement is not None
            if not agent.outbox.replace_video(previous_session, agent.epoch, retirement, raw):
                self._reject(connection, offer, ErrorCode.CONFLICT)
                return
            owner.video_offer_request_id = None
            if owner is not connection:
                owner.retired_video_session_id = previous_session
                owner.outbox.discard_video(previous_session, agent.epoch)
                owner.outbox.put(retirement, VIDEO_CLOSE)
        elif not agent.outbox.put(raw, VIDEO):
            self._reject(connection, offer, ErrorCode.CONFLICT)
            return

        # A refreshed page can open video even if the older socket's close already arrived.
        # Its older attempts cannot reclaim the slot later, even if the notification is lost.
        for earlier in link.controllers:
            if (
                earlier.session_hash == connection.session_hash
                and earlier.controller_generation < connection.controller_generation
                and earlier.video_session_id is not None
            ):
                earlier.retired_video_session_id = earlier.video_session_id
        connection.video_session_id = offer.session_id
        connection.video_offer_request_id = offer.request_id
        connection.video_offer_epoch = offer.connection_epoch
        connection.video_offer_seq = offer.seq

    def _reject(
        self, connection: Connection, envelope: Envelope | VideoEnvelope, error: ErrorCode
    ) -> None:
        if isinstance(envelope, ManualIntentEnvelope):
            logger.debug("manual stream sample discarded: %s", error.value)
            return
        if isinstance(envelope, SnapshotEnvelope):
            return
        request_type = (
            envelope.payload.request_type
            if isinstance(envelope, ResponseEnvelope)
            else envelope.type
        )
        reply = ResponseEnvelope(
            v=1,
            robot_id=envelope.robot_id,
            session_id=envelope.session_id,
            connection_epoch=envelope.connection_epoch,
            request_id=envelope.request_id,
            seq=envelope.seq,
            expires_at=envelope.expires_at,
            type="response",
            payload=Failure(request_type=request_type, ok=False, error=error),
        )
        if isinstance(envelope, (WorkspaceReadRequest, MapCatalogEnvelope)):
            connection.outbox.put(serialize_envelope(reply), WORKSPACE)
        elif isinstance(envelope, (VideoSdpEnvelope, VideoCandidateEnvelope, VideoCloseEnvelope)):
            connection.outbox.put(serialize_envelope(reply), VIDEO)
        elif not connection.outbox.put(serialize_envelope(reply), "response"):
            connection.outbox.close(CLOSE_OVERLOAD)


def _settings_frame(raw: bytes) -> bool:
    if raw.startswith(MAGIC):
        return False
    try:
        frame = json.loads(raw)
        kind = frame.get("type", "")
        if kind == "response":
            kind = frame.get("payload", {}).get("request_type", "")
        return isinstance(kind, str) and kind.startswith(
            ("settings.", "learning.", "module.", "imu.calibration.")
        )
    except (ValueError, AttributeError):
        return False


async def _pump_in(
    websocket: WebSocket,
    connection: Connection,
    hub: Hub,
    valid: Callable[[], Awaitable[bool]] | None = None,
) -> None:
    while True:
        message = await websocket.receive()
        if message["type"] == "websocket.disconnect":
            return
        data = message.get("bytes")
        if data is None:
            text = message.get("text")
            if text is None:
                continue
            data = text.encode()
        if valid is not None and _settings_frame(data) and not await valid():
            connection.outbox.close(CLOSE_POLICY)
            return
        if connection.role == "agent":
            hub.handle_agent_frame(connection, data)
        else:
            hub.handle_control_frame(connection, data)


async def _pump_out(
    websocket: WebSocket, connection: Connection, valid: Callable[[], Awaitable[bool]] | None = None
) -> None:
    while True:
        item = await connection.outbox.get()
        if isinstance(item, int):
            try:
                await websocket.close(code=item)
            except RuntimeError:
                pass
            return
        if valid is not None and _settings_frame(item) and not await valid():
            await websocket.close(code=CLOSE_POLICY)
            return
        if item.startswith(MAGIC):
            await websocket.send_bytes(item)
        else:
            await websocket.send_text(item.decode())


async def _watch_heartbeat(connection: Connection, hub: Hub) -> None:
    while not connection.outbox.closed:
        last = connection.heartbeat_at
        if last is None:
            last = connection.started_at
        remaining = last + HEARTBEAT_WINDOW_SECONDS - time.monotonic()
        if remaining > 0:
            await asyncio.sleep(remaining)
        hub.expire_stale_agent(connection)


async def serve_connection(
    websocket: WebSocket,
    connection: Connection,
    hub: Hub,
    *,
    valid: Callable[[], Awaitable[bool]] | None = None,
) -> None:
    """Run one accepted socket until either side ends it, then release every task."""
    reader = asyncio.ensure_future(_pump_in(websocket, connection, hub, valid))
    writer = asyncio.ensure_future(_pump_out(websocket, connection, valid))
    watcher = (
        asyncio.ensure_future(_watch_heartbeat(connection, hub))
        if connection.role == "agent"
        else None
    )
    try:
        await asyncio.wait({reader, writer}, return_when=asyncio.FIRST_COMPLETED)
    finally:
        reader.cancel()
        writer.cancel()
        if watcher is not None:
            watcher.cancel()
        await asyncio.gather(
            reader, writer, *([watcher] if watcher is not None else []), return_exceptions=True
        )
        hub.detach(connection)
