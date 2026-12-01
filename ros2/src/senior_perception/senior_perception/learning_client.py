"""Bounded control RPC and independent raw FIFO; neither performs learning CPU work."""

import math
import queue
import socket
import threading
import time
from collections import deque
from collections.abc import Iterable
from pathlib import Path
from typing import Literal, Protocol

from pydantic import TypeAdapter

from senior_perception.learning_record import (
    MAX_RECORD_BYTES,
    LearningGeometry,
    LearningRecord,
    Phase,
    attempt_identity,
)
from senior_perception.learning_service import address
from senior_perception.learning_view import LearningFilterView
from senior_perception.learning_wire import (
    AcceptAttempt,
    ActionReady,
    ActionReport,
    Attach,
    BeginAttempt,
    DeclineAttempt,
    FrameBatch,
    GeometryReport,
    MotionObservedThrough,
    PhaseReport,
    RecordedFrame,
    Reply,
    Request,
    Reserve,
    RetireMotionOwner,
    SessionRequest,
    State,
)
from senior_perception.vision.raw_capture import capture_from_message

_SDK_FLOAT = TypeAdapter(float)
_SDK_TEXT = TypeAdapter(str)


def request_once(run_id: str, request: Request) -> Reply:
    payload = request.model_dump_json().encode()
    if len(payload) > MAX_RECORD_BYTES:
        raise ValueError("learning_request_size")
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as channel:
        channel.settimeout(2)
        channel.connect(address(run_id))
        channel.sendall(payload)
        raw = channel.recv(MAX_RECORD_BYTES + 1)
        if len(raw) > MAX_RECORD_BYTES:
            raise ValueError("learning_reply_truncated")
        return Reply.model_validate_json(raw)


def _with_record(
    request: Reserve
    | ActionReady
    | ActionReport
    | GeometryReport
    | PhaseReport
    | MotionObservedThrough
    | AcceptAttempt,
    *,
    attempt_id: str | None,
    revision: int,
    active_revision: int,
) -> Request:
    if isinstance(request, Reserve):
        return Reserve(
            record_attempt_id=attempt_id,
            active_revision=active_revision,
            record_revision=revision,
            session=request.session,
        )
    if isinstance(request, ActionReady):
        return ActionReady(
            record_attempt_id=attempt_id,
            active_revision=active_revision,
            record_revision=revision,
            session=request.session,
            revision=request.revision,
        )
    if isinstance(request, ActionReport):
        return ActionReport(
            record_attempt_id=attempt_id,
            active_revision=active_revision,
            record_revision=revision,
            session=request.session,
            start_ns=request.start_ns,
            interval_ns=request.interval_ns,
            finished=request.finished,
        )
    if isinstance(request, GeometryReport):
        return GeometryReport(
            record_attempt_id=attempt_id,
            active_revision=active_revision,
            record_revision=revision,
            session=request.session,
            geometry=request.geometry,
        )
    if isinstance(request, PhaseReport):
        return PhaseReport(
            record_attempt_id=attempt_id,
            active_revision=active_revision,
            record_revision=revision,
            session=request.session,
            phase=request.phase,
            reason=request.reason,
            segment_id=request.segment_id,
        )
    if isinstance(request, MotionObservedThrough):
        return MotionObservedThrough(
            record_attempt_id=attempt_id,
            active_revision=active_revision,
            record_revision=revision,
            session=request.session,
            stationary=request.stationary,
            gap=request.gap,
            attempt_id=request.attempt_id,
            segment_id=request.segment_id,
            through_steady_ns=request.through_steady_ns,
            validation_after_steady_ns=request.validation_after_steady_ns,
            first_takeover_ns=request.first_takeover_ns,
            reason=request.reason,
        )
    if isinstance(request, AcceptAttempt):
        return AcceptAttempt(
            record_attempt_id=attempt_id,
            active_revision=active_revision,
            record_revision=revision,
            session=request.session,
            attempt_id=request.attempt_id,
            accepted=request.accepted,
            reason=request.reason,
        )
    raise TypeError("unsupported learning session request")


def _with_gap(request: MotionObservedThrough, gap: bool) -> MotionObservedThrough:
    return MotionObservedThrough(
        record_attempt_id=request.record_attempt_id,
        active_revision=request.active_revision,
        record_revision=request.record_revision,
        session=request.session,
        stationary=request.stationary,
        gap=gap,
        attempt_id=request.attempt_id,
        segment_id=request.segment_id,
        through_steady_ns=request.through_steady_ns,
        validation_after_steady_ns=request.validation_after_steady_ns,
        first_takeover_ns=request.first_takeover_ns,
        reason=request.reason,
    )


class LearningClient:
    def __init__(self, path: Path, *, read_only: bool = False) -> None:
        self.path, self.run_id = path, path.name.removeprefix(".startup-learning-")
        self.read_only = read_only
        self._commands: queue.Queue[Request] = queue.Queue(maxsize=16)
        self._replies: queue.Queue[tuple[Request, Reply]] = queue.Queue(maxsize=16)
        self._stop = threading.Event()
        self._session: str | None = None
        self._record: LearningRecord | None = None
        self._revision: int | None = None
        self._action_ready = False
        self._reserving = False
        self._checking_action = False
        self._attaching = not read_only
        self.view: LearningFilterView | None = None
        self.active_revision = 0
        self.proposal: BeginAttempt | None = None
        self.accepted_frames = 0
        self.error: str | None = None
        self._last_phase: tuple[Phase, str, str | None] | None = None
        self._last_geometry: LearningGeometry | None = None
        self._observed: MotionObservedThrough | None = None
        self._observed_lock = threading.Lock()
        self._takeover_sent = False
        self._last_stationary: bool | None = None
        self._observed_gap = False
        self._thread = threading.Thread(target=self._run, name="learning-control", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        pending: Request | None = State() if self.read_only else Attach()
        while not self._stop.is_set():
            if pending is None:
                try:
                    pending = self._commands.get(timeout=0.05)
                except queue.Empty:
                    with self._observed_lock:
                        pending, self._observed = self._observed, None
                    if pending is None:
                        pending = State()
            if isinstance(pending, State):
                pending = State(
                    record_attempt_id=None if self._record is None else self._record.attempt_id,
                    record_revision=-1 if self._record is None else self._record.revision,
                    active_revision=self.active_revision,
                )
            elif isinstance(pending, Attach):
                pending = Attach(
                    attempt_id=pending.attempt_id,
                    output_boot_id=pending.output_boot_id,
                    generation=pending.generation,
                    active_revision=self.active_revision,
                )
            elif isinstance(pending, SessionRequest):
                pending = _with_record(
                    pending,
                    attempt_id=None if self._record is None else self._record.attempt_id,
                    revision=-1 if self._record is None else self._record.revision,
                    active_revision=self.active_revision,
                )
            try:
                reply = request_once(self.run_id, pending)
            except (OSError, ValueError, RuntimeError) as exc:
                reply = Reply(ok=False, error=str(exc)[:256])
            while not self._stop.is_set():
                try:
                    self._replies.put((pending, reply), timeout=0.05)
                    break
                except queue.Full:
                    pass
            pending = State() if isinstance(pending, SessionRequest) and not reply.ok else None

    def poll(self) -> None:
        for _ in range(16):
            try:
                request, reply = self._replies.get_nowait()
            except queue.Empty:
                break
            if isinstance(request, SessionRequest) and request.session != self._session:
                continue
            if isinstance(request, ActionReady):
                self._checking_action = False
            if not reply.ok:
                if isinstance(request, Attach) and reply.error in {
                    "learning_consumer_not_ready",
                    "learning_model_not_durable",
                }:
                    self._enqueue(request)
                    continue
                if isinstance(request, Attach):
                    self._attaching = False
                self.error = reply.error or "learning_record_unavailable"
                continue
            self.error = reply.error
            incoming = reply.record
            if (
                incoming is None
                and reply.active_record is not None
                and reply.active_record.attempt_id == reply.attempt_id
            ):
                incoming = reply.active_record
            if incoming is not None:
                record = incoming
                if record.run_id != self.run_id:
                    self.error = "learning_reply_run_mismatch"
                    continue
                changed = self._record is not None and self._record.attempt_id != record.attempt_id
                self._record = record
                if changed:
                    self._takeover_sent = False
                    self._last_stationary = None
                    self._observed_gap = False
                    with self._observed_lock:
                        self._observed = None
                    self._session = None
                    self._revision = None
                    self._action_ready = self._reserving = self._checking_action = False
                    self._last_geometry = self._last_phase = None
                    self._attaching = False
            self.accepted_frames = reply.accepted_frames
            self.proposal = reply.proposal
            if reply.manifest is not None and reply.manifest.active_revision > self.active_revision:
                active = reply.active_record
                if active is not None and active.model is not None and active.geometry is not None:
                    self.view = LearningFilterView(active.model, active.geometry)
                    self.active_revision = reply.manifest.active_revision
            if self.read_only:
                continue
            if isinstance(request, Attach) and (
                request.attempt_id is None or request.attempt_id == reply.attempt_id
            ):
                self._session, self._attaching = reply.session, False
            if isinstance(request, Reserve):
                self._revision = reply.revision
            if isinstance(request, ActionReady) and reply.ready:
                self._action_ready = True
            if (
                self._revision is not None
                and not self._action_ready
                and not self._checking_action
                and self._session
            ):
                self._checking_action = self._enqueue(
                    ActionReady(session=self._session, revision=self._revision)
                )

    def _enqueue(self, request: Request) -> bool:
        if self._stop.is_set():
            return False
        try:
            self._commands.put_nowait(request)
            return True
        except queue.Full:
            self.error = "learning_control_queue_full"
            return False

    @property
    def record(self) -> LearningRecord | None:
        self.poll()
        return self._record

    @property
    def ready(self) -> bool:
        self.poll()
        return self._session is not None and not self._attaching and self.error is None

    def reserve_action(self) -> bool:
        self.poll()
        if self.read_only or (
            self._record is not None
            and (self._record.model is not None or self._record.action.stage == "window_finished")
        ):
            return False
        if self._action_ready:
            return True
        if self._session is not None and not self._reserving:
            self._reserving = self._enqueue(Reserve(session=self._session))
        return False

    def bind_attempt(self, attempt_id: str, output_boot_id: str, generation: int) -> bool:
        """Only Core's final explicit-request admission may turn observation into writing."""
        self.poll()
        if self._record is None or self._record.attempt_id != attempt_id:
            return False
        if self._session is not None:
            return self.ready
        if not self._attaching:
            request = Attach(
                attempt_id=attempt_id, output_boot_id=output_boot_id, generation=generation
            )
            if self._enqueue(request):
                self.read_only = False
                self._attaching = True
        return False

    def retire_motion_owner(self, record: LearningRecord, output_boot_id: str) -> bool:
        return self._enqueue(
            RetireMotionOwner(
                attempt_id=record.attempt_id,
                owner_epoch=record.owner_epoch,
                motion_owner_id=record.motion_owner_id,
                motion_generation=record.motion_generation,
                replacement_output_boot_id=output_boot_id,
            )
        )

    def decline_attempt(self, record: LearningRecord, output_boot_id: str, reason: str) -> bool:
        return self._enqueue(
            DeclineAttempt(
                attempt_id=record.attempt_id, output_boot_id=output_boot_id, reason=reason
            )
        )

    def accept_attempt(self, accepted: bool, reason: str) -> None:
        if self._session and self._record:
            self._enqueue(
                AcceptAttempt(
                    session=self._session,
                    attempt_id=self._record.attempt_id,
                    accepted=accepted,
                    reason=reason,
                )
            )

    def geometry(self, geometry: LearningGeometry) -> None:
        if self.view is not None:
            return
        if not self.read_only and self._session and self._last_geometry != geometry:
            if self._enqueue(GeometryReport(session=self._session, geometry=geometry)):
                self._last_geometry = geometry

    def phase(self, phase: Phase, reason: str, segment_id: str | None = None) -> None:
        key = phase, reason, segment_id
        if not self.read_only and self._session and self._last_phase != key:
            if self._enqueue(
                PhaseReport(
                    session=self._session, phase=phase, reason=reason, segment_id=segment_id
                )
            ):
                self._last_phase = key

    def action(self, start_ns: int, interval_ns: int, *, finished: bool) -> None:
        if not self.read_only and self._session:
            self._enqueue(
                ActionReport(
                    session=self._session,
                    start_ns=start_ns,
                    interval_ns=interval_ns,
                    finished=finished,
                )
            )

    def observed(
        self,
        *,
        segment_id: str,
        now_ns: int,
        validation_after_ns: int | None,
        first_takeover_ns: int | None,
        stationary: bool,
        reason: str | None = None,
    ) -> None:
        if (
            self.read_only
            or self._session is None
            or self._record is None
            or self._record.capture_summary.state != "open"
        ):
            return
        # Latest observation contains the immutable FIRST takeover fact, so coalescing
        # observations cannot erase a cancellation or reorder control commands.
        value = MotionObservedThrough(
            session=self._session,
            attempt_id=self._record.attempt_id,
            segment_id=segment_id,
            through_steady_ns=now_ns,
            validation_after_steady_ns=validation_after_ns,
            first_takeover_ns=first_takeover_ns,
            reason=reason,
            stationary=stationary,
            gap=self._observed_gap,
        )
        first_takeover = first_takeover_ns is not None and not self._takeover_sent
        if first_takeover or stationary != self._last_stationary:
            with self._observed_lock:
                previous, self._observed = self._observed, None
            if previous is not None:
                self._offer_fact(previous)
            value = _with_gap(value, self._observed_gap)
            if self._offer_fact(value):
                self._last_stationary = stationary
                self._takeover_sent |= first_takeover
        else:
            with self._observed_lock:
                self._observed = value

    def _offer_fact(self, value: MotionObservedThrough) -> bool:
        # Recording loss prevents a model, never an already-granted motion window.
        # Keep the existing single ordered 16-entry control FIFO. Four entries
        # remain available for reserve/action/phase records when observation facts burst.
        if self._commands.qsize() >= 12:
            self._observed_gap = True
            return False
        try:
            self._commands.put_nowait(value)
            return True
        except queue.Full:
            self._observed_gap = True
            return False

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.1)


class LearningFootprint(Protocol):
    @property
    def length(self) -> float: ...
    @property
    def width(self) -> float: ...


def _sdk_float(message: object, name: str) -> float:
    return _SDK_FLOAT.validate_python(getattr(message, name), strict=True)


def _sdk_value(message: object, name: str) -> object:
    return getattr(message, name)


def _recorded_range(value: object) -> float | Literal["nan", "inf", "-inf"]:
    number = _SDK_FLOAT.validate_python(value, strict=True)
    if math.isfinite(number):
        return number
    if math.isnan(number):
        return "nan"
    return "inf" if number > 0 else "-inf"


class LearningFrames:
    """Reception-side finite original-frame recorder with one ordered sender."""

    def __init__(self, path: Path, profile: LearningFootprint, body_frame: str) -> None:
        self.run_id = path.name.removeprefix(".startup-learning-")
        self.profile, self.body_frame = profile, body_frame
        self._attempt = attempt_identity(self.run_id)
        self._frames: deque[RecordedFrame] = deque(maxlen=16)
        self._recording = True
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="learning-raw-frames", daemon=True)
        self._thread.start()

    def offer(self, raw: object) -> None:
        with self._lock:
            if not self._recording:
                return  # Do not decode/copy ranges after the capture has closed.
            attempt = self._attempt
        # Native SDK data is decoded only after the original recorder gate.
        m = _sdk_value(raw, "message")
        capture = capture_from_message(_sdk_value(m, "raw_capture"))
        raw_ranges = _sdk_value(m, "ranges")
        if not isinstance(raw_ranges, Iterable):
            raise ValueError("learning_ranges")
        ranges = tuple(_recorded_range(value) for value in raw_ranges)
        x, y = self.profile.length / 2, self.profile.width / 2
        geometry = LearningGeometry(
            body_frame=self.body_frame,
            sensor_frame=_SDK_TEXT.validate_python(_sdk_value(m, "frame_id"), strict=True),
            physical_polygon=((-x, -y), (x, -y), (x, y), (-x, y)),
            sensor_to_body=(
                _sdk_float(m, "sensor_x"),
                _sdk_float(m, "sensor_y"),
                _sdk_float(m, "sensor_yaw"),
            ),
            angle_min=_sdk_float(m, "angle_min"),
            angle_increment=_sdk_float(m, "angle_increment"),
            count=len(ranges),
            range_min=_sdk_float(m, "range_min"),
            range_max=_sdk_float(m, "range_max"),
        )
        with self._lock:
            if not self._recording or attempt != self._attempt:
                return  # A reply may close or replace the attempt during decoding.
            self._frames.append(
                RecordedFrame(
                    capture=capture,
                    recorded_steady_ns=time.monotonic_ns(),
                    geometry=geometry,
                    ranges=ranges,
                    transform_stamp=_sdk_float(m, "transform_stamp"),
                )
            )

    def _run(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                frames = tuple(self._frames.popleft() for _ in range(min(4, len(self._frames))))
                through = (
                    self._frames[0].recorded_steady_ns - 1 if self._frames else time.monotonic_ns()
                )
                request = FrameBatch(
                    attempt_id=self._attempt,
                    frames=frames,
                    through_steady_ns=through,
                )
            try:
                reply = request_once(self.run_id, request)
                if not reply.ok:
                    raise ValueError(reply.error)
                with self._lock:
                    if reply.attempt_id is not None and reply.attempt_id != self._attempt:
                        self._attempt = reply.attempt_id
                    self._recording = reply.recording
                    if not self._recording:
                        self._frames.clear()
            except (OSError, ValueError, RuntimeError):
                pass  # Missing unselected input does not invalidate five good samples.
            self._stop.wait(0.01 if frames else 0.05)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.1)
