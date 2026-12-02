"""One bounded Humble native-MessageInfo channel per Python consumer node.

The child alone inherits a private socketpair endpoint; there is no listening
socket, ROS relay publisher, or discovery-as-sample identity fallback. Native
callback receipts and RMW timestamps survive serialization and Python scheduling.
"""

from __future__ import annotations

import os
import socket
import struct
import subprocess
import sys
import threading
import time
import uuid
from collections.abc import Callable, Mapping
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, TypedDict, TypeVar

if TYPE_CHECKING:
    from rclpy.node import Node

from vehicle_core.diagnostics import DiagnosticDeque, QueueSnapshot, process_diagnostics
from vehicle_core.owned_processes import OwnedCleanupBlocked, ProcessIdentity, identity
from vehicle_core.recovery_transport import (
    PROVIDER_TIMEOUT_S,
    SERVICE_RUN,
    RecoveryProviderClient,
    SourceReport,
)
from vehicle_core.runtime_state import MotionRuntimeState
from vehicle_core.sample_time import SampleTime
from vehicle_core.sensor_policy import default_policy

_MetadataCallback = TypeVar("_MetadataCallback", bound=Callable[..., object])
_DDS_INFO_MARKER = "_senior_dds_info"


def with_dds_info(callback: _MetadataCallback) -> _MetadataCallback:
    setattr(callback, _DDS_INFO_MARKER, True)
    return callback


_HEADER = struct.Struct("!4sBBQQQqq24sBqqQQQI")
_MAX_PAYLOAD = 20 * 1024 * 1024
_MAX_TRANSPORT_AGE = default_policy().hard_age_s
_MAX_PENDING_SAMPLES = 64
_MAX_PENDING_BYTES = 32 * 1024 * 1024

# Keep these labels aligned with ExitCode in native_receipt.cpp.
_CHILD_EXIT_REASONS = {
    0: "normal_exit",
    # //Compatible: older native_receipt binaries report every failure as 2.
    2: "legacy_failure",
    10: "write_deadline",
    11: "send_failure",
    12: "poll_failure",
    13: "oversize_payload",
    14: "retired_source_exhaustion",  # //Compatible: archived binaries only.
    15: "invalid_arguments",
    16: "invalid_fd_or_parent",
    17: "parent_death_setup",
    18: "unexpected_exception",
}


def _child_exit_reason(returncode: int | None) -> str:
    if returncode is None:
        return "not_observed"
    if returncode < 0:
        return f"signal_{-returncode}"
    return _CHILD_EXIT_REASONS.get(returncode, f"unknown_exit_{returncode}")


class NativeReceiptInfo(TypedDict):
    publisher_gid: bytes
    sample_time: SampleTime | None
    native_receipt_authenticated: bool
    native_writer_name: str
    native_writer_namespace: str
    native_received_steady: float
    source_timestamp: int
    received_timestamp: int
    receipt_generation: int
    receipt_boot_id: str
    receipt_sequence: int
    receipt_barrier: int


ReceiptCallback = Callable[[object, NativeReceiptInfo], None]


def received_steady(info: object) -> float:
    """Native callback transport time; never a Python delivery-time fallback."""
    if not isinstance(info, dict) or "native_received_steady" not in info:
        raise ValueError("missing native callback receipt")
    value: object = info["native_received_steady"]
    if not isinstance(value, (str, int, float)):
        raise TypeError("native callback receipt is not numeric")
    return float(value)


def received_sample(info: Mapping[str, object]) -> SampleTime:
    """Return the immutable original mapping decoded from SDR2 metadata."""
    value = info.get("sample_time")
    if not isinstance(value, SampleTime):
        raise ValueError("missing native sample time")
    return value


@dataclass
class _Input:
    message_type: type[object]
    topic: str
    writer: str
    namespace: str
    qos: str
    callback: ReceiptCallback
    invalidate: Callable[[], None]
    expired: ReceiptCallback | None = None
    generation: int = 0
    sequence: int = 0
    barrier: int = 0


def native_executable() -> Path:
    """Find the installed receiver in its functional package."""
    from ament_index_python.packages import get_package_prefix

    return (
        Path(get_package_prefix("senior_sensor_ingress"))
        / "lib/senior_sensor_ingress/native_receipt"
    )


class NativeReceiptGroup:
    def __init__(self, node: Node) -> None:
        from rclpy.clock import Clock, ClockType

        self.node = node
        now = time.monotonic()
        process_diagnostics().queue(
            QueueSnapshot(
                "dds.motion_inputs", None, None, depth_basis="mixed_middleware_depth_unavailable"
            ),
            now,
            owner=self,
        )
        process_diagnostics().queue(
            QueueSnapshot(
                "socket.native_receipt", None, None, depth_basis="kernel_message_depth_unavailable"
            ),
            now,
            owner=self,
        )
        self.inputs: list[_Input] = []
        self._lock = threading.Lock()
        self._pending: dict[int, DiagnosticDeque[tuple[bytes, NativeReceiptInfo]]] = {}
        self._queued_bytes = 0
        self._invalid: set[int] = set()
        self._last_receipt = float("-inf")
        self._last_loop_at = float("-inf")
        self._loop_sequence = 0
        self._loop_sent = 0
        self._probe_token = 0
        self._probe_pending: tuple[int, float] | None = None
        self._motion_report: SourceReport | None = None
        self._started_at: float | None = None
        self._boot_id = ""
        self._failed = False
        self._failure_reason = ""
        self._closed = False
        self._attempt_stopping = False
        # //Compatible: standalone ROS consumers have no management recovery capability.
        self._recovery = (
            RecoveryProviderClient("motion_receiver")
            if node.get_name() == "command_node" and os.environ.get(SERVICE_RUN)
            else None
        )
        self._recovery_worker = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="native-rebuild"
        )
        self._recovery_future: Future[bool] | None = None
        self._recovery_health_at = 0.0
        self._late_warning_at = float("-inf")
        self._process: subprocess.Popen[bytes] | None = None
        self._process_identity: ProcessIdentity | None = None
        self._socket: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._timer = node.create_timer(
            0.01, self._drain, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        node.context.on_shutdown(self.close)

    def add(
        self,
        message_type: type[object],
        topic: str,
        writer: str,
        namespace: str,
        qos: str,
        callback: ReceiptCallback,
        invalidate: Callable[[], None],
        expired: ReceiptCallback | None = None,
    ) -> _Input:
        if self._started_at is not None or len(self.inputs) >= 16:
            raise ValueError("native receipt inputs must be registered before spinning (max 16)")
        entry = _Input(
            message_type,
            self.node.resolve_topic_name(topic),
            writer,
            namespace,
            qos,
            callback,
            invalidate,
            expired,
        )
        self.inputs.append(entry)
        process_diagnostics().queue(
            QueueSnapshot(
                f"dds.native_input.{len(self.inputs) - 1}",
                None,
                1 if qos == "latched" else 4,
                depth_basis="middleware_depth_unavailable",
            ),
            time.monotonic(),
            owner=self,
        )
        return entry

    def _start(self) -> None:
        executable = native_executable()
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        arguments = [str(executable), str(child.fileno()), str(os.getpid())]
        for entry in self.inputs:
            message = entry.message_type
            kind = f"{message.__module__.split('.')[0]}/msg/{message.__name__}"
            arguments.extend([kind, entry.topic, entry.writer, entry.namespace, entry.qos])
        use_sim_time = bool(self.node.get_parameter("use_sim_time").value)
        arguments.extend(["--ros-args", "-p", f"use_sim_time:={str(use_sim_time).lower()}"])
        self._started_at = time.monotonic()
        try:
            self._process = subprocess.Popen(arguments, pass_fds=(child.fileno(),), close_fds=True)
            self._boot_id = uuid.uuid4().hex  # Managed native child lifetime, not a sensor ID.
            if sys.platform == "linux":
                self._process_identity = identity(self._process.pid)
        except BaseException:
            parent.close()
            raise
        finally:
            child.close()
        self._socket = parent
        parent.settimeout(0.1)
        self._thread = threading.Thread(
            target=self._receive, daemon=True, name="native-dds-receipt"
        )
        self._thread.start()

    def _read(self, size: int) -> bytes:
        assert self._socket is not None
        result = bytearray(size)
        offset = 0
        while offset < size and not self._closed and not self._attempt_stopping:
            try:
                count = self._socket.recv_into(memoryview(result)[offset:])
            except TimeoutError:
                if self._process is None or self._process.poll() is not None:
                    raise OSError("native receipt process exited") from None
                limit = 5.0 if self._last_receipt == float("-inf") else _MAX_TRANSPORT_AGE
                since = (
                    self._started_at if self._last_receipt == float("-inf") else self._last_receipt
                )
                if self._last_receipt == float("-inf"):
                    if since is not None and time.monotonic() - since > 5:
                        raise OSError("native channel startup did not complete") from None
                elif time.monotonic() - self._last_loop_at >= 1:
                    if self._probe_pending is None:
                        self._probe_token += 1
                        packet = struct.pack("!4sQ", b"SDP1", self._probe_token)
                        self._socket.sendall(packet)
                        self._probe_pending = (
                            self._probe_token,
                            time.monotonic() + PROVIDER_TIMEOUT_S,
                        )
                    elif time.monotonic() >= self._probe_pending[1]:
                        raise OSError("native service did not respond") from None
                if since is None or time.monotonic() - since > limit:
                    # Silence from a living child withdraws every input. It is
                    # not an EOF or corrupt frame: preserve framing and queued
                    # negative edges while waiting for fresh original receipts.
                    with self._lock:
                        self._invalid.update(range(len(self.inputs)))
                        for entry in self.inputs:
                            entry.barrier += 1
                continue
            if count == 0:
                raise OSError("native receipt channel closed")
            offset += count
        if offset != size:
            raise OSError("native receipt stopped")
        return bytes(result)

    def _receive(self) -> None:
        try:
            while not self._closed:
                magic_prefix = self._read(4)
                if magic_prefix == b"SDP1":
                    token = struct.unpack("!Q", self._read(8))[0]
                    with self._lock:
                        if self._probe_pending is not None and token == self._probe_pending[0]:
                            self._probe_pending = None
                            self._last_loop_at = time.monotonic()
                            self._loop_sequence += 1
                    continue
                (
                    magic,
                    kind,
                    key,
                    generation,
                    sequence,
                    stamp_ns,
                    source_ns,
                    received_ns,
                    gid,
                    time_mode,
                    original_stamp_ns,
                    received_ros_ns,
                    original_received_steady_ns,
                    sample_steady_ns,
                    clock_generation,
                    size,
                ) = _HEADER.unpack(magic_prefix + self._read(_HEADER.size - 4))
                if (
                    magic != b"SDR2"
                    or kind not in (0, 1, 2)
                    or time_mode not in (0, 1, 2)
                    or key >= len(self.inputs)
                    or size > _MAX_PAYLOAD
                    or (kind != 1 and size)
                    or generation < 1
                ):
                    raise ValueError("invalid native receipt frame")
                sample_time = None
                if time_mode:
                    sample_time = SampleTime(
                        original_stamp_ns,
                        received_ros_ns,
                        original_received_steady_ns,
                        sample_steady_ns,
                        clock_generation,
                    )
                stamp = stamp_ns / 1e9
                age = time.monotonic() - stamp
                if age < 0:
                    raise ValueError(
                        f"native receipt age={age:.6f}s exceeds {_MAX_TRANSPORT_AGE}s "
                        f"on {self.inputs[key].topic} (kind={kind})"
                    )
                payload = self._read(size) if size else b""
                with self._lock:
                    entry = self.inputs[key]
                    if generation < entry.generation:
                        continue
                    if kind == 0 or generation != entry.generation:
                        self._invalid.add(key)
                        entry.barrier += 1
                    entry.generation = generation
                    if stamp > self._last_loop_at:
                        self._loop_sequence += 1
                        self._last_loop_at = stamp
                        self._probe_pending = None
                    self._last_receipt = max(self._last_receipt, stamp)
                    if kind != 1 and age > _MAX_TRANSPORT_AGE:
                        # Late revocation still revokes. A late positive heartbeat
                        # cannot qualify anything, but neither corrupts the stream.
                        # Only a later real sample can supply fresh evidence.
                        self._invalid.add(key)
                        entry.barrier += 1
                        continue
                    if kind == 1:
                        if not payload:
                            raise ValueError("native receipt sample has no payload")
                        entry.sequence = sequence
                        if key not in self._pending:
                            self._pending[key] = DiagnosticDeque(
                                f"native_receipt.pending.{key}", _MAX_PENDING_SAMPLES
                            )
                        packets = self._pending[key]
                        # Every consumer receives ordered transitions, including
                        # negative states followed by positive states in one drain.
                        # Never infer delivery semantics from a message class name.
                        if (
                            len(packets) >= _MAX_PENDING_SAMPLES
                            or self._queued_bytes + len(payload) > _MAX_PENDING_BYTES
                        ):
                            packets.reject()
                            raise ValueError("native ordered receipt queue overflow")
                        self._queued_bytes += len(payload)
                        packets.append(
                            (
                                payload,
                                {
                                    "publisher_gid": gid,
                                    "sample_time": sample_time,
                                    "native_receipt_authenticated": True,
                                    "native_writer_name": entry.writer,
                                    "native_writer_namespace": entry.namespace,
                                    "native_received_steady": stamp,
                                    "source_timestamp": source_ns,
                                    "received_timestamp": received_ns,
                                    "receipt_generation": generation,
                                    "receipt_boot_id": self._boot_id,
                                    "receipt_sequence": sequence,
                                    "receipt_barrier": entry.barrier,
                                },
                            )
                        )

        except (OSError, ValueError, struct.error) as exc:
            with self._lock:
                self._failed = True
                self._failure_reason = f"{type(exc).__name__}: {exc}"
                for packets in self._pending.values():
                    packets.clear()
                self._pending.clear()
                self._queued_bytes = 0
                self._invalid.update(range(len(self.inputs)))

    def _drain(self) -> None:
        process_diagnostics().pump(time.monotonic())
        if self._closed:
            return
        if self._started_at is None:
            recovery = self._recovery if hasattr(self, "_recovery") else None
            if recovery is not None:
                if self._recovery_future is None:
                    self._recovery_future = self._recovery_worker.submit(self._permission)
                    return
                if not self._recovery_future.done():
                    return
                if not self._recovery_future.result() or self._closed:
                    return
                self._recovery_future = None
            try:
                self._start()
            except (OSError, ValueError, LookupError) as exc:
                self.node.get_logger().error(f"native DDS receipt unavailable: {exc}")
                self._failed = True
                self._failure_reason = f"startup: {exc}"
                self._invalid.update(range(len(self.inputs)))
        from rclpy.serialization import deserialize_message

        with self._lock:
            invalid, self._invalid = self._invalid, set()
            pending, self._pending = self._pending, {}
            self._queued_bytes = 0
            failed = self._failed
            loop_sequence = self._loop_sequence
        for key in sorted(invalid):
            self.inputs[key].invalidate()
        if failed:
            returncode = self._process.poll() if self._process is not None else None
            self.node.get_logger().error(
                "native DDS receipt failed; all dependent evidence revoked; "
                f"reason={self._failure_reason}; child_exit={returncode}; "
                f"child_exit_reason={_child_exit_reason(returncode)}; "
                f"topics={[entry.topic for entry in self.inputs]}"
            )
            recovery = self._recovery if hasattr(self, "_recovery") else None
            if recovery is not None:
                if self._recovery_future is None:
                    self._recovery_future = self._recovery_worker.submit(self._recover)
            else:
                self.close()
                # This entire input process is owned by ControlInputs. Its inner
                # native group must never add a second independent retry budget.
                if os.environ.get("SENIOR_RECOVERY_INPUT_CHILD") == "1":
                    os._exit(10)
            return
        for key, packets in pending.items():
            while packets:
                payload, info = packets.popleft()
                with self._lock:
                    if self._failed:
                        return
                    revoked = (
                        key in self._invalid
                        or self.inputs[key].generation != info["receipt_generation"]
                        or self.inputs[key].barrier != info["receipt_barrier"]
                    )
                entry = self.inputs[key]
                delivery_wait = time.monotonic() - received_steady(info)
                process_diagnostics().duration("native_delivery_wait", delivery_wait)
                try:
                    message = deserialize_message(payload, entry.message_type)
                    if revoked:
                        continue
                    recovery = self._recovery if hasattr(self, "_recovery") else None
                    before: object = (
                        self.node._motion_runtime.value if recovery is not None else None
                    )
                    entry.callback(message, info)
                    accepted: object = (
                        self.node._motion_runtime.value if recovery is not None else None
                    )
                    if (
                        recovery is not None
                        and isinstance(accepted, MotionRuntimeState)
                        and accepted is not before
                        and not revoked
                    ):
                        self._motion_report = SourceReport(
                            module_id="motion_stack",
                            reported_at=accepted.sampled_steady,
                            sequence=accepted.sequence,
                        )
                except (ValueError, TypeError, RuntimeError) as exc:
                    # An undecodable state could contain a latch edge. Do not
                    # skip it and let a later positive frame restore authority.
                    entry.invalidate()
                    with self._lock:
                        self._failed = True
                        self._failure_reason = f"payload on {entry.topic}: {exc}"
                        for packets in self._pending.values():
                            packets.clear()
                        self._pending.clear()
                        self._queued_bytes = 0
                        self._invalid.update(range(len(self.inputs)))
                    return

        recovery = self._recovery
        if recovery is not None and loop_sequence > self._loop_sent:
            result = recovery.submit(
                "health",
                reported_at=time.monotonic(),
                sequence=loop_sequence,
                sources=[] if self._motion_report is None else [self._motion_report],
            )
            if result is not None:
                self._loop_sent = loop_sequence

    def _permission(self) -> bool:
        recovery = self._recovery
        if recovery is None:
            raise RuntimeError("native recovery permission requires its registered provider")
        while not self._closed:
            future = recovery.submit("attempt")
            if future is not None:
                reply = future.result()
                if reply.ok and reply.permit is not None and reply.permit.allowed:
                    return not self._closed
            time.sleep(0.2)
        return False

    def _recover(self) -> bool:
        recovery = self._recovery
        if recovery is None:
            raise RuntimeError("native attempt recovery requires its registered provider")
        reason = self._failure_reason
        try:
            self._cleanup_attempt()
        except (OSError, RuntimeError, subprocess.TimeoutExpired):
            recovery.failure("cleanup unproven", cleanup_proven=False)
            return False
        if not recovery.failure(reason, cleanup_proven=True).ok:
            return False
        with self._lock:
            self._failed = False
            self._failure_reason = ""
            self._started_at = None
        return self._permission()

    def _cleanup_attempt(self) -> None:
        self._attempt_stopping = True
        if self._socket is not None:
            try:
                self._socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self._socket.close()
        if self._process is not None and self._process.poll() is None:
            if sys.platform == "linux":
                expected = self._process_identity
                current = identity(self._process.pid)
                if (
                    expected is None
                    or current.birth != expected.birth
                    or current.uid != expected.uid
                ):
                    raise OwnedCleanupBlocked("native child identity changed")
            self._process.terminate()
            try:
                self._process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait(timeout=1)
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=1)
            if self._thread.is_alive():
                raise RuntimeError("native reader remains alive")
        with self._lock:
            self._pending.clear()
            self._queued_bytes = 0
            self._invalid.update(range(len(self.inputs)))
            self._boot_id = ""
            self._last_receipt = float("-inf")
            self._last_loop_at = float("-inf")
            self._loop_sequence = self._loop_sent = 0
            self._probe_pending = None
            self._motion_report = None
            for entry in self.inputs:
                entry.barrier += 1
                entry.generation = 0
                entry.sequence = 0
        self._socket = None
        self._process = None
        self._process_identity = None
        self._attempt_stopping = False

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        recovery = self._recovery if hasattr(self, "_recovery") else None
        if recovery is not None:
            recovery.close()
        worker = self._recovery_worker if hasattr(self, "_recovery_worker") else None
        if worker is not None:
            worker.shutdown(wait=True, cancel_futures=True)
        self._cleanup_attempt()


def subscribe(
    node: Node,
    message_type: type[object],
    topic: str,
    callback: ReceiptCallback,
    *,
    writer: str,
    namespace: str = "/",
    qos: str = "sensor",
    invalidate: Callable[[], None],
    expired: ReceiptCallback | None = None,
) -> _Input:
    """Subscribe with bounded ordered delivery; expired hooks preserve negative edges only."""
    group = getattr(node, "_native_receipt_group", None)
    if group is None:
        group = NativeReceiptGroup(node)
        node._native_receipt_group = group
    if not isinstance(group, NativeReceiptGroup):
        raise TypeError("native receipt group is not the registered owner")
    return group.add(message_type, topic, writer, namespace, qos, callback, invalidate, expired)
