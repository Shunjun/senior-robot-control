"""Shared camera leases; capture stays whole while optional compression is independent."""

import asyncio
import importlib
import logging
import time
from collections.abc import Awaitable, Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Literal, Protocol

from pydantic import ValidationError
from senior_contracts.recovery import RecoveryModuleId

from vehicle_core.ipc_models import IpcFailure, IpcSuccess
from vehicle_core.module_recovery import RecoveryLedger, ServiceProgress
from vehicle_core.owned_processes import OwnedCleanupBlocked
from vehicle_core.service_messages import (
    CAMERA_REQUEST,
    CameraAcquireRequest,
    CameraReleaseRequest,
    CameraRenewRequest,
    CameraRequest,
)

logger = logging.getLogger(__name__)
CAPABILITIES = frozenset({"color", "depth", "ir", "point_cloud", "jpeg", "depth_compressed"})
COMPONENTS = ("capture", "jpeg", "depth_compressed")
LEASE_SECONDS = 12.0
MODULE_IDS: dict[str, RecoveryModuleId] = {
    "capture": "camera_capture",
    "jpeg": "camera_jpeg",
    "depth_compressed": "camera_depth_compressed",
}


class CameraDemand:
    """One service owns all camera children; consumer tokens own only their demands."""

    def __init__(
        self,
        *,
        start: Callable[[str], Awaitable[asyncio.subprocess.Process]],
        stop: Callable[[asyncio.subprocess.Process], Awaitable[None]],
        ready: asyncio.Event | None = None,
        lease_seconds: float = LEASE_SECONDS,
        recovery: RecoveryLedger | None = None,
        probe: Callable[[RecoveryModuleId], Awaitable[bool | None]] | None = None,
    ) -> None:
        # //Compatible: standalone/simulation callers keep injected ownership.
        # The managed service always supplies its private ledger.
        self._recovery = recovery
        self._probe = probe
        self._started: dict[str, float] = {}
        self._start = start
        self._stop = stop
        self._ready = ready
        self._lease_seconds = lease_seconds
        self._leases: dict[str, tuple[float, frozenset[str]]] = {}
        self._children: dict[str, asyncio.subprocess.Process] = {}
        self._retry_at: dict[str, float] = {}
        self._cleanup_blocked: set[str] = set()
        self._wake = asyncio.Event()
        self._closing = False
        self._finished = asyncio.Event()

    def lease(self, request: CameraRequest) -> IpcSuccess | IpcFailure:
        token = request.token
        if self._closing or not isinstance(token, str) or not 1 <= len(token) <= 128:
            return IpcFailure(v=1, error="invalid_camera_lease")
        if isinstance(request, CameraAcquireRequest):
            requested = ["color"] if request.capabilities is None else request.capabilities
            if (
                not isinstance(requested, list)
                or not requested
                or any(not isinstance(item, str) or item not in CAPABILITIES for item in requested)
            ):
                return IpcFailure(v=1, error="invalid_camera_capabilities")
            if token not in self._leases and len(self._leases) >= 64:
                return IpcFailure(v=1, error="camera_consumers_full")
            resources = frozenset({"capture", *(set(requested) & {"jpeg", "depth_compressed"})})
            self._leases[token] = (time.monotonic() + self._lease_seconds, resources)
        elif isinstance(request, CameraRenewRequest):
            existing = self._leases.get(token)
            if existing is None or existing[0] <= time.monotonic():
                return IpcFailure(v=1, error="camera_lease_expired")
            self._leases[token] = (time.monotonic() + self._lease_seconds, existing[1])
        elif isinstance(request, CameraReleaseRequest):
            self._leases.pop(token, None)
        else:
            return IpcFailure(v=1, error="unsupported")
        self._wake.set()
        return IpcSuccess(v=1)

    def request(self, kind: str, token: object, capabilities: object = None) -> dict[str, object]:
        # //Compatible: old direct consumers keep their unversioned business result.
        if self._closing or not isinstance(token, str) or not 1 <= len(token) <= 128:
            return IpcFailure(v=1, error="invalid_camera_lease").model_dump(exclude={"v"})
        if kind not in {"camera.acquire", "camera.renew", "camera.release"}:
            return IpcFailure(v=1, error="unsupported").model_dump(exclude={"v"})
        try:
            raw = {"v": 1, "type": kind, "token": token}
            if kind == "camera.acquire":
                raw["capabilities"] = capabilities
            request = CAMERA_REQUEST.validate_python(raw)
        except ValidationError:
            error = (
                "invalid_camera_capabilities"
                if kind == "camera.acquire"
                else "invalid_camera_lease"
            )
            return IpcFailure(v=1, error=error).model_dump(exclude={"v"})
        return self.lease(request).model_dump(exclude={"v"})

    def record_frame(
        self,
        reported_at: float,
        sequence: int,
        component: str = "capture",
        *,
        owner_epoch: int,
    ) -> None:
        now = time.monotonic()
        if (
            component not in self._children
            or component in self._cleanup_blocked
            or reported_at < self._started.get(component, now)
        ):
            return
        if self._recovery is not None:
            module = MODULE_IDS[component]
            if owner_epoch != self._recovery.state(module).owner_epoch:
                return
            self._recovery.healthy(
                module,
                f"camera:{component}",
                now=now,
                reported_at=reported_at,
                sequence=sequence,
            )

    def _block_cleanup(self, name: str) -> None:
        if name in self._cleanup_blocked:
            return
        self._cleanup_blocked.add(name)
        if self._recovery is not None:
            self._recovery.failed(
                MODULE_IDS[name],
                f"camera:{name}",
                "cleanup unproven",
                now=time.monotonic(),
                cleanup_proven=False,
            )

    async def run(self) -> None:
        probes: dict[str, tuple[asyncio.Future[bool | None], ServiceProgress | None, int]] = {}
        try:
            while not self._closing:
                self._wake.clear()
                now = time.monotonic()
                self._leases = {key: lease for key, lease in self._leases.items() if lease[0] > now}
                wanted = set().union(*(lease[1] for lease in self._leases.values()))
                if self._ready is not None and not self._ready.is_set():
                    wanted.clear()
                if self._recovery is not None:
                    for name in COMPONENTS:
                        if name not in wanted and name not in self._children:
                            self._recovery.waiting(MODULE_IDS[name], "waiting for video")
                # Stop dependent processors first. Capture is never restarted on consumer changes.
                for name in reversed(COMPONENTS):
                    child = self._children.get(name)
                    unresponsive = False
                    dependency_lost = name != "capture" and (
                        "capture" not in self._children or "capture" in self._cleanup_blocked
                    )
                    eligible = (
                        child is not None
                        and child.returncode is None
                        and name in wanted
                        and name not in self._cleanup_blocked
                        and not dependency_lost
                    )
                    pending = probes.get(name)
                    if eligible and self._recovery is not None and self._probe is not None:
                        module = MODULE_IDS[name]
                        owner = f"camera:{name}"
                        baseline = self._recovery.progress(module)
                        if pending is not None and pending[0].done():
                            probe, before, epoch = probes.pop(name)
                            responsive = probe.result()
                            if baseline is before and self._recovery.owner_active(
                                module, owner, epoch
                            ):
                                if responsive:
                                    self._recovery.confirmed_response(
                                        module, owner, now=time.monotonic()
                                    )
                                unresponsive = before is not None and responsive is False
                        elif pending is None and (
                            baseline is None
                            or self._recovery.probe_required(module, owner, now=now)
                        ):
                            probe = asyncio.ensure_future(self._probe(module))
                            probe.add_done_callback(lambda _: self._wake.set())
                            probes[name] = (
                                probe,
                                baseline,
                                self._recovery.state(module).owner_epoch,
                            )
                    if child is not None and (
                        name not in wanted
                        or name in self._cleanup_blocked
                        or child.returncode is not None
                        or unresponsive
                        or dependency_lost
                    ):
                        dropped = probes.pop(name, None)
                        if dropped is not None:
                            dropped[0].cancel()
                            await asyncio.gather(dropped[0], return_exceptions=True)
                        try:
                            await self._stop(child)
                        except (OSError, RuntimeError):
                            self._block_cleanup(name)
                            # Keep the child and service proof for another bounded
                            # cleanup attempt; siblings and management stay alive.
                            continue
                        del self._children[name]
                        self._started.pop(name, None)
                        was_blocked = name in self._cleanup_blocked
                        self._cleanup_blocked.discard(name)
                        if self._recovery is not None:
                            if was_blocked:
                                self._recovery.provider_lost(MODULE_IDS[name], cleanup_proven=True)
                            elif name not in wanted or dependency_lost:
                                self._recovery.idle(MODULE_IDS[name], f"camera:{name}")
                            else:
                                self._recovery.failed(
                                    MODULE_IDS[name],
                                    f"camera:{name}",
                                    "service did not respond" if unresponsive else "camera stopped",
                                    now=time.monotonic(),
                                )
                        self._retry_at[name] = time.monotonic() + 2 if name in wanted else 0
                for name in COMPONENTS:
                    if self._closing:
                        break
                    if name not in wanted or name in self._children:
                        continue
                    if name != "capture" and (
                        "capture" not in self._children or "capture" in self._cleanup_blocked
                    ):
                        if self._recovery is not None:
                            self._recovery.waiting(MODULE_IDS[name], "waiting for capture")
                        continue
                    if time.monotonic() < self._retry_at.get(name, 0):
                        continue
                    if self._recovery is not None:
                        permit = self._recovery.attempt(
                            MODULE_IDS[name], f"camera:{name}", now=time.monotonic()
                        )
                        if not permit.allowed:
                            continue
                    try:
                        self._children[name] = await self._start(name)
                        self._started[name] = time.monotonic()
                    except OwnedCleanupBlocked:
                        if self._recovery is not None:
                            self._recovery.failed(
                                MODULE_IDS[name],
                                f"camera:{name}",
                                "owner birth unproven",
                                now=time.monotonic(),
                                cleanup_proven=False,
                            )
                    except (OSError, ValueError):
                        logger.warning("camera component %s unavailable", name, exc_info=True)
                        self._retry_at[name] = time.monotonic() + 2
                        if self._recovery is not None:
                            self._recovery.failed(
                                MODULE_IDS[name],
                                f"camera:{name}",
                                "camera spawn failed",
                                now=time.monotonic(),
                            )
                try:
                    await asyncio.wait_for(self._wake.wait(), min(0.25, self._lease_seconds / 2))
                except asyncio.TimeoutError:
                    pass
        finally:
            try:
                for probe, _, _ in probes.values():
                    probe.cancel()
                await asyncio.gather(*(row[0] for row in probes.values()), return_exceptions=True)
                for name in reversed(COMPONENTS):
                    child = self._children.get(name)
                    if child is None:
                        continue
                    try:
                        # Service stop normally has a ten-second owned-tree budget.
                        # Bound each final attempt and try all siblings even if one fails.
                        await asyncio.wait_for(self._stop(child), 12)
                    except (OSError, RuntimeError, asyncio.TimeoutError):
                        self._block_cleanup(name)
                        logger.error(
                            "camera %s shutdown cleanup remains unproven", name, exc_info=True
                        )
                        continue
                    del self._children[name]
                    if name in self._cleanup_blocked and self._recovery is not None:
                        self._recovery.provider_lost(MODULE_IDS[name], cleanup_proven=True)
                    self._cleanup_blocked.discard(name)
            finally:
                self._finished.set()

    async def close(self) -> None:
        self._closing = True
        self._leases.clear()
        self._wake.set()
        await self._finished.wait()


CompressionComponent = Literal["jpeg", "depth_compressed"]


@dataclass(frozen=True)
class CompressionSample:
    component: CompressionComponent
    reported_at: float
    sequence: int


class _RosStamp(Protocol):
    sec: int
    nanosec: int


class _RosHeader(Protocol):
    stamp: _RosStamp


class _CompressedMessage(Protocol):
    header: _RosHeader
    format: str
    data: Sequence[int]


class CompressionHealthObserver:
    """Demand-free observation of the two explicitly named image_transport writers."""

    def __init__(self) -> None:
        import threading

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._samples: dict[CompressionComponent, CompressionSample] = {}
        self._thread = threading.Thread(
            target=self._run, name="camera-compression-health", daemon=True
        )
        self._thread.start()

    def take(self) -> list[CompressionSample]:
        with self._lock:
            samples = list(self._samples.values())
            self._samples.clear()
            return samples

    def _run(self) -> None:
        # Optional ROS SDK APIs are dynamic at this adapter boundary only;
        # callbacks and recovery samples retain their explicit typed contracts.
        rclpy = importlib.import_module("rclpy")
        motion = importlib.import_module("senior_sensor_ingress.ros_lifecycle")
        Context = importlib.import_module("rclpy.context").Context
        qos_profile_sensor_data = importlib.import_module("rclpy.qos").qos_profile_sensor_data
        CompressedImage = importlib.import_module("sensor_msgs.msg").CompressedImage

        context = Context()
        rclpy.init(args=[], context=context)
        node = rclpy.create_node("senior_compression_health", context=context)
        executor = motion.MotionExecutor(context=context)
        executor.add_node(node)
        stamps: dict[CompressionComponent, int] = {}
        try:
            definitions: tuple[tuple[CompressionComponent, str, str], ...] = (
                ("jpeg", "/camera/color/image_raw/compressed", "republish_color_compressed"),
                (
                    "depth_compressed",
                    "/camera/depth/image_raw/compressedDepth",
                    "republish_depth_compressed",
                ),
            )

            def receive_for(
                component: CompressionComponent, topic: str, writer: str
            ) -> Callable[[_CompressedMessage, Mapping[str, Sequence[int]]], None]:
                def receive(message: _CompressedMessage, info: Mapping[str, Sequence[int]]) -> None:
                    endpoints = node.get_publishers_info_by_topic(topic)
                    gid = bytes(info.get("publisher_gid", ()))
                    if (
                        not gid
                        or len(endpoints) != 1
                        or endpoints[0].node_name != writer
                        or endpoints[0].node_namespace != "/"
                        or bytes(endpoints[0].endpoint_gid) != gid
                    ):
                        return
                    stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
                    if stamp <= stamps.get(component, 0):
                        return
                    payload = bytes(message.data)
                    if not 8 <= len(payload) <= 8 * 1024 * 1024:
                        return
                    if component == "jpeg":
                        valid = payload[:2] == b"\xff\xd8" and payload[-2:] == b"\xff\xd9"
                    else:
                        valid = (
                            "compressedDepth" in message.format
                            and payload[12:20] == b"\x89PNG\r\n\x1a\n"
                        )
                    if not valid:
                        return
                    stamps[component] = stamp
                    with self._lock:
                        self._samples[component] = CompressionSample(
                            component, time.monotonic(), stamp
                        )

                motion.with_dds_info(receive)
                return receive

            for component, topic, writer in definitions:
                node.create_subscription(
                    CompressedImage,
                    topic,
                    receive_for(component, topic, writer),
                    qos_profile_sensor_data,
                )
            while not self._stop.is_set():
                executor.spin_once(timeout_sec=0.1)
        finally:
            executor.shutdown(timeout_sec=1)
            node.destroy_node()
            context.try_shutdown()

    async def close(self) -> None:
        self._stop.set()
        await asyncio.to_thread(self._thread.join, 2)
        if self._thread.is_alive():
            raise RuntimeError("compression observer has not stopped")
