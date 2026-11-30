"""Shared camera leases; capture stays whole while optional compression is independent."""

import asyncio
import logging
import time
from collections.abc import Awaitable, Callable

from pydantic import ValidationError

from vehicle_core.ipc_models import IpcFailure, IpcSuccess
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


class CameraDemand:
    """One service owns all camera children; consumer tokens own only their demands."""

    def __init__(
        self,
        *,
        start: Callable[[str], Awaitable[asyncio.subprocess.Process]],
        stop: Callable[[asyncio.subprocess.Process], Awaitable[None]],
        ready: asyncio.Event | None = None,
        lease_seconds: float = LEASE_SECONDS,
    ) -> None:
        self._start = start
        self._stop = stop
        self._ready = ready
        self._lease_seconds = lease_seconds
        self._leases: dict[str, tuple[float, frozenset[str]]] = {}
        self._children: dict[str, asyncio.subprocess.Process] = {}
        self._retry_at: dict[str, float] = {}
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

    async def run(self) -> None:
        try:
            while not self._closing:
                self._wake.clear()
                now = time.monotonic()
                self._leases = {key: lease for key, lease in self._leases.items() if lease[0] > now}
                wanted = set().union(*(lease[1] for lease in self._leases.values()))
                if self._ready is not None and not self._ready.is_set():
                    wanted.clear()
                # Stop dependent processors first. Capture is never restarted on consumer changes.
                for name in reversed(COMPONENTS):
                    child = self._children.get(name)
                    if child is not None and (name not in wanted or child.returncode is not None):
                        await self._stop(child)
                        del self._children[name]
                        self._retry_at[name] = time.monotonic() + 2 if name in wanted else 0
                for name in COMPONENTS:
                    if self._closing:
                        break
                    if name not in wanted or name in self._children:
                        continue
                    if name != "capture" and "capture" not in self._children:
                        continue
                    if time.monotonic() < self._retry_at.get(name, 0):
                        continue
                    try:
                        self._children[name] = await self._start(name)
                    except (OSError, ValueError):
                        logger.warning("camera component %s unavailable", name, exc_info=True)
                        self._retry_at[name] = time.monotonic() + 2
                try:
                    await asyncio.wait_for(self._wake.wait(), min(0.25, self._lease_seconds / 2))
                except asyncio.TimeoutError:
                    pass
        finally:
            try:
                for name in reversed(COMPONENTS):
                    child = self._children.pop(name, None)
                    if child is not None:
                        await self._stop(child)
            finally:
                self._finished.set()

    async def close(self) -> None:
        self._closing = True
        self._leases.clear()
        self._wake.set()
        await self._finished.wait()
