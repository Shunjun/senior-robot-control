"""Log source and dedicated cloud transport; neither awaits the control connection.


ROS /rosout is not wired here. This source records actual Python Agent events.
"""

import asyncio
import logging
import time
from collections.abc import AsyncIterator, Callable
from pathlib import Path
from typing import Protocol
from urllib.parse import urlsplit, urlunsplit

from pydantic import TypeAdapter
from senior_contracts.logs import (
    LOG_WIRE_BYTES,
    AgentLogClose,
    AgentLogFailure,
    AgentLogRequest,
    AgentLogSuccess,
    LogDownloadData,
    LogPage,
    LogRequest,
)
from senior_contracts.recovery import (
    ModuleRecoverySnapshot,
    ModuleRestartBody,
    ModuleRestartReceipt,
    ModuleRestartResult,
)

from vehicle_manager.settings.models import Level
from vehicle_manager.vehicle_logs.diagnostics import QueueCounter
from vehicle_manager.vehicle_logs.models import LogInput, LogQuery
from vehicle_manager.vehicle_logs.service import Action, VehicleLogService


def log_url(control_url: str) -> str:
    url = urlsplit(control_url)
    return urlunsplit((url.scheme, url.netloc, "/ws/agent/logs", "", ""))


class CloudLogGrants:
    """Opaque grants only received over the device's authenticated TLS cloud link.

    Cloud checks real session/device revocation at receipt, before each delivery,
    and while idle. Close/cancel revokes the local grant; payload has no auth bool.
    """

    def __init__(self) -> None:
        self.active: set[str] = set()

    async def require_vehicle(self, credential: str, vehicle_id: str, action: Action) -> None:
        if credential not in self.active:
            raise PermissionError("log transport grant expired")


class AgentLogHandler(logging.Handler):
    def __init__(self, service: VehicleLogService) -> None:
        super().__init__(logging.DEBUG)
        self.service = service

    def emit(self, record: logging.LogRecord) -> None:
        levels: dict[int, Level] = {
            10: "DEBUG",
            20: "INFO",
            30: "WARNING",
            40: "ERROR",
            50: "CRITICAL",
        }
        try:
            self.service.enqueue(
                LogInput(
                    level=levels.get(record.levelno, "INFO"),
                    module=record.name,
                    summary=record.getMessage()[:512],
                    source_utc=record.created,
                    fields={
                        "event": getattr(record, "event", "agent_log"),
                        "request_type": getattr(record, "request_type", None),
                        "result": getattr(record, "result", None),
                    },
                    request_id=getattr(record, "request_id", None),
                    task_id=getattr(record, "task_id", None),
                )
            )
        except Exception:
            # A logging source must never break its control caller or recursively log.
            return


class LogSocket(Protocol):
    def __aiter__(self) -> AsyncIterator[str | bytes]: ...
    async def send(self, raw: str) -> None: ...


class AgentLogConnection:
    def __init__(
        self,
        service: VehicleLogService,
        grants: CloudLogGrants,
        *,
        lock_factory: Callable[[str], asyncio.Lock],
        counter_factory: Callable[[str, int], QueueCounter],
    ) -> None:
        self._lock_factory, self._counter_factory = lock_factory, counter_factory
        self.service, self.grants = service, grants
        self.connected = False

    async def serve(self, socket: LogSocket) -> None:
        pending: dict[str, asyncio.Task[None]] = {}
        send_lock = self._lock_factory("agent.logs_send_wait")
        counter = self._counter_factory("agent.logs_requests", 32)

        async def run(client: str, request: LogRequest) -> None:
            subscription = None

            query = LogQuery(
                after=request.query.after,
                limit=request.query.limit,
                levels=request.query.levels,
                module=request.query.module,
                request_id=request.query.request_id,
                task_id=request.query.task_id,
                since_utc=request.query.since_utc,
                until_utc=request.query.until_utc,
            )

            async def send(data: LogPage | LogDownloadData) -> None:
                async with send_lock:
                    raw = await asyncio.to_thread(
                        AgentLogSuccess(client=client, ok=True, data=data).model_dump_json
                    )
                    await asyncio.wait_for(socket.send(raw), 5)

            try:
                if request.action == "follow":
                    subscription = await self.service.follow(client, self.service.vehicle_id, query)
                    while True:
                        await send(await subscription.next_page())
                elif request.action == "download":
                    page = await self.service.download(client, self.service.vehicle_id, query)
                    await send(
                        LogDownloadData(
                            data=page.data.decode("utf-8"),
                            next_cursor=page.next_cursor,
                            has_more=page.has_more,
                            gaps=list(page.gaps),
                        )
                    )
                else:
                    result = await self.service.query(client, self.service.vehicle_id, query)
                    await send(result)
            except (ValueError, RuntimeError, PermissionError):
                async with send_lock:
                    await socket.send(
                        AgentLogFailure(client=client, ok=False, data=None).model_dump_json()
                    )
            finally:
                if subscription:
                    await subscription.close()
                self.grants.active.discard(client)

        self.connected = True
        try:
            async for raw in socket:
                if len(raw) > LOG_WIRE_BYTES:
                    raise ValueError("log request too large")
                frame = TypeAdapter(AgentLogRequest | AgentLogClose).validate_json(raw)
                client = frame.client
                if not isinstance(client, str) or len(client) != 32:
                    raise ValueError("invalid log grant")
                if isinstance(frame, AgentLogClose):
                    self.grants.active.discard(client)
                    task = pending.pop(client, None)
                    if task:
                        task.cancel()
                        await asyncio.gather(task, return_exceptions=True)
                    continue
                for key, task in list(pending.items()):
                    if task.done():
                        task.result()
                        pending.pop(key)
                if client in pending or len(pending) >= 32:
                    raise ValueError("log operation quota")
                request = frame
                self.grants.active.add(client)
                token = object()
                counter.enqueue(token, time.monotonic())

                async def counted(
                    client: str = client, request: LogRequest = request, token: object = token
                ) -> None:
                    counter.start(token, time.monotonic())
                    try:
                        await run(client, request)
                    finally:
                        counter.finish(token, time.monotonic())

                pending[client] = asyncio.create_task(counted())
        finally:
            self.connected = False
            self.grants.active.clear()
            for task in pending.values():
                task.cancel()
            await asyncio.gather(*pending.values(), return_exceptions=True)

    async def run(self, url: str, token: str) -> None:
        from websockets.asyncio.client import connect

        while True:
            try:
                async with connect(
                    log_url(url),
                    additional_headers={"Authorization": f"Bearer {token}"},
                    open_timeout=5,
                    close_timeout=1,
                    max_size=LOG_WIRE_BYTES,
                    max_queue=4,
                ) as socket:
                    await self.serve(socket)
            except asyncio.CancelledError:
                raise
            except Exception:
                # Independent best effort logs never fail the control supervisor.
                await asyncio.sleep(1)


class ServiceModuleRecovery:
    """Independent typed management port; the log socket remains read-only."""

    def __init__(self, path: "Path") -> None:
        self.path = path

    async def status(self) -> ModuleRecoverySnapshot:
        from vehicle_core.ipc import IpcClient, IpcError
        from vehicle_core.ipc_models import IpcFailure
        from vehicle_core.service_messages import ModuleStatusRequest, ServiceClient

        client = ServiceClient(IpcClient(self.path, timeout_ms=1500))
        try:
            reply = await client.module_status(ModuleStatusRequest(v=1))
            if isinstance(reply, IpcFailure):
                raise IpcError("module management unavailable")
            return reply.data
        finally:
            await client.transport.close()

    async def restart(self, body: ModuleRestartBody) -> ModuleRestartReceipt:
        from vehicle_core.ipc import IpcClient, IpcError
        from vehicle_core.ipc_models import IpcFailure
        from vehicle_core.service_messages import ModuleRestartRequest, ServiceClient

        client = ServiceClient(IpcClient(self.path, timeout_ms=1500))
        try:
            reply = await client.module_restart(ModuleRestartRequest(v=1, body=body))
            if isinstance(reply, IpcFailure):
                raise IpcError("module management unavailable")
            return reply.data
        finally:
            await client.transport.close()

    async def result(self, restart_id: str) -> ModuleRestartResult:
        from vehicle_core.ipc import IpcClient, IpcError
        from vehicle_core.ipc_models import IpcFailure
        from vehicle_core.service_messages import ModuleResultRequest, ServiceClient

        client = ServiceClient(IpcClient(self.path, timeout_ms=1500))
        try:
            reply = await client.module_result(ModuleResultRequest(v=1, restart_id=restart_id))
            if isinstance(reply, IpcFailure):
                raise IpcError("module management unavailable")
            return reply.data
        finally:
            await client.transport.close()


async def monitor_camera_recovery(port: ServiceModuleRecovery) -> None:
    """Observe actual frames only while capture is demanded; never acquire a lease."""
    from senior_sensor_ingress.ros_video import RosCameraSource

    from vehicle_core.image_frame import ImageFrame
    from vehicle_core.ipc import IpcClient, IpcError
    from vehicle_core.recovery_transport import ProviderRequest
    from vehicle_manager.media.camera_demand import MODULE_IDS, CompressionHealthObserver

    source = None
    compression = None
    sequence = 0

    async def report(request: ProviderRequest) -> None:
        client = IpcClient(port.path, timeout_ms=1000)
        try:
            await client.exchange(request)
        finally:
            await client.close()

    try:
        while True:
            try:
                snapshot = await port.status()
                compressed = any(
                    row.module_id in {"camera_jpeg", "camera_depth_compressed"}
                    and row.phase in {"starting", "healthy"}
                    for row in snapshot.modules
                )
                if compressed and compression is None:
                    compression = CompressionHealthObserver()
                elif not compressed and compression is not None:
                    await compression.close()
                    compression = None
                if compression is not None:
                    for sample in compression.take():
                        await report(
                            ProviderRequest(
                                v=1,
                                type="module.camera.frame",
                                action="health",
                                module_id=MODULE_IDS[sample.component],
                                service_run_id=snapshot.service_run_id,
                                claim="0" * 32,
                                sampled_at=sample.sampled_at,
                                sequence=sample.sequence,
                            )
                        )
                capture = next(row for row in snapshot.modules if row.module_id == "camera_capture")
                if capture.phase not in {"starting", "healthy"}:
                    if source is not None:
                        await source.close()
                        source = None
                    await asyncio.sleep(0.5)
                    continue
                if source is None:
                    source = RosCameraSource("/camera/color/image_raw", frame_factory=ImageFrame)
                frame = await source.next_frame(0.1)
                if frame is None:
                    continue
                sequence += 1
                await report(
                    ProviderRequest(
                        v=1,
                        type="module.camera.frame",
                        action="health",
                        module_id="camera_capture",
                        service_run_id=snapshot.service_run_id,
                        claim="0" * 32,
                        sampled_at=time.monotonic() - (time.time() - frame.stamp),
                        sequence=sequence,
                    )
                )
            except (OSError, IpcError, ValueError):
                await asyncio.sleep(1)
    finally:
        if source is not None:
            await source.close()
        if compression is not None:
            await compression.close()
