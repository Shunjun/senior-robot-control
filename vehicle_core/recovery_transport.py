"""Narrow recovery protocol; Linux peer proof and bounded background provider work."""

from __future__ import annotations

import asyncio
import contextvars
import os
import socket
import struct
import threading
import time
import uuid
from collections.abc import Awaitable, Callable
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path
from typing import Literal

from pydantic import Field, TypeAdapter
from senior_contracts.json_types import JsonObject
from senior_contracts.wire import RecoveryModuleId, StrictModel

from vehicle_core.ipc import IpcClient, IpcError, IpcServer
from vehicle_core.ipc_models import IpcFailure, IpcRequest, IpcSuccess
from vehicle_core.module_recovery import AttemptPermit
from vehicle_core.owned_processes import ProcessIdentity, identity
from vehicle_core.service_messages import ModuleRestartRequest as ModuleRestartRequest
from vehicle_core.service_messages import ModuleResultRequest as ModuleResultRequest
from vehicle_core.service_messages import ModuleStatusRequest as ModuleStatusRequest

PROVIDER_TIMEOUT_S = 1.0

SERVICE_PATH = "SENIOR_RECOVERY_SOCKET"
SERVICE_RUN = "SENIOR_RECOVERY_RUN"
_peer: contextvars.ContextVar[ProcessIdentity | None] = contextvars.ContextVar(
    "recovery_peer", default=None
)


class RecoveryIpcServer(IpcServer):
    """Preserve the 8192-byte IPC protocol while binding handlers to real peers."""

    def __init__(
        self,
        path: Path,
        handler: Callable[[JsonObject], Awaitable[JsonObject]] | None = None,
        *,
        recovery_handler: Callable[[object], Awaitable[IpcSuccess | IpcFailure | ProviderReply]]
        | None = None,
        replace_existing: bool = True,
    ) -> None:
        if recovery_handler is not None:
            if handler is not None:
                raise ValueError("choose one recovery handler")
            handler = recovery_codec(recovery_handler)
        # //Compatible: old injected recovery transports retain their handler signature.
        super().__init__(path, handler, replace_existing=replace_existing)

    async def _serve(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        if len(self._connections) >= 128:
            writer.close()
            return
        peer = None
        transport_socket = writer.get_extra_info("socket")
        if transport_socket is not None and hasattr(socket, "SO_PEERCRED"):
            pid, uid, _gid = struct.unpack(
                "3i", transport_socket.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
            )
            try:
                candidate = identity(pid)
                if candidate.uid == uid == os.getuid():
                    peer = candidate
            except (OSError, ValueError, IndexError):
                pass
        token = _peer.set(peer)
        try:
            await super()._serve(reader, writer)
        finally:
            _peer.reset(token)


def peer_identity() -> ProcessIdentity:
    peer = _peer.get()
    if peer is None or identity(peer.pid).birth != peer.birth:
        raise ValueError("provider peer cannot be proven")
    return peer


def provider_entry_allowed(module: RecoveryModuleId, peer: ProcessIdentity) -> bool:
    """Grant fixed targets to their actual installed owners, not every sibling process."""
    try:
        arguments = (Path("/proc") / str(peer.pid) / "cmdline").read_bytes().split(b"\0")
        words = [value.decode("utf-8") for value in arguments if value]
    except (OSError, UnicodeError):
        return False
    names = {Path(word).name for word in words}
    if module == "sensor_receiver":
        return "safety_node" in names
    if module in {"motion_receiver", "adapter"}:
        return (
            "senior_robot.agent_adapter" in words
            or "agent_adapter" in names
            or any(
                words[index] == "-c"
                and words[index + 1] == "from senior_robot.agent_adapter import main; main()"
                for index in range(len(words) - 1)
            )
        )
    if module in {"chassis_driver", "lidar_driver"}:
        if "senior_robot.vendor_launch" not in words:
            return False
        marker = words.index("senior_robot.vendor_launch")
        tail = words[marker + 1 :]
        if len(tail) < 2 or tail[0] != "--":
            return False
        executable = Path(tail[1]).name
        return (
            executable == "wheeltec_robot_node"
            if module == "chassis_driver"
            else executable in {"lslidar_driver_node", "ldlidar", "rplidar_node"}
        )
    return False


ProviderAction = Literal[
    "attempt",
    "failed",
    "health",
    "progress",
    "ready",
    "responsive",
    "waiting",
    "poll",
    "probe.wait",
    "retire",
    "claim",
    "settle",
    "resource",
    "owned",
    "owned.release",
    "release",
]


class ResourceProof(StrictModel):
    pid: int = Field(ge=1, le=2**31 - 1)
    birth: int = Field(ge=1, le=2**64 - 1)
    group: int = Field(ge=1, le=2**31 - 1)


class SourceReport(StrictModel):
    module_id: Literal["chassis_driver", "lidar_driver", "motion_stack"]
    reported_at: float
    sequence: int = Field(ge=0)


class ProviderRequest(IpcRequest):
    type: Literal["module.provider", "module.camera.frame"] = "module.provider"
    action: ProviderAction
    module_id: RecoveryModuleId
    service_run_id: str = Field(min_length=1, max_length=32)
    claim: str = Field(min_length=32, max_length=32)
    owner_epoch: int = Field(default=0, ge=0)
    attempt_sequence: int = Field(default=0, ge=0, le=2**53 - 1)
    reason: str = Field(default="", max_length=24)
    cleanup_proven: bool = False
    permanent: bool = False
    automatic_replay: bool = True
    reported_at: float = 0.0
    sequence: int = Field(default=0, ge=0)
    probe_token: int = Field(default=0, ge=0, le=2**53 - 1)
    sources: list[SourceReport] = Field(default_factory=list, max_length=2)
    resource: ResourceProof | None = None


class ProviderReply(StrictModel):
    v: Literal[1] = 1
    ok: bool
    permit: AttemptPermit | None = None
    probe_token: int = Field(default=0, ge=0, le=2**53 - 1)
    probe_failed: bool = False
    error: str | None = Field(default=None, max_length=64)


_RECOVERY_JSON = TypeAdapter(JsonObject)


def recovery_codec(
    handler: Callable[[object], Awaitable[IpcSuccess | IpcFailure | ProviderReply]],
) -> Callable[[JsonObject], Awaitable[JsonObject]]:
    """Serialize fixed versioned results only at the legacy/injected codec boundary."""

    async def encode_reply(message: JsonObject) -> JsonObject:
        reply = await handler(message)
        return _RECOVERY_JSON.validate_python(reply.model_dump(mode="json"))

    return encode_reply


class RecoveryProviderClient:
    """One bounded worker per actual owner, with no blocking RPC in ROS callbacks.

    The permission future is consumed by the resource owner; cancel/close discards
    late permission. Only that owner may spawn, and only after old cleanup joins.
    """

    def __init__(
        self, module: RecoveryModuleId, *, path: Path | None = None, run_id: str | None = None
    ) -> None:
        configured = os.environ.get(SERVICE_PATH)
        self.path = path if path is not None else Path(configured) if configured else None
        self.run_id = run_id or os.environ.get(SERVICE_RUN, "")
        self.module, self.claim = module, uuid.uuid4().hex
        self.epoch = 0
        self._closed = False
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix=f"recovery-{module}")
        self._pending: Future[ProviderReply] | None = None
        self._lock = threading.Lock()
        self._attempt_lock = threading.Lock()
        self._sequence = 0
        self._unsettled: ProviderRequest | None = None

    def _settlement(self) -> ProviderRequest:
        pending = self._unsettled
        assert pending is not None
        return ProviderRequest(
            v=1,
            action="settle",
            module_id=self.module,
            claim=self.claim,
            service_run_id=self.run_id,
            owner_epoch=pending.owner_epoch,
            attempt_sequence=pending.attempt_sequence,
        )

    def _accept_settlement(self, reply: ProviderReply) -> bool:
        if not reply.ok:
            return False
        if reply.permit is not None:
            self.epoch = reply.permit.owner_epoch
        self._unsettled = None
        return True

    async def _exchange(self, body: ProviderRequest) -> ProviderReply:
        assert self.path is not None
        client = IpcClient(self.path, timeout_ms=int(PROVIDER_TIMEOUT_S * 1000))
        try:
            return ProviderReply.model_validate(await client.exchange(body))
        finally:
            await client.close()

    async def _settle(self) -> bool:
        try:
            return self._accept_settlement(await self._exchange(self._settlement()))
        except (OSError, IpcError, ValueError):
            # Keep the exact sequence for the next call; no new attempt may pass it.
            return False

    async def request(
        self,
        action: ProviderAction,
        *,
        reason: str = "",
        cleanup_proven: bool = False,
        permanent: bool = False,
        automatic_replay: bool = True,
        reported_at: float = 0.0,
        sequence: int = 0,
        probe_token: int = 0,
        resource: ResourceProof | None = None,
    ) -> ProviderReply:
        if action == "attempt" and not self._attempt_lock.acquire(blocking=False):
            return ProviderReply(ok=False, error="attempt already pending")
        try:
            return await self._request(
                action,
                reason=reason,
                cleanup_proven=cleanup_proven,
                permanent=permanent,
                automatic_replay=automatic_replay,
                reported_at=reported_at,
                sequence=sequence,
                probe_token=probe_token,
                resource=resource,
            )
        finally:
            if action == "attempt":
                self._attempt_lock.release()

    async def _request(
        self,
        action: ProviderAction,
        *,
        reason: str = "",
        cleanup_proven: bool = False,
        permanent: bool = False,
        automatic_replay: bool = True,
        reported_at: float = 0.0,
        sequence: int = 0,
        probe_token: int = 0,
        resource: ResourceProof | None = None,
    ) -> ProviderReply:
        if self._closed or self.path is None or not self.run_id:
            return ProviderReply(ok=False, error="recovery service unavailable")
        if action == "attempt":
            if self._unsettled is not None and not await self._settle():
                return ProviderReply(ok=False, error="attempt settlement unavailable")
            self._sequence += 1
        body = ProviderRequest(
            v=1,
            action=action,
            module_id=self.module,
            claim=self.claim,
            service_run_id=self.run_id,
            owner_epoch=self.epoch,
            attempt_sequence=self._sequence if action == "attempt" else 0,
            reason=reason[:24],
            cleanup_proven=cleanup_proven,
            permanent=permanent,
            automatic_replay=automatic_replay,
            reported_at=reported_at,
            sequence=sequence,
            probe_token=probe_token,
            resource=resource,
        )

        if action != "attempt":
            return await self._exchange(body)
        self._unsettled = body
        operation = asyncio.create_task(self._exchange(body))
        try:
            reply = await asyncio.shield(operation)
        except asyncio.CancelledError:
            # Never deliver this permit to a canceled owner. Join the exchange,
            # then settle the precise grant (or tombstone a request not yet seen).
            try:
                await operation
            except (OSError, IpcError, ValueError):
                pass
            await self._settle()
            raise
        except (OSError, IpcError, ValueError):
            await self._settle()
            return ProviderReply(ok=False, error="attempt reply unavailable")
        if not reply.ok or reply.permit is None or self._closed:
            await self._settle()
            return ProviderReply(ok=False, error="attempt reply unavailable")
        self._unsettled = None
        if reply.permit.allowed:
            self.epoch = reply.permit.owner_epoch
        return reply

    def _exchange_blocking(self, request: ProviderRequest) -> ProviderReply:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            deadline = time.monotonic() + PROVIDER_TIMEOUT_S
            connection.settimeout(PROVIDER_TIMEOUT_S)
            connection.connect(str(self.path))
            connection.settimeout(max(0.001, deadline - time.monotonic()))
            raw = request.model_dump_json().encode()
            connection.sendall(struct.pack(">I", len(raw)) + raw)

            def read(size: int) -> bytes:
                result = bytearray()
                while len(result) < size:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError("recovery RPC deadline exceeded")
                    connection.settimeout(remaining)
                    data = connection.recv(size - len(result))
                    if not data:
                        raise OSError("recovery connection closed")
                    result.extend(data)
                return bytes(result)

            size = struct.unpack(">I", read(4))[0]
            if size > 8192:
                raise ValueError("oversize recovery reply")
            return ProviderReply.model_validate_json(read(size))

    def _settle_blocking(self) -> bool:
        try:
            return self._accept_settlement(self._exchange_blocking(self._settlement()))
        except (OSError, ValueError):
            return False

    def submit(
        self,
        action: ProviderAction,
        *,
        reason: str = "",
        cleanup_proven: bool = False,
        reported_at: float = 0.0,
        sequence: int = 0,
        probe_token: int = 0,
        resource: ResourceProof | None = None,
        sources: list[SourceReport] | None = None,
    ) -> Future[ProviderReply] | None:
        with self._lock:
            if self._closed or (self._pending is not None and not self._pending.done()):
                return None

            epoch = self.epoch

            def run() -> ProviderReply:
                if self.path is None or not self.run_id or self._closed:
                    return ProviderReply(ok=False, error="recovery service unavailable")
                if action == "attempt":
                    if self._unsettled is not None and not self._settle_blocking():
                        return ProviderReply(ok=False, error="attempt settlement unavailable")
                    self._sequence += 1
                request = ProviderRequest(
                    v=1,
                    action=action,
                    module_id=self.module,
                    claim=self.claim,
                    service_run_id=self.run_id,
                    owner_epoch=epoch,
                    attempt_sequence=self._sequence if action == "attempt" else 0,
                    reason=reason[:24],
                    cleanup_proven=cleanup_proven,
                    reported_at=reported_at,
                    sequence=sequence,
                    probe_token=probe_token,
                    resource=resource,
                    sources=[] if sources is None else sources,
                )
                if action == "attempt":
                    self._unsettled = request
                try:
                    reply = self._exchange_blocking(request)
                except (OSError, ValueError):
                    if action == "attempt":
                        self._settle_blocking()
                    return ProviderReply(ok=False, error="recovery service unavailable")
                if action == "attempt":
                    if not reply.ok or reply.permit is None or self._closed:
                        self._settle_blocking()
                        return ProviderReply(ok=False, error="attempt reply unavailable")
                    self._unsettled = None
                if reply.permit is not None and reply.permit.allowed and not self._closed:
                    self.epoch = reply.permit.owner_epoch
                return reply

            def guarded_run() -> ProviderReply:
                if action == "attempt" and not self._attempt_lock.acquire(blocking=False):
                    return ProviderReply(ok=False, error="attempt already pending")
                try:
                    return run()
                finally:
                    if action == "attempt":
                        self._attempt_lock.release()

            self._pending = self._pool.submit(guarded_run)
            return self._pending

    def failure(self, reason: str, *, cleanup_proven: bool) -> ProviderReply:
        """Background owner transition; health may occupy the single bounded slot."""
        while not self._closed:
            future = self.submit("failed", reason=reason, cleanup_proven=cleanup_proven)
            if future is not None:
                return future.result()
            time.sleep(0.01)
        return ProviderReply(ok=False, error="provider closed")

    def close(self) -> None:
        self._closed = True
        self._pool.shutdown(wait=False, cancel_futures=True)


class RemoteResourceRegistrar:
    """Resource-only child registration, bound to the real service-owned parent tree."""

    def __init__(self, module: RecoveryModuleId) -> None:
        self.module = module
        self._provider = RecoveryProviderClient(module)
        self._resource: ResourceProof | None = None

    def register_resource(
        self, module: RecoveryModuleId, pid: int, birth: int, uid: int, group: int
    ) -> None:
        if module != self.module:
            raise ValueError("resource registration module changed")
        proof = ResourceProof(pid=pid, birth=birth, group=group)
        self._resource = proof
        future = self._provider.submit("owned", resource=proof)
        if future is None or not future.result().ok:
            raise RuntimeError("owned resource registration unavailable")

    def release_resources(self, module: RecoveryModuleId) -> None:
        if module != self.module or self._resource is None:
            return
        future = self._provider.submit(
            "owned.release", resource=self._resource, cleanup_proven=True
        )
        if future is None or not future.result().ok:
            raise RuntimeError("owned resource release unproven")
        self._resource = None

    def close(self) -> None:
        self._provider.close()
