"""Only the existing agent foundations' caller-owned values and diagnostics."""

import asyncio
from collections.abc import Callable
from dataclasses import dataclass
from typing import Generic, Protocol, TypeVar

from senior_contracts.errors import ErrorCode
from senior_contracts.wire import SnapshotEnvelope

from vehicle_core.values import OperationStatus

SnapshotT = TypeVar("SnapshotT")
HeartbeatT = TypeVar("HeartbeatT")
LinkT = TypeVar("LinkT")
EntryT = TypeVar("EntryT")


class StatusReading(Protocol):
    @property
    def value(self) -> str: ...


StatusT = TypeVar("StatusT", bound=StatusReading)


SnapshotContra = TypeVar("SnapshotContra", contravariant=True)
EntryCo = TypeVar("EntryCo", covariant=True)
StatusContra = TypeVar("StatusContra", bound=StatusReading, contravariant=True)


class SnapshotFactory(Protocol[SnapshotContra]):
    def __call__(
        self,
        snapshot: SnapshotContra,
        *,
        robot_id: str,
        session_id: str,
        connection_epoch: int,
        request_id: str,
        seq: int,
        expires_at: float,
        stale: bool = False,
        last_synced_at: float | None = None,
    ) -> SnapshotEnvelope: ...


class EntryFactory(Protocol[EntryCo, StatusContra]):
    def __call__(
        self,
        operation_id: str,
        fingerprint: str,
        status: StatusContra,
        error: ErrorCode | None,
        revision: int | None,
    ) -> EntryCo: ...


class JournalEntryReading(Protocol):
    @property
    def operation_id(self) -> str: ...
    @property
    def fingerprint(self) -> str: ...
    @property
    def status(self) -> OperationStatus: ...
    @property
    def error(self) -> ErrorCode | None: ...
    @property
    def revision(self) -> int | None: ...
    @property
    def closed(self) -> bool: ...


class Journal(Protocol):
    async def get(self, operation_id: str) -> JournalEntryReading | None: ...
    async def begin(self, operation_id: str, fingerprint: str) -> JournalEntryReading | None: ...
    async def finish(
        self,
        operation_id: str,
        status: OperationStatus,
        *,
        error: ErrorCode | None = None,
        revision: int | None = None,
    ) -> None: ...
    async def deleted_task_ids(self) -> frozenset[str]: ...


@dataclass(frozen=True)
class WebSocketPorts(Generic[SnapshotT, HeartbeatT]):
    heartbeat: Callable[[str], HeartbeatT]
    snapshot: SnapshotFactory[SnapshotT]
    send_lock: Callable[[], asyncio.Lock]
    receive_diagnostic: Callable[[object], None]
    snapshot_sequence: Callable[[SnapshotT], int]


@dataclass(frozen=True)
class JournalPorts(Generic[EntryT, StatusT]):
    entry: EntryFactory[EntryT, StatusT]
    status: Callable[[str], StatusT]
    active: tuple[StatusT, ...]
    running: StatusT
    needs_review: StatusT
