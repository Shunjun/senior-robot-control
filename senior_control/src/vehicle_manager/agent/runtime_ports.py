"""Explicit per-Agent bindings to existing values, diagnostics and media effects.

No default registry or replacement state owner; the production boundary provides
these original constructors for each Agent instance.
"""

from collections.abc import Awaitable, Callable, Hashable, MutableMapping
from dataclasses import dataclass
from pathlib import Path
from typing import Generic, Protocol, TypeVar

from senior_contracts.manual import PreparedAuthorityPayload
from senior_contracts.navigation import WaypointCreateBody
from senior_contracts.wire import Envelope, OperationRequest, VideoEnvelope

from vehicle_core.errors import DomainError
from vehicle_core.values import OperationStatus
from vehicle_manager.agent.connection import Link
from vehicle_manager.agent.dispatcher import (
    Deadlines,
    Dispatcher,
    HomePort,
    LifecycleNavigationOperations,
    MapPort,
    NavigationAction,
    TaskPort,
)
from vehicle_manager.agent.outcomes import (
    ManualOperationResult,
    MotionRejected,
    OperationNotCommitted,
    TaskOperationResult,
)
from vehicle_manager.agent.ports import Journal
from vehicle_manager.agent.request_ports import Metrics
from vehicle_manager.media.stream import VideoSession
from vehicle_manager.tasks.ports import MapReference
from vehicle_manager.vehicle_logs.diagnostics import QueueCounter


class OperationReading(Protocol):
    @property
    def operation_id(self) -> str: ...
    @property
    def status(self) -> OperationStatus: ...


ResultT = TypeVar("ResultT", bound=OperationReading)


class Clock(Protocol):
    def monotonic(self) -> float: ...


class IntentCounter(QueueCounter, Protocol):
    def discard(self, key: Hashable, now: float, *, overwritten: bool = False) -> None: ...


class Signaling(Protocol):
    def submit(self, frame: VideoEnvelope) -> None: ...
    def retire(self) -> None: ...
    async def close(self) -> None: ...


class DispatcherFactory(Protocol[ResultT]):
    def __call__(
        self,
        robot_id: str,
        *,
        journal: Journal,
        tasks: TaskPort,
        home: HomePort,
        maps: MapPort[MapReference],
        deadlines: Deadlines,
        metrics: Metrics,
        map_root: Path,
        admit: Callable[[OperationRequest], None],
        navigation: NavigationAction | None = None,
        waypoint_create: Callable[[WaypointCreateBody], Awaitable[None]] | None = None,
    ) -> Dispatcher[ResultT]: ...


class SignalingFactory(Protocol):
    def __call__(
        self,
        robot_id: str,
        epoch: int,
        *,
        send: Callable[[VideoEnvelope], Awaitable[None]],
        make_session: Callable[[], VideoSession | None],
    ) -> Signaling: ...


@dataclass(frozen=True)
class AgentRuntimePorts(Generic[ResultT]):
    error: type[DomainError]
    status: type[OperationStatus]
    result: Callable[[str, OperationStatus], ResultT]
    manual_result: Callable[[str, OperationStatus, PreparedAuthorityPayload], ResultT]
    manual_result_type: type[ManualOperationResult]
    task_result: type[TaskOperationResult]
    not_committed: type[OperationNotCommitted]
    motion_rejected: type[MotionRejected]
    ipc_error: type[Exception]
    dispatcher: DispatcherFactory[ResultT]
    lifecycle_navigation: type[LifecycleNavigationOperations[ResultT]]
    clock: Callable[[], Clock]
    metrics: Callable[[], Metrics]
    counter: Callable[[str, int], IntentCounter]
    safety_pending: Callable[
        [str, int], MutableMapping[tuple[str, int, str], tuple[Link, Envelope]]
    ]
    report_queues: Callable[[object, int, int], None]
    video_signaling: SignalingFactory
