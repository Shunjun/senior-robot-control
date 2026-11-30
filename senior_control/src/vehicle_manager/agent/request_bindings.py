"""Concrete request/domain bindings over the sole management dispatcher and target owners."""

# //Compatible: public forwarding imports retain their original names.
from collections.abc import Awaitable, Callable
from pathlib import Path
from typing import Protocol

from senior_contracts.navigation import WaypointCreateBody
from senior_contracts.wire import OperationRequest

from vehicle_core.diagnostics import PendingCounter
from vehicle_core.errors import DomainError
from vehicle_core.values import MapRef, OperationResult, OperationStatus, Pose2D
from vehicle_manager.agent.dispatcher import Deadlines as Deadlines
from vehicle_manager.agent.dispatcher import Dispatcher as _Dispatcher
from vehicle_manager.agent.dispatcher import HomePort as HomePort
from vehicle_manager.agent.dispatcher import (
    LifecycleNavigationOperations as _LifecycleNavigationOperations,
)
from vehicle_manager.agent.dispatcher import NavigationAction as NavigationAction
from vehicle_manager.agent.dispatcher import ReferenceBody
from vehicle_manager.agent.dispatcher import StoreTaskPort as _StoreTaskPort
from vehicle_manager.agent.dispatcher import TaskPort as TaskPort
from vehicle_manager.agent.dispatcher import _map_ref as _canonical_map_ref
from vehicle_manager.agent.dispatcher import _TaskRouteReceiver as _ManagerTaskRouteReceiver
from vehicle_manager.agent.local_adapters import IpcState
from vehicle_manager.agent.outcomes import OperationNotCommitted as OperationNotCommitted
from vehicle_manager.agent.outcomes import TaskOperationResult as TaskOperationResult
from vehicle_manager.agent.ports import Journal
from vehicle_manager.agent.request_ports import Metrics, RequestValues
from vehicle_manager.agent.workspace import WorkspaceReader
from vehicle_manager.storage.domain_bindings import StoredWaypoint, Waypoint
from vehicle_manager.tasks.execution_bindings import TaskExecutor
from vehicle_manager.tasks.models import TaskDefinition
from vehicle_manager.tasks.ports import MapReference
from vehicle_manager.tasks.store import TaskStore
from vehicle_manager.waypoints.direct_navigation import DirectNavigation as _DirectNavigation
from vehicle_manager.waypoints.ports import (
    HomeReader,
    NavigationStatePort,
    NavigationTargetPort,
    WaypointValuePorts,
    WorkspaceTargetPort,
)
from vehicle_manager.waypoints.store import WaypointStore

# //Compatible: preserve the request facade's original typed public exports.


class _Navigation(Protocol):
    async def start_poses(
        self, execution_id: str, map_ref: MapRef, map_generation: str, poses: tuple[Pose2D, ...]
    ) -> None: ...

    async def cancel_current(self) -> None: ...


class DirectNavigation(_DirectNavigation[MapRef, Pose2D]):
    """//Compatible: original signature; inherited request/qualification implementation."""

    def __init__(
        self,
        state: NavigationStatePort,
        workspace: WorkspaceTargetPort[MapRef, Pose2D],
        waypoints: HomeReader[Pose2D],
        navigation: NavigationTargetPort[MapRef, Pose2D],
    ) -> None:
        super().__init__(
            state,
            workspace,
            waypoints,
            navigation,
            values=WaypointValuePorts(map_reference=MapRef, pose=Pose2D, error=DomainError),
        )


class MapPort(Protocol):
    async def export(self, operation_id: str, map_ref: MapReference, destination: Path) -> None: ...

    async def import_(self, operation_id: str, path: Path) -> None: ...

    async def clear(self, operation_id: str, expected: MapReference) -> None: ...


# //Compatible: original public result names forward to their business owner.


def _values() -> RequestValues[OperationResult]:
    # //Compatible: original concrete values and diagnostics per constructed owner.
    return RequestValues(
        MapRef,
        DomainError,
        OperationStatus,
        OperationResult,
        OperationNotCommitted,
        TaskOperationResult,
        DirectNavigation,
        PendingCounter,
    )


class Dispatcher(_Dispatcher[OperationResult]):
    """//Compatible: original construction; inherited unique management implementation."""

    def __init__(
        self,
        robot_id: str,
        *,
        journal: Journal,
        tasks: TaskPort,
        home: HomePort,
        maps: MapPort,
        deadlines: Deadlines,
        metrics: Metrics,
        map_root: Path,
        admit: Callable[[OperationRequest], None],
        navigation: NavigationAction | None = None,
        waypoint_create: Callable[[WaypointCreateBody], Awaitable[None]] | None = None,
    ) -> None:
        super().__init__(
            robot_id,
            journal=journal,
            tasks=tasks,
            home=home,
            maps=maps,
            deadlines=deadlines,
            metrics=metrics,
            map_root=map_root,
            admit=admit,
            navigation=navigation,
            waypoint_create=waypoint_create,
            values=_values(),
        )


class StoreTaskPort(_StoreTaskPort[OperationResult]):
    """//Compatible: original construction; inherited unique management implementation."""

    def __init__(
        self,
        store: TaskStore,
        *,
        robot_id: str,
        verify_workspace: Callable[[TaskDefinition, str], Awaitable[None]] | None = None,
    ) -> None:
        super().__init__(
            store, robot_id=robot_id, verify_workspace=verify_workspace, values=_values()
        )


class LifecycleNavigationOperations(_LifecycleNavigationOperations[OperationResult]):
    """//Compatible: original construction; inherited unique management implementation."""

    def __init__(
        self,
        executor: "TaskExecutor",
        state: IpcState,
        workspace: WorkspaceReader,
        waypoints: WaypointStore[Waypoint, StoredWaypoint, Pose2D, MapRef],
    ) -> None:
        super().__init__(executor, state, workspace, waypoints, values=_values())


def _map_ref(body: ReferenceBody) -> MapRef:
    # //Compatible: helper retains the actual local constructor.
    return _canonical_map_ref(body, MapRef)


class _TaskRouteReceiver(_ManagerTaskRouteReceiver[OperationResult]):
    """//Compatible: original local construction; real task receiver stays canonical."""

    def __init__(self, executor: "TaskExecutor", fingerprint: str, state: IpcState) -> None:
        super().__init__(executor, fingerprint, state, values=_values())
