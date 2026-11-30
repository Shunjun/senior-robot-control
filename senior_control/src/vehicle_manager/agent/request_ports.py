"""Only caller-owned constructors and map read effects needed by management."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Generic, Protocol, TypeVar

from senior_contracts.tasks import (
    NavigationGoalRequest,
    NavigationReturnHomeRequest,
    TaskCommandReceiptPayload,
    TaskNavigationState,
)

from vehicle_core.errors import DomainError
from vehicle_core.ipc_models import IpcFailure
from vehicle_core.map_messages import (
    ManifestRequest,
    TileRequest,
    VersionedManifestReply,
    VersionedTileReply,
)
from vehicle_core.values import MapRef, OperationStatus, Pose2D
from vehicle_manager.agent.outcomes import OperationNotCommitted
from vehicle_manager.waypoints.home_ports import LocalizedReading, SavedWaypointReading
from vehicle_manager.waypoints.ports import (
    HomeReader,
    NavigationStatePort,
    NavigationTargetPort,
    WorkspaceTargetPort,
)

if TYPE_CHECKING:
    from senior_mapping.workspace import WorkspaceGrid

from vehicle_manager.tasks.ports import MapReference
from vehicle_manager.vehicle_logs.diagnostics import QueueCounter


class Metrics(Protocol):
    def inc(self, name: str, *, operation: str = "none", result: str = "none") -> None: ...


ResultT = TypeVar("ResultT")


class NavigationAction(Protocol):
    async def __call__(
        self, request: NavigationGoalRequest | NavigationReturnHomeRequest
    ) -> None: ...


class DirectNavigationFactory(Protocol):
    def __call__(
        self,
        state: NavigationStatePort,
        workspace: WorkspaceTargetPort[MapRef, Pose2D],
        waypoints: HomeReader[Pose2D],
        navigation: NavigationTargetPort[MapRef, Pose2D],
    ) -> NavigationAction: ...


@dataclass(frozen=True)
class RequestValues(Generic[ResultT]):
    map_reference: Callable[[str, int], MapReference]
    error: type[DomainError]
    status: type[OperationStatus]
    result: Callable[[str, OperationStatus], ResultT]
    not_committed: type[OperationNotCommitted]
    task_result: Callable[
        [str, OperationStatus, TaskNavigationState | TaskCommandReceiptPayload], ResultT
    ]
    direct_navigation: DirectNavigationFactory
    counter: Callable[[str], QueueCounter]


@dataclass(frozen=True)
class WorkspacePorts:
    map_reference: Callable[[str, int], MapRef]
    pose: Callable[[float, float, float], Pose2D]
    error: type[DomainError]
    ipc_error: type[Exception]
    max_grid_cells: int
    tile_size: int
    exported_manifest: Callable[
        ["WorkspaceGrid", ManifestRequest], VersionedManifestReply | IpcFailure
    ]
    exported_tile: Callable[["WorkspaceGrid", TileRequest], VersionedTileReply | IpcFailure]


class HomeServicePort(Protocol):
    async def set_current(
        self, pose: LocalizedReading[Pose2D, MapRef], *, expected_revision: int
    ) -> SavedWaypointReading: ...
    async def home_revision(self) -> int: ...
