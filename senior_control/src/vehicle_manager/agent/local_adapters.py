"""Concrete management IPC bindings over the original injectable transport classes."""

from typing import Protocol

from pydantic import ValidationError

from vehicle_core.errors import DomainError
from vehicle_core.ipc import IpcError
from vehicle_core.route_plan import RoutePlan, RouteRejected
from vehicle_core.state_messages import PoseRequest
from vehicle_core.values import MapRef, Pose2D
from vehicle_manager.agent.ipc_motion import IpcMotion as _IpcMotion
from vehicle_manager.agent.ipc_motion import TaskAwareMotion as _TaskAwareMotion
from vehicle_manager.agent.ipc_navigation import IpcMapPort as _IpcMapPort
from vehicle_manager.agent.ipc_navigation import IpcNavigation as _IpcNavigation
from vehicle_manager.agent.ipc_state import IpcState as _IpcState
from vehicle_manager.agent.local_clients import LocalClient, MapWriter
from vehicle_manager.agent.local_ports import MotionErrors, NavigationValues

# //Compatible: preserve the public exception identity.
from vehicle_manager.agent.outcomes import MotionRejected as MotionRejected
from vehicle_manager.tasks.ports import MapReference
from vehicle_manager.tasks.store import TaskStore
from vehicle_manager.waypoints.home_capture import HomeCapture as _HomeCapture
from vehicle_manager.waypoints.ports import HomeWriter, WaypointValuePorts


class IpcMotion(_IpcMotion):
    """//Compatible: original signature and exception classes, canonical inherited methods."""

    def __init__(
        self,
        client: LocalClient,
        *,
        intent_client: LocalClient,
        disable_client: LocalClient | None = None,
        safety_client: LocalClient | None = None,
    ) -> None:
        super().__init__(
            client,
            intent_client=intent_client,
            disable_client=disable_client,
            safety_client=safety_client,
            errors=MotionErrors(DomainError, IpcError, MotionRejected),
        )


class IpcMapPort(_IpcMapPort):
    """//Compatible: original request signature and concrete transport/domain errors."""

    def __init__(self, client: MapWriter) -> None:
        super().__init__(client, error=DomainError, ipc_error=IpcError)


class IpcState(_IpcState):
    """//Compatible: the canonical local state projection retains its public name."""


class IpcHomePort(_HomeCapture[MapRef, Pose2D]):
    """//Compatible: original constructor, state/parser and concrete local values."""

    def __init__(
        self, client: LocalClient, store: HomeWriter[Pose2D, MapRef], *, robot_id: str
    ) -> None:
        self._client = client
        super().__init__(
            lambda: client.pose(PoseRequest(v=1)),
            store,
            robot_id=robot_id,
            state=IpcState(client),
            values=WaypointValuePorts(map_reference=MapRef, pose=Pose2D, error=DomainError),
            transport_errors=(IpcError, OSError, ValueError, ValidationError),
        )


class TaskAwareMotion(_TaskAwareMotion, IpcMotion):
    """//Compatible: original constructor/MRO; task/manual methods have one manager owner."""


class _RouteWaypoints(Protocol):
    async def route_poses(
        self, ref: MapReference, waypoint_ids: tuple[str, ...]
    ) -> tuple[Pose2D, ...]: ...


class IpcNavigation(_IpcNavigation):
    """//Compatible: original values and Store instances; one request implementation."""

    def __init__(
        self,
        client: LocalClient,
        waypoints: _RouteWaypoints | None = None,
        *,
        tasks: TaskStore | None = None,
    ) -> None:
        super().__init__(
            client,
            waypoints,
            tasks=tasks,
            values=NavigationValues(DomainError, IpcError, Pose2D, RoutePlan, RouteRejected),
        )
