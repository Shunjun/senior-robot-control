"""Local navigation lifecycle messages retain identity, epoch and fencing evidence."""

from typing import Literal

from senior_contracts.navigation import RouteProgress

from vehicle_core.ipc_models import IpcFailure, IpcRequest, IpcSuccess
from vehicle_core.route_plan import RoutePlan


class NavigationCurrentRequest(IpcRequest):
    type: Literal["navigation.current"] = "navigation.current"


class NavigationStartRequest(IpcRequest):
    type: Literal["navigation.task_start"] = "navigation.task_start"
    execution_id: str
    plan: RoutePlan
    effect_sequence: int = 0
    settled_through: int = 0


class NavigationEffectRequest(IpcRequest):
    type: Literal[
        "navigation.task_status",
        "navigation.task_cancel",
        "navigation.task_terminal",
        "navigation.task_settled",
    ]
    execution_id: str
    effect_sequence: int = 0
    settled_through: int = 0
    effect_id: str | None = None
    task_epoch: int | None = None
    effect_kind: str | None = None
    terminal_outcome: str | None = None


class NavigationReply(IpcSuccess):
    execution_id: str | None = None
    progress: RouteProgress | None = None
    lifecycle_version: int | None = None
    accepted: bool | None = None
    effect_id: str | None = None
    task_epoch: int | None = None
    map_generation: str | None = None
    terminal_outcome: str | None = None
    identity_released: bool | None = None
    collected: bool | None = None
    sources_fenced_through_epoch: int | None = None
    controller_output_exited: bool | None = None


class NavigationFailure(IpcFailure):
    """A retained plan replay mismatch carries the original reservation identity."""

    execution_id: str
    task_epoch: int
    effect_id: str
    lifecycle_version: Literal[2] = 2
    accepted: Literal[False] = False
    map_generation: str
