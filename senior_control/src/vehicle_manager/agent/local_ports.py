"""Only caller-owned transport/errors and concrete navigation constructors.

The Unix codec, peer identity and all local value classes stay with their owners.
These inputs bind each management adapter to those same original objects.
"""

from collections.abc import Callable
from dataclasses import dataclass

from vehicle_core.errors import DomainError
from vehicle_core.route_plan import RoutePlan
from vehicle_core.values import Pose2D
from vehicle_manager.agent.local_clients import LocalClient as MotionClient
from vehicle_manager.agent.outcomes import MotionRejected


@dataclass(frozen=True)
class MotionErrors:
    domain: type[DomainError]
    ipc: type[Exception]
    rejected: type[MotionRejected]


@dataclass(frozen=True)
class NavigationValues:
    error: type[DomainError]
    ipc_error: type[Exception]
    pose: Callable[[float, float, float], Pose2D]
    route_plan: type[RoutePlan]
    route_rejected: type[Exception]


MotionClient = MotionClient
