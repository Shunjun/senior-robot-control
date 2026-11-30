"""Read-only projection inputs and per-instance original value constructors.

These are consumption shapes, never replacements for IPC or motion values.
"""

from dataclasses import dataclass
from typing import Protocol

from senior_contracts.navigation import RouteProgress
from senior_contracts.snapshot import TaskExecutionView, VehicleUI
from senior_contracts.wire import RobotPosePayload, ScanLayerPayload, ScanPointPayload

from vehicle_core.control_messages import ManualAuthority
from vehicle_core.errors import DomainError
from vehicle_core.motion_state import MotionMode, MotionState
from vehicle_core.runtime_state import MotionRuntimeState, RuntimeObservation
from vehicle_manager.tasks.executor import TaskExecutor
from vehicle_manager.tasks.models import ExecutionContext
from vehicle_manager.tasks.ports import MapReference


class ModeReading(Protocol):
    @property
    def value(self) -> str: ...


class MotionReading(Protocol):
    @property
    def mode(self) -> ModeReading: ...
    @property
    def reason(self) -> str: ...
    @property
    def task_id(self) -> str | None: ...
    @property
    def estop_revision(self) -> int: ...
    @property
    def fault_revision(self) -> int: ...
    @property
    def allowed_actions(self) -> tuple[str, ...]: ...


class TwistReading(Protocol):
    @property
    def vx(self) -> float: ...
    @property
    def vy(self) -> float: ...
    @property
    def wz(self) -> float: ...


class WaypointReading(Protocol):
    @property
    def id(self) -> str: ...
    @property
    def map_ref(self) -> MapReference: ...
    @property
    def status(self) -> str: ...


class BodyReading(Protocol):
    @property
    def average(self) -> TwistReading | None: ...
    @property
    def qualified(self) -> bool: ...
    @property
    def computed_steady(self) -> float: ...
    @property
    def valid_until_steady(self) -> float: ...


RuntimeReading = MotionRuntimeState
ObservationReading = RuntimeObservation


class StateReading(Protocol):
    @property
    def safety_clear(self) -> bool: ...
    @property
    def localized(self) -> bool: ...
    @property
    def map_ref(self) -> MapReference | None: ...
    @property
    def map_generation(self) -> str | None: ...
    @property
    def map_grid_id(self) -> str | None: ...
    @property
    def localization_generation(self) -> str | None: ...
    @property
    def execution_status(self) -> str: ...
    @property
    def route_progress(self) -> RouteProgress | None: ...
    @property
    def navigation_ready(self) -> bool: ...
    @property
    def robot_pose(self) -> RobotPosePayload | None: ...
    @property
    def navigation_block_reason(self) -> str | None: ...
    @property
    def scan_layer(self) -> ScanLayerPayload | None: ...
    @property
    def scan_points(self) -> tuple[ScanPointPayload, ...]: ...
    @property
    def manual_driving(self) -> bool: ...
    @property
    def manual_authority(self) -> ManualAuthority | None: ...
    @property
    def manual_protocol_version(self) -> int: ...
    @property
    def runtime_observation(self) -> ObservationReading | None: ...
    @property
    def motion_runtime(self) -> RuntimeReading | None: ...
    def for_tasks(self, connected: bool) -> ExecutionContext: ...


class StatePort(Protocol):
    async def read(self) -> StateReading: ...


@dataclass(frozen=True)
class ProjectionPorts:
    observation: type[RuntimeObservation]
    motion: type[MotionState]
    mode: type[MotionMode]
    estop_mode: MotionMode


class FrameFactory(Protocol):
    def __call__(
        self,
        runtime: MotionRuntimeState | None,
        *,
        sequence: int,
        connected: bool,
        task: TaskExecutionView | None,
        manual: ManualAuthority | None,
        manual_enabled: bool,
        tasks_enabled: bool,
        runtime_enabled: bool,
        safety_revisions: tuple[int, int],
        now: float,
        observation: RuntimeObservation | None = None,
    ) -> VehicleUI: ...


@dataclass(frozen=True)
class SnapshotPorts:
    frame: FrameFactory
    observation: type[RuntimeObservation]
    error: type[DomainError]


class SnapshotNavigation(Protocol):
    @property
    def executor(self) -> TaskExecutor: ...
    async def execution_view(self, execution_id: str) -> TaskExecutionView: ...
