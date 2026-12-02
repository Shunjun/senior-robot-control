"""Concrete local IPC state and task projection; no navigation executor imports."""

from dataclasses import dataclass

from senior_contracts.navigation import RouteProgress
from senior_contracts.snapshot import LocalObservations
from senior_contracts.wire import RobotPosePayload, ScanLayerPayload, ScanPointPayload

from vehicle_core.control_messages import ManualAuthority
from vehicle_core.runtime_state import MotionRuntimeState, RuntimeObservation

# //Compatible: the vehicle-local reply has a single canonical owner.
from vehicle_core.state_messages import StateReply as StateReply
from vehicle_core.values import MapRef
from vehicle_manager.tasks.models import ExecutionContext


@dataclass(frozen=True)
class RuntimeState:
    localized: bool
    safety_clear: bool
    manual_driving: bool
    map_ref: MapRef | None
    execution_status: str
    map_generation: str | None = None
    localization_generation: str | None = None
    navigation_ready: bool = False
    route_progress: RouteProgress | None = None
    # //Compatible: legacy IPC does not provide live map geometry.
    robot_pose: RobotPosePayload | None = None
    navigation_block_reason: str | None = None
    scan_points: tuple[ScanPointPayload, ...] = ()
    scan_layer: ScanLayerPayload | None = None
    current_coverage_reason: str | None = None
    # //Compatible: older IPC omits observation metadata.
    runtime_observation: RuntimeObservation | None = None
    motion_runtime: MotionRuntimeState | None = None
    motion_runtime_version: int = 0
    manual_protocol_version: int = 0
    manual_authority: ManualAuthority | None = None
    task_lifecycle_version: int = 0
    task_evidence_ready: bool = False
    # //Compatible: absent on legacy state sources; reference nonce remains independent.
    map_grid_id: str | None = None
    local_observations: LocalObservations | None = None

    def for_tasks(self, connected: bool) -> ExecutionContext:
        healthy = self.task_evidence_ready
        admission = self.navigation_ready
        return ExecutionContext(
            connected,
            self.localized,
            healthy,
            self.manual_driving,
            self.map_ref,
            map_generation=self.map_generation,
            localization_generation=self.localization_generation,
            pose_ref=self.robot_pose.model_dump_json() if self.robot_pose else None,
            task_lifecycle_version=self.task_lifecycle_version,
            admission_ready=admission,
            motion_halt_reason=None,
        )
