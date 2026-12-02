"""Project caller-owned IPC state while fencing geometry by localization identity."""

from pydantic import ValidationError
from senior_contracts.errors import ErrorCode

from vehicle_core.errors import DomainError
from vehicle_core.ipc import IpcError
from vehicle_core.ipc_models import IpcFailure
from vehicle_core.state_messages import StateRequest
from vehicle_core.values import MapRef
from vehicle_manager.agent.local_clients import LocalClient
from vehicle_manager.agent.local_state import RuntimeState


class IpcState:
    def __init__(self, client: LocalClient) -> None:
        self._client = client

    async def read(self) -> RuntimeState:
        try:
            # //Compatible: older adapters ignore the optional request flag.
            raw = await self._client.state(StateRequest(v=1, local_observations=True))
            if isinstance(raw, IpcFailure):
                raise IpcError("state unavailable")
            state = raw
            if (state.map_id is None) != (state.reference_revision is None):
                raise ValueError("incomplete map reference")
            map_ref = (
                None
                if state.map_id is None or state.reference_revision is None
                else MapRef(state.map_id, state.reference_revision)
            )
            geometry_live = (
                state.localized
                and map_ref is not None
                and state.map_generation is not None
                and state.map_generation == state.localization_generation
            )
            return RuntimeState(
                state.localized,
                state.safety_clear,
                state.manual_driving,
                map_ref,
                state.execution_status,
                state.map_generation,
                state.localization_generation,
                state.navigation_ready,
                state.route_progress,
                map_grid_id=state.map_grid_id,
                robot_pose=state.robot_pose if geometry_live else None,
                scan_points=tuple(state.scan_points) if geometry_live else (),
                scan_layer=state.scan_layer if geometry_live else None,
                local_observations=state.local_observations,
                current_coverage_reason=state.current_coverage_reason,
                navigation_block_reason=state.navigation_block_reason,
                runtime_observation=state.runtime_observation,
                motion_runtime=state.motion_runtime,
                motion_runtime_version=state.motion_runtime_version,
                manual_protocol_version=state.manual_protocol_version,
                manual_authority=state.manual_authority,
                task_lifecycle_version=state.task_lifecycle_version,
                task_evidence_ready=state.task_evidence_ready,
            )
        except (IpcError, OSError, ValueError, ValidationError) as exc:
            raise DomainError(ErrorCode.UNAVAILABLE, "ROS state unavailable") from exc
