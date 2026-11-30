"""Qualified state/freshness projection over the original caller-owned IPC values."""

import time
from collections.abc import Callable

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
    def __init__(self, client: LocalClient, *, clock: Callable[[], float] = time.monotonic) -> None:
        self._client = client
        self._clock = clock

    async def read(self) -> RuntimeState:
        try:
            raw = await self._client.state(StateRequest(v=1))
            if isinstance(raw, IpcFailure):
                raise IpcError("state unavailable")
            state = raw
            age = self._clock() - state.sampled_at
            if not 0 <= age <= 0.5:
                raise ValueError("state is stale")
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
                current_coverage_reason=state.current_coverage_reason,
                navigation_block_reason=state.navigation_block_reason,
                runtime_observation=state.runtime_observation,
                motion_runtime=state.motion_runtime,
                motion_runtime_version=state.motion_runtime_version,
                manual_protocol_version=state.manual_protocol_version,
                manual_authority=state.manual_authority,
                task_lifecycle_version=state.task_lifecycle_version,
                task_evidence_ready=state.task_evidence_ready,
                valid_until=state.sampled_at + 0.5,
            )
        except (IpcError, OSError, ValueError, ValidationError) as exc:
            raise DomainError(ErrorCode.UNAVAILABLE, "ROS state unavailable") from exc
