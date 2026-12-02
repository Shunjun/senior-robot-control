"""Vehicle-local state and qualified pose IPC replies shared by both owners."""

from typing import Literal

from pydantic import (
    BaseModel,
    ConfigDict,
    Field,
    SerializerFunctionWrapHandler,
    model_serializer,
    model_validator,
)
from senior_contracts.json_types import serialized_object
from senior_contracts.navigation import RouteProgress
from senior_contracts.snapshot import LocalObservations
from senior_contracts.wire import RobotPosePayload, ScanLayerPayload, ScanPointPayload, ShortText

from vehicle_core.control_messages import ManualAuthority
from vehicle_core.ipc_models import IpcRequest
from vehicle_core.runtime_state import MotionRuntimeState, RuntimeObservation


class StateRequest(IpcRequest):
    type: Literal["state.get"] = "state.get"
    # //Compatible: old agents see the original replies unless they opt in.
    local_observations: Literal[True] | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        result = serialized_object(handler(self))
        if self.local_observations is None:
            result.pop("local_observations", None)
        return result


class PoseRequest(IpcRequest):
    type: Literal["pose.get"] = "pose.get"


class StateReply(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)
    v: Literal[1]
    ok: Literal[True]
    sampled_at: float
    localized: bool
    safety_clear: bool
    manual_driving: bool
    map_id: str | None
    reference_revision: int | None
    execution_status: str
    # //Compatible: older state replies have no qualified reference or navigation fields.
    map_generation: str | None = None
    # //Compatible: older state replies use map_generation as their raster ID.
    map_grid_id: ShortText | None = None
    localization_generation: str | None = None
    # //Compatible: older IPC omits observation metadata.
    runtime_observation: RuntimeObservation | None = None
    motion_runtime: MotionRuntimeState | None = None
    motion_runtime_version: int = 0
    manual_protocol_version: int = 0
    manual_authority: ManualAuthority | None = None
    task_lifecycle_version: int = 0
    task_evidence_ready: bool = False
    navigation_ready: bool = False
    route_progress: RouteProgress | None = None
    # //Compatible: older adapters omit live geometry.
    robot_pose: RobotPosePayload | None = None
    navigation_block_reason: str | None = Field(default=None, max_length=256)
    scan_points: list[ScanPointPayload] = Field(default_factory=list, max_length=96)
    # //Compatible: old adapters have no qualified display observation or internal reason.
    scan_layer: ScanLayerPayload | None = None
    local_observations: LocalObservations | None = None
    current_coverage_reason: ShortText | None = None

    @model_validator(mode="after")
    def scan_count(self) -> "StateReply":
        if self.scan_layer is not None and self.scan_layer.preview_count != len(self.scan_points):
            raise ValueError("scan preview count mismatch")
        return self

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        result = serialized_object(handler(self))
        # //Compatible: preserve the omitted-field wire shape of legacy replies.
        for optional in ("scan_layer", "local_observations", "current_coverage_reason"):
            if getattr(self, optional) is None:
                result.pop(optional, None)
        if self.map_grid_id is None:
            result.pop("map_grid_id", None)
        return result


class PoseReply(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)
    v: Literal[1]
    ok: Literal[True]
    sampled_at: float
    healthy: Literal[True]
    map_id: str
    reference_revision: int
    anchor_id: str
    x: float
    y: float
    yaw: float
    anchor_x: float
    anchor_y: float
    anchor_yaw: float
    # //Compatible: legacy pose IPC remains readable but cannot authorize Home.
    map_generation: str | None = None
