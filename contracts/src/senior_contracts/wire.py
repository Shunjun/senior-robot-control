"""Versioned, bounded remote control wire format."""

from typing import Annotated, Literal, get_args

from pydantic import (
    BaseModel,
    Field,
    SerializerFunctionWrapHandler,
    TypeAdapter,
    ValidationError,
    model_serializer,
    model_validator,
)

from senior_contracts import (
    http,
    logs,
    manual,
    mapping,
    responses,
    settings,
    tasks,
    transport,
    video,
    workspace,
)

# //Compatible: the following explicit aliases preserve public wire imports.
from senior_contracts.base import (
    MAX_SAFE_WEB_INTEGER,
    ConditionalOmission,
    ContractSpec,
    FieldAlias,
)
from senior_contracts.base import ShortText as ShortText
from senior_contracts.base import StrictModel as StrictModel
from senior_contracts.errors import ErrorCode
from senior_contracts.imu_calibration import (
    ImuCalibrationStartEnvelope,
    ImuCalibrationStatus,
    ImuCalibrationStatusEnvelope,
)
from senior_contracts.json_types import JsonObject, serialized_object
from senior_contracts.learning import LearningActiveModel as LearningActiveModel
from senior_contracts.learning import LearningStartEnvelope as LearningStartEnvelope
from senior_contracts.learning import LearningStartPayload as LearningStartPayload
from senior_contracts.learning import LearningStartReceipt as LearningStartReceipt
from senior_contracts.learning import LearningStatus as LearningStatus
from senior_contracts.learning import LearningStatusEnvelope as LearningStatusEnvelope
from senior_contracts.learning import LearningStatusPayload as LearningStatusPayload
from senior_contracts.manual import EmptyPayload as EmptyPayload
from senior_contracts.manual import ManualIntentEnvelope as ManualIntentEnvelope
from senior_contracts.manual import ManualIntentPayload as ManualIntentPayload
from senior_contracts.manual import PreparedAuthorityPayload as PreparedAuthorityPayload
from senior_contracts.manual import RecoveryEnvelope as RecoveryEnvelope
from senior_contracts.manual import RecoveryPayload as RecoveryPayload
from senior_contracts.manual import SimpleEnvelope as SimpleEnvelope
from senior_contracts.mapping import MapCalibrationBody as MapCalibrationBody
from senior_contracts.mapping import MapCatalogEntryPayload as MapCatalogEntryPayload
from senior_contracts.mapping import MapCatalogPayload as MapCatalogPayload
from senior_contracts.mapping import MapCatalogReply as MapCatalogReply
from senior_contracts.mapping import MapCreateBody as MapCreateBody
from senior_contracts.mapping import MapHomeBody as MapHomeBody
from senior_contracts.mapping import MapPhase as MapPhase
from senior_contracts.mapping import MapRefPayload as MapRefPayload
from senior_contracts.mapping import MapRuntimeStatus as MapRuntimeStatus
from senior_contracts.mapping import MapSelectionPayload as MapSelectionPayload
from senior_contracts.mapping import MapTargetBody as MapTargetBody
from senior_contracts.mapping import parse_mapping_body as parse_mapping_body
from senior_contracts.navigation import RouteProgress as RouteProgress
from senior_contracts.recovery import ModuleRecoveryPort as ModuleRecoveryPort
from senior_contracts.recovery import ModuleRecoverySnapshot as ModuleRecoverySnapshot
from senior_contracts.recovery import ModuleRecoveryState as ModuleRecoveryState
from senior_contracts.recovery import ModuleRestartBody as ModuleRestartBody
from senior_contracts.recovery import ModuleRestartEnvelope as ModuleRestartEnvelope
from senior_contracts.recovery import ModuleRestartQuery as ModuleRestartQuery
from senior_contracts.recovery import ModuleRestartReceipt as ModuleRestartReceipt
from senior_contracts.recovery import ModuleRestartResult as ModuleRestartResult
from senior_contracts.recovery import ModuleRestartStatusEnvelope as ModuleRestartStatusEnvelope
from senior_contracts.recovery import ModuleStatusBody as ModuleStatusBody
from senior_contracts.recovery import ModuleStatusEnvelope as ModuleStatusEnvelope
from senior_contracts.recovery import RecoveryBlockReason as RecoveryBlockReason
from senior_contracts.recovery import RecoveryIdentity as RecoveryIdentity
from senior_contracts.recovery import RecoveryModuleId as RecoveryModuleId
from senior_contracts.recovery import RecoveryPhase as RecoveryPhase
from senior_contracts.settings import SettingsEnvelopeBase as SettingsEnvelopeBase
from senior_contracts.settings import SettingsGetEnvelope as SettingsGetEnvelope
from senior_contracts.settings import SettingsGetPayload as SettingsGetPayload
from senior_contracts.settings import SettingsResultEnvelope as SettingsResultEnvelope
from senior_contracts.settings import SettingsResultPayload as SettingsResultPayload
from senior_contracts.snapshot import HomePayload as HomePayload
from senior_contracts.snapshot import ModulePerformance as ModulePerformance
from senior_contracts.snapshot import PerformancePayload as PerformancePayload
from senior_contracts.snapshot import RobotPosePayload as RobotPosePayload
from senior_contracts.snapshot import ScanLayerPayload as ScanLayerPayload
from senior_contracts.snapshot import ScanPointPayload as ScanPointPayload
from senior_contracts.snapshot import SnapshotEnvelope as SnapshotEnvelope
from senior_contracts.snapshot import SnapshotPayload as SnapshotPayload
from senior_contracts.task_names import normalize_task_name as normalize_task_name
from senior_contracts.tasks import TaskCommandReceiptPayload as TaskCommandReceiptPayload
from senior_contracts.tasks import TaskExecutionCommandPayload as TaskExecutionCommandPayload
from senior_contracts.tasks import TaskExecutionEnvelope as TaskExecutionEnvelope
from senior_contracts.tasks import TaskNavigationState as TaskNavigationState
from senior_contracts.tasks import TaskSummaryPayload as TaskSummaryPayload
from senior_contracts.transport import EnvelopeBase as EnvelopeBase
from senior_contracts.transport import HeartbeatRequest as HeartbeatRequest
from senior_contracts.video import MAX_CANDIDATE_CHARS as MAX_CANDIDATE_CHARS
from senior_contracts.video import MAX_SDP_CHARS as MAX_SDP_CHARS
from senior_contracts.video import CandidatePayload as CandidatePayload
from senior_contracts.video import SdpPayload as SdpPayload
from senior_contracts.video import VideoCandidateEnvelope as VideoCandidateEnvelope
from senior_contracts.video import VideoCloseEnvelope as VideoCloseEnvelope
from senior_contracts.video import VideoSdpEnvelope as VideoSdpEnvelope

HEARTBEAT_WINDOW_SECONDS = 5.0
HEARTBEAT_INTERVAL_MS = 1000.0
DEVICE_REVOKED_CLOSE_CODE = 4403
# //Compatible: local runtime consumers still import the original private constant.
_MAX_SAFE_WEB_INTEGER = MAX_SAFE_WEB_INTEGER


class SettingsApplyPayload(StrictModel):
    """//Compatible: task 2 replaces this unconnected legacy JSON input with settings DTOs."""

    request_id: str = Field(min_length=1, max_length=128)
    expected_version: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    group: Literal["driving", "logging"]
    values: JsonObject
    restore_defaults: bool = False


class SettingsApplyEnvelope(SettingsEnvelopeBase):
    type: Literal["settings.apply"]
    payload: SettingsApplyPayload


SettingsEnvelope = SettingsGetEnvelope | SettingsApplyEnvelope | SettingsResultEnvelope


OPERATION_TYPES = (
    "task.create",
    "task.update",
    "task.delete",
    "task.enable",
    "home.set",
    "navigation.goal",
    "navigation.return_home",
    "waypoint.create",
    "map.export",
    "map.import",
    "map.clear",
    "map.create",
    "map.activate",
    "map.delete",
    "map.calibrate",
    "map.home",
    "operation.query",
)


class OperationPayload(StrictModel):
    # //Compatible: legacy Frame parser; migrate to concrete request classes in task 2.

    """Device-owned edit. The robot dedupes by ``operation_id`` and guards by revision."""

    operation_id: str = Field(min_length=1, max_length=128)
    expected_revision: int | None = Field(default=None, ge=0)
    body: JsonObject = Field(default_factory=dict)


class OperationEnvelope(EnvelopeBase):
    type: Literal[
        "task.create",
        "task.update",
        "task.delete",
        "task.enable",
        "home.set",
        "navigation.goal",
        "navigation.return_home",
        "waypoint.create",
        "map.export",
        "map.import",
        "map.clear",
        "map.create",
        "map.activate",
        "map.delete",
        "map.calibrate",
        "map.home",
        "operation.query",
    ]
    payload: OperationPayload


MapReadScope = Literal["task.get", "waypoint.list", "map.manifest", "map.tile"]
WorkspaceRequest = Literal["task.get", "waypoint.list", "map.manifest", "map.tile", "map.catalog"]
WORKSPACE_REQUEST_TYPES = frozenset(get_args(WorkspaceRequest))


class WorkspacePayload(StrictModel):
    map_ref: MapRefPayload
    task_id: ShortText | None = None
    cursor: ShortText | None = None
    grid_id: ShortText | None = None
    tile_x: int | None = Field(default=None, ge=0, le=2047)
    tile_y: int | None = Field(default=None, ge=0, le=2047)

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        result: dict[str, object] = serialized_object(handler(self))
        return {field: value for field, value in result.items() if value is not None}


class WorkspaceEnvelope(EnvelopeBase):
    type: MapReadScope
    payload: WorkspacePayload

    @model_validator(mode="after")
    def matching_fields(self) -> "WorkspaceEnvelope":
        fields = self.payload.model_fields_set - {"map_ref"}
        match self.type:
            case "task.get":
                valid = fields == {"task_id"} and self.payload.task_id is not None
            case "waypoint.list":
                valid = fields <= {"cursor"}
            case "map.manifest":
                valid = not fields
            case "map.tile":
                valid = fields == {"grid_id", "tile_x", "tile_y"} and all(
                    getattr(self.payload, field) is not None for field in fields
                )
        if not valid:
            raise ValueError("invalid workspace read parameters")
        return self


class CatalogReadPayload(StrictModel):
    pass


class MapCatalogEnvelope(EnvelopeBase):
    type: Literal["map.catalog"]
    payload: CatalogReadPayload


# //Compatible: map phase remains available from wire.


class ResponsePayload(StrictModel):
    # //Compatible: legacy Frame parser only; new producers use responses.Success/Failure.

    request_type: Literal[
        "module.status",
        "module.restart",
        "module.restart.status",
        "imu.calibration.start",
        "imu.calibration.status",
        "learning.start",
        "learning.status",
        "safety.estop.reset",
        "safety.fault.recover",
        "task.execution.command",
        "settings.get",
        "settings.apply",
        "settings.result",
        "task.create",
        "task.update",
        "task.delete",
        "task.enable",
        "home.set",
        "navigation.goal",
        "navigation.return_home",
        "waypoint.create",
        "map.export",
        "map.import",
        "map.clear",
        "map.create",
        "map.activate",
        "map.delete",
        "map.calibrate",
        "map.home",
        "operation.query",
        "control.acquire",
        "control.release",
        "drive.stop",
        "safety.estop",
        "video.offer",
        "video.answer",
        "video.candidate",
        "video.close",
        "task.get",
        "waypoint.list",
        "map.manifest",
        "map.tile",
        "map.catalog",
    ]
    ok: bool
    error: ErrorCode | None = None
    operation_id: str | None = None
    data: JsonObject | None = None
    status: (
        Literal["accepted", "dispatching", "running", "succeeded", "failed", "needs_review"] | None
    ) = None

    @model_validator(mode="after")
    def consistent_result(self) -> "ResponsePayload":
        if self.ok == (self.error is not None):
            raise ValueError("response success and error conflict")
        settings = self.request_type.startswith("settings.")
        learning = self.request_type.startswith("learning.")
        imu = self.request_type.startswith("imu.calibration.")
        if imu and (self.data is not None) != self.ok:
            raise ValueError("imu_response_data")
        module = self.request_type.startswith("module.")
        if module and (self.data is not None) != self.ok:
            raise ValueError("module_response_data")
        if learning and (self.data is not None) != self.ok:
            raise ValueError("learning_response_data")
        workspace = self.request_type in WORKSPACE_REQUEST_TYPES
        task = self.request_type == "task.execution.command"
        if (workspace or task) and (self.data is not None) != self.ok:
            raise ValueError("response data does not match its request")
        # //Compatible: older navigation/query replies omit task details.
        optional_manual = self.request_type == "control.acquire"
        optional_task = self.request_type in {
            "navigation.goal",
            "navigation.return_home",
            "operation.query",
        }
        if self.data is not None:
            if not self.ok or not (
                workspace
                or task
                or optional_task
                or optional_manual
                or settings
                or learning
                or imu
                or module
            ):
                raise ValueError("response data does not match its request")
            if module:
                if self.request_type == "module.status":
                    ModuleRecoverySnapshot.model_validate(self.data)
                elif self.request_type == "module.restart":
                    ModuleRestartReceipt.model_validate(self.data)
                else:
                    ModuleRestartResult.model_validate(self.data)
            elif imu:
                ImuCalibrationStatus.model_validate(self.data)
            elif learning:
                dto = (
                    LearningStartReceipt
                    if self.request_type == "learning.start"
                    else LearningStatus
                )
                dto.model_validate(self.data)
            elif optional_task:
                TaskNavigationState.model_validate(self.data)
            elif task:
                TaskCommandReceiptPayload.model_validate(self.data)
            elif optional_manual:
                PreparedAuthorityPayload.model_validate(self.data)
        return self

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        result: dict[str, object] = serialized_object(handler(self))
        # //Compatible: strict v1 peers accept the original response fields.
        if self.data is None and self.request_type != "settings.result":
            result.pop("data", None)
        return result


class ResponseEnvelope(responses.TypedResponseEnvelope):
    """//Compatible: retain the old import at the concrete codec boundary."""

    @model_validator(mode="before")
    @classmethod
    def legacy_payload(cls, value: object) -> object:
        if isinstance(value, dict) and isinstance(value.get("payload"), ResponsePayload):
            value = dict(value)
            value["payload"] = value["payload"].model_dump(mode="python")
        return value


VideoEnvelope = VideoSdpEnvelope | VideoCandidateEnvelope | VideoCloseEnvelope

OperationRequest = (
    tasks.TaskCreateRequest
    | tasks.TaskUpdateRequest
    | tasks.TaskDeleteRequest
    | tasks.TaskEnableRequest
    | tasks.HomeSetRequest
    | tasks.NavigationGoalRequest
    | tasks.NavigationReturnHomeRequest
    | tasks.WaypointCreateRequest
    | tasks.OperationQueryRequest
    | mapping.MapCreateRequest
    | mapping.MapActivateRequest
    | mapping.MapDeleteRequest
    | mapping.MapCalibrateRequest
    | mapping.MapHomeRequest
    | mapping.MapExportRequest
    | mapping.MapImportRequest
    | mapping.MapClearRequest
)
WorkspaceReadRequest = (
    workspace.TaskGetRequest
    | workspace.WaypointListRequest
    | workspace.MapManifestRequest
    | workspace.MapTileRequest
)
TypedSettingsEnvelope = SettingsGetEnvelope | settings.SettingsApplyRequest | SettingsResultEnvelope
Envelope = Annotated[
    ModuleStatusEnvelope
    | ModuleRestartEnvelope
    | ModuleRestartStatusEnvelope
    | SimpleEnvelope
    | TaskExecutionEnvelope
    | ImuCalibrationStartEnvelope
    | ImuCalibrationStatusEnvelope
    | LearningStartEnvelope
    | LearningStatusEnvelope
    | SettingsGetEnvelope
    | settings.SettingsApplyRequest
    | SettingsResultEnvelope
    | ManualIntentEnvelope
    | RecoveryEnvelope
    | tasks.TaskCreateRequest
    | tasks.TaskUpdateRequest
    | tasks.TaskDeleteRequest
    | tasks.TaskEnableRequest
    | tasks.HomeSetRequest
    | tasks.NavigationGoalRequest
    | tasks.NavigationReturnHomeRequest
    | tasks.WaypointCreateRequest
    | tasks.OperationQueryRequest
    | mapping.MapCreateRequest
    | mapping.MapActivateRequest
    | mapping.MapDeleteRequest
    | mapping.MapCalibrateRequest
    | mapping.MapHomeRequest
    | mapping.MapExportRequest
    | mapping.MapImportRequest
    | mapping.MapClearRequest
    | workspace.TaskGetRequest
    | workspace.WaypointListRequest
    | workspace.MapManifestRequest
    | workspace.MapTileRequest
    | MapCatalogEnvelope
    | SnapshotEnvelope
    | ResponseEnvelope,
    Field(discriminator="type"),
]
Frame = Annotated[
    ModuleStatusEnvelope
    | ModuleRestartEnvelope
    | ModuleRestartStatusEnvelope
    | SimpleEnvelope
    | TaskExecutionEnvelope
    | ImuCalibrationStartEnvelope
    | ImuCalibrationStatusEnvelope
    | LearningStartEnvelope
    | LearningStatusEnvelope
    | SettingsGetEnvelope
    | settings.SettingsApplyRequest
    | SettingsResultEnvelope
    | ManualIntentEnvelope
    | RecoveryEnvelope
    | tasks.TaskCreateRequest
    | tasks.TaskUpdateRequest
    | tasks.TaskDeleteRequest
    | tasks.TaskEnableRequest
    | tasks.HomeSetRequest
    | tasks.NavigationGoalRequest
    | tasks.NavigationReturnHomeRequest
    | tasks.WaypointCreateRequest
    | tasks.OperationQueryRequest
    | mapping.MapCreateRequest
    | mapping.MapActivateRequest
    | mapping.MapDeleteRequest
    | mapping.MapCalibrateRequest
    | mapping.MapHomeRequest
    | mapping.MapExportRequest
    | mapping.MapImportRequest
    | mapping.MapClearRequest
    | workspace.TaskGetRequest
    | workspace.WaypointListRequest
    | workspace.MapManifestRequest
    | workspace.MapTileRequest
    | MapCatalogEnvelope
    | SnapshotEnvelope
    | ResponseEnvelope
    | VideoSdpEnvelope
    | VideoCandidateEnvelope
    | VideoCloseEnvelope,
    Field(discriminator="type"),
]
_adapter: TypeAdapter[Envelope] = TypeAdapter(Envelope)
_frame_adapter: TypeAdapter[Frame] = TypeAdapter(Frame)
MAX_MESSAGE_BYTES = 65536


def validate_envelope(raw: bytes, expected_robot_id: str) -> Envelope:
    """Validate a bounded message for the authenticated robot."""
    if len(raw) > MAX_MESSAGE_BYTES:
        raise ValueError("message too large")
    try:
        envelope = _adapter.validate_json(raw)
    except (ValidationError, ValueError) as exc:
        raise ValueError("invalid envelope") from exc
    if envelope.robot_id != expected_robot_id:
        raise ValueError("wrong robot")
    return envelope


def validate_frame(raw: bytes, expected_robot_id: str) -> Envelope | VideoEnvelope:
    """Like `validate_envelope`, and also accepts video signaling for the relay to forward."""
    if len(raw) > MAX_MESSAGE_BYTES:
        raise ValueError("message too large")
    try:
        frame = _frame_adapter.validate_json(raw)
    except (ValidationError, ValueError) as exc:
        raise ValueError("invalid envelope") from exc
    if frame.robot_id != expected_robot_id:
        raise ValueError("wrong robot")
    return frame


def serialize_envelope(
    envelope: Envelope
    | VideoEnvelope
    | OperationEnvelope
    | WorkspaceEnvelope
    | SettingsApplyEnvelope
    | responses.TypedResponseEnvelope,
) -> bytes:
    """Serialize a validated envelope with the same size bound as input."""
    try:
        # //Compatible: old public constructors forward through the concrete codec only.
        value = (
            envelope.model_dump(mode="python")
            if isinstance(
                envelope,
                (
                    OperationEnvelope,
                    WorkspaceEnvelope,
                    SettingsApplyEnvelope,
                    responses.TypedResponseEnvelope,
                ),
            )
            else envelope
        )
        validated = _frame_adapter.validate_python(value)
    except ValidationError as exc:
        raise ValueError("invalid envelope") from exc
    excluded: dict[str, set[str]] = {}
    if isinstance(validated, SimpleEnvelope):
        excluded["payload"] = {
            name for name in ("gesture", "authority_id") if getattr(validated.payload, name) is None
        }
    raw = _frame_adapter.dump_json(validated, exclude=excluded)
    if len(raw) > MAX_MESSAGE_BYTES:
        raise ValueError("message too large")
    return raw


_ABSENT_RESPONSE_DATA: tuple[ConditionalOmission, ...] = (
    ConditionalOmission("data", "none", root="success"),
    ConditionalOmission("data", "none", root="failure"),
)

_CONTROLLER_CONTEXT: tuple[ConditionalOmission, ...] = (
    ConditionalOmission("controller_generation", "none"),
)

_MANUAL_CONTEXT: tuple[ConditionalOmission, ...] = _CONTROLLER_CONTEXT + (
    ConditionalOmission("payload.authority_id", "none"),
    ConditionalOmission("payload.gesture", "none"),
)

_TASK_EDIT_OMISSIONS: tuple[ConditionalOmission, ...] = (
    ConditionalOmission("payload.body.name", "unset"),
    ConditionalOmission("payload.body.grid_id", "unset"),
)

_MANIFEST_DEFAULT_OMISSIONS: tuple[ConditionalOmission, ...] = (
    ConditionalOmission("data.display_only", "default", root="success"),
    ConditionalOmission("data.waypoint_writes", "default", root="success"),
    ConditionalOmission("data.navigation_ready", "default", root="success"),
    ConditionalOmission("data.raster_version", "none", root="success"),
    ConditionalOmission("data.raster_batch", "none", root="success"),
    ConditionalOmission("data.raster_page", "none", root="success"),
)

_SNAPSHOT_OMISSIONS: tuple[ConditionalOmission, ...] = (
    ConditionalOmission("payload.scan_layer", "none"),
    ConditionalOmission("payload.local_observations", "none"),
    ConditionalOmission("payload.local_observations.odometry", "none"),
    ConditionalOmission("payload.local_observations.lidar", "none"),
    ConditionalOmission("payload.module_recovery", "none"),
    ConditionalOmission("payload.performance", "none"),
    ConditionalOmission("payload.mapping_protocol_version", "none"),
    ConditionalOmission("payload.vehicle_ui", "none"),
    ConditionalOmission("payload.manual_controller_generation", "none"),
    ConditionalOmission("payload.manual_agent_epoch", "none"),
    ConditionalOmission("payload.map_grid_id", "none"),
    ConditionalOmission("payload.map_generation", "none"),
    ConditionalOmission("payload.route_progress", "none"),
    ConditionalOmission("payload.navigation_block_reason", "none"),
    ConditionalOmission("payload.robot_pose", "none"),
    ConditionalOmission("payload.scan_points", "empty"),
    ConditionalOmission("payload.navigation_ready", "unset"),
    ConditionalOmission("payload.chassis_link", "none"),
    ConditionalOmission("payload.chassis_paused", "none"),
    ConditionalOmission("payload.tasks.*.name", "none"),
    ConditionalOmission("payload.vehicle_ui.observation", "unset"),
    ConditionalOmission("payload.vehicle_ui.module_faults", "unset"),
    ConditionalOmission("payload.vehicle_ui.vehicle_telemetry", "unset"),
    ConditionalOmission("payload.vehicle_ui.vehicle_telemetry.imu_yaw", "unset"),
    ConditionalOmission("payload.vehicle_ui.task.name", "unset"),
    ConditionalOmission("payload.vehicle_ui.task.definition_task_id", "unset"),
    ConditionalOmission("payload.vehicle_ui.module_faults.*.lost", "unset"),
    ConditionalOmission("payload.vehicle_ui.module_faults.*.pid", "unset"),
    ConditionalOmission("payload.vehicle_ui.module_faults.*.returncode", "unset"),
    ConditionalOmission("payload.vehicle_ui.module_faults.*.component", "unset"),
    ConditionalOmission("payload.vehicle_ui.module_faults.*.resource_module", "unset"),
    ConditionalOmission("payload.vehicle_ui.module_faults.*.process_start", "unset"),
)


def _frame_request(
    name: str,
    model: type[BaseModel],
    success: type[BaseModel],
    *,
    direction: Literal[
        "controller_to_agent", "agent_to_controller", "bidirectional"
    ] = "controller_to_agent",
    output_omissions: tuple[ConditionalOmission, ...] = (),
    response_omissions: tuple[ConditionalOmission, ...] = _ABSENT_RESPONSE_DATA,
) -> ContractSpec:
    """Associate one concrete request with its response payload and serializer rules."""
    return ContractSpec(
        name,
        "frame",
        direction,
        model,
        model,
        success_model=success,
        failure_model=responses.Failure,
        conditional_omissions=output_omissions + response_omissions,
    )


def _http_endpoint(
    name: str,
    method: Literal["GET", "POST", "DELETE"],
    path: str,
    status_code: int,
    input_model: type[BaseModel] | None,
    output_model: type[BaseModel] | None,
) -> ContractSpec:
    """Describe one existing HTTP body pair; None preserves bodyless endpoints."""
    return ContractSpec(
        name,
        "http",
        "client_to_cloud",
        input_model,
        output_model,
        failure_model=http.HttpErrorData,
        http_method=method,
        http_path=path,
        status_code=status_code,
    )


_CONTRACT_SPECS: tuple[ContractSpec, ...] = (
    _frame_request(
        "control.acquire",
        manual.ControlAcquireRequest,
        responses.ControlAcquireSuccess,
        output_omissions=_MANUAL_CONTEXT,
    ),
    _frame_request(
        "control.release",
        manual.ControlReleaseRequest,
        responses.ControlReleaseSuccess,
        output_omissions=_MANUAL_CONTEXT,
    ),
    _frame_request(
        "drive.stop",
        manual.DriveStopRequest,
        responses.DriveStopSuccess,
        output_omissions=_MANUAL_CONTEXT,
    ),
    _frame_request(
        "safety.estop",
        manual.SafetyEstopRequest,
        responses.SafetyEstopSuccess,
        output_omissions=_MANUAL_CONTEXT,
    ),
    _frame_request("safety.estop.reset", manual.EstopResetRequest, responses.EstopResetSuccess),
    _frame_request(
        "safety.fault.recover", manual.FaultRecoverRequest, responses.FaultRecoverSuccess
    ),
    _frame_request(
        "task.create",
        tasks.TaskCreateRequest,
        responses.TaskCreateSuccess,
        output_omissions=_TASK_EDIT_OMISSIONS,
    ),
    _frame_request(
        "task.update",
        tasks.TaskUpdateRequest,
        responses.TaskUpdateSuccess,
        output_omissions=_TASK_EDIT_OMISSIONS,
    ),
    _frame_request("task.delete", tasks.TaskDeleteRequest, responses.TaskDeleteSuccess),
    _frame_request("task.enable", tasks.TaskEnableRequest, responses.TaskEnableSuccess),
    _frame_request("home.set", tasks.HomeSetRequest, responses.HomeSetSuccess),
    _frame_request("navigation.goal", tasks.NavigationGoalRequest, responses.NavigationGoalSuccess),
    _frame_request(
        "navigation.return_home",
        tasks.NavigationReturnHomeRequest,
        responses.NavigationReturnHomeSuccess,
    ),
    _frame_request("waypoint.create", tasks.WaypointCreateRequest, responses.WaypointCreateSuccess),
    _frame_request("operation.query", tasks.OperationQueryRequest, responses.OperationQuerySuccess),
    _frame_request("map.create", mapping.MapCreateRequest, responses.MapCreateSuccess),
    _frame_request("map.activate", mapping.MapActivateRequest, responses.MapActivateSuccess),
    _frame_request("map.delete", mapping.MapDeleteRequest, responses.MapDeleteSuccess),
    _frame_request("map.calibrate", mapping.MapCalibrateRequest, responses.MapCalibrateSuccess),
    _frame_request("map.home", mapping.MapHomeRequest, responses.MapHomeSuccess),
    _frame_request("map.export", mapping.MapExportRequest, responses.MapExportSuccess),
    _frame_request("map.import", mapping.MapImportRequest, responses.MapImportSuccess),
    _frame_request("map.clear", mapping.MapClearRequest, responses.MapClearSuccess),
    _frame_request("task.get", workspace.TaskGetRequest, responses.TaskGetSuccess),
    _frame_request(
        "waypoint.list",
        workspace.WaypointListRequest,
        responses.WaypointListSuccess,
        output_omissions=(ConditionalOmission("payload.cursor", "none"),),
    ),
    _frame_request(
        "map.manifest",
        workspace.MapManifestRequest,
        responses.MapManifestSuccess,
        output_omissions=(
            ConditionalOmission("payload.raster_read", "none"),
            ConditionalOmission("raster_owner", "none"),
        ),
        response_omissions=_ABSENT_RESPONSE_DATA + _MANIFEST_DEFAULT_OMISSIONS,
    ),
    _frame_request(
        "map.tile",
        workspace.MapTileRequest,
        responses.MapTileSuccess,
        output_omissions=(
            ConditionalOmission("payload.read_id", "none"),
            ConditionalOmission("raster_owner", "none"),
        ),
    ),
    _frame_request(
        "video.offer",
        video.VideoOfferRequest,
        responses.VideoOfferSuccess,
        output_omissions=(ConditionalOmission("payload.service_run_id", "none"),),
    ),
    # Current wire direction; this metadata is not a sendVideo construction permission.
    _frame_request(
        "video.answer",
        video.VideoAnswerRequest,
        responses.VideoAnswerSuccess,
        output_omissions=(ConditionalOmission("payload.service_run_id", "none"),),
        direction="agent_to_controller",
    ),
    ContractSpec(
        "drive.intent",
        "frame",
        "controller_to_agent",
        ManualIntentEnvelope,
        ManualIntentEnvelope,
        conditional_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request(
        "settings.get",
        SettingsGetEnvelope,
        responses.SettingsGetSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request(
        "settings.apply",
        settings.SettingsApplyRequest,
        responses.SettingsApplySuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    # //Compatible: settings.result preserves null data for both success and failure.
    _frame_request(
        "settings.result",
        SettingsResultEnvelope,
        responses.SettingsResultSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
        response_omissions=(),
    ),
    _frame_request(
        "imu.calibration.start",
        ImuCalibrationStartEnvelope,
        responses.ImuCalibrationStartSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request(
        "imu.calibration.status",
        ImuCalibrationStatusEnvelope,
        responses.ImuCalibrationStatusSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request(
        "learning.start",
        LearningStartEnvelope,
        responses.LearningStartSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request(
        "learning.status",
        LearningStatusEnvelope,
        responses.LearningStatusSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request(
        "module.status",
        ModuleStatusEnvelope,
        responses.ModuleStatusSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request(
        "module.restart",
        ModuleRestartEnvelope,
        responses.ModuleRestartSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request(
        "module.restart.status",
        ModuleRestartStatusEnvelope,
        responses.ModuleRestartStatusSuccess,
        output_omissions=_CONTROLLER_CONTEXT,
    ),
    _frame_request("task.execution.command", TaskExecutionEnvelope, responses.TaskExecutionSuccess),
    _frame_request("map.catalog", MapCatalogEnvelope, responses.MapCatalogSuccess),
    ContractSpec(
        "snapshot",
        "frame",
        "agent_to_controller",
        SnapshotEnvelope,
        SnapshotEnvelope,
        aliases=(
            FieldAlias("payload.vehicle_ui.schema_version", "schema"),
            FieldAlias("payload.vehicle_ui.vehicle_telemetry.schema_version", "schema"),
        ),
        conditional_omissions=_SNAPSHOT_OMISSIONS,
    ),
    ContractSpec(
        "response",
        "frame",
        "agent_to_controller",
        responses.TypedResponseEnvelope,
        responses.TypedResponseEnvelope,
        conditional_omissions=(
            ConditionalOmission("controller_generation", "none"),
            ConditionalOmission("payload.data", "none", unless_request_type=("settings.result",)),
        ),
    ),
    _frame_request(
        "video.candidate",
        VideoCandidateEnvelope,
        responses.VideoCandidateSuccess,
        direction="bidirectional",
    ),
    _frame_request(
        "video.close",
        VideoCloseEnvelope,
        responses.VideoCloseSuccess,
        direction="bidirectional",
        output_omissions=(ConditionalOmission("payload.authority_id", "none"),),
    ),
    ContractSpec(
        "heartbeat.request", "heartbeat", "agent_to_cloud", HeartbeatRequest, HeartbeatRequest
    ),
    ContractSpec(
        "heartbeat.reply",
        "heartbeat",
        "cloud_to_agent",
        transport.HeartbeatReply,
        transport.HeartbeatReply,
    ),
    ContractSpec(
        "control.connection",
        "connection",
        "cloud_to_controller",
        transport.ControlConnection,
        transport.ControlConnection,
    ),
    ContractSpec(
        "logs.query",
        "logs",
        "client_to_cloud",
        logs.LogQueryRequest,
        logs.LogPageSuccess,
        failure_model=logs.LogFailure,
    ),
    ContractSpec(
        "logs.download",
        "logs",
        "client_to_cloud",
        logs.LogDownloadRequest,
        logs.LogDownloadSuccess,
        failure_model=logs.LogFailure,
    ),
    ContractSpec(
        "logs.follow",
        "logs",
        "client_to_cloud",
        logs.LogFollowRequest,
        logs.LogPageSuccess,
        failure_model=logs.LogFailure,
    ),
    ContractSpec(
        "logs.agent.request", "logs", "cloud_to_agent", logs.AgentLogRequest, logs.AgentLogRequest
    ),
    ContractSpec(
        "logs.agent.close", "logs", "cloud_to_agent", logs.AgentLogClose, logs.AgentLogClose
    ),
    ContractSpec(
        "logs.agent.success", "logs", "agent_to_cloud", logs.AgentLogSuccess, logs.AgentLogSuccess
    ),
    ContractSpec(
        "logs.agent.failure", "logs", "agent_to_cloud", logs.AgentLogFailure, logs.AgentLogFailure
    ),
    _http_endpoint(
        "http.session.create", "POST", "/api/session", 200, http.LoginBody, http.SessionData
    ),
    _http_endpoint("http.session.delete", "DELETE", "/api/session", 204, None, None),
    _http_endpoint(
        "http.pairing_codes.create", "POST", "/api/pairing-codes", 201, None, http.PairingCodeData
    ),
    _http_endpoint(
        "http.devices.pair", "POST", "/api/devices/pair", 200, http.PairBody, http.PairedDeviceData
    ),
    _http_endpoint("http.robots.list", "GET", "/api/robots", 200, None, http.RobotsData),
    _http_endpoint("http.robots.delete", "DELETE", "/api/robots/{robot_id}", 204, None, None),
)


def contract_specs() -> tuple[ContractSpec, ...]:
    """Return the immutable exporter specification in protocol order.

    Models own field definitions; explicit metadata records serializer exceptions.
    Legacy Frame/producer integration still belongs to task 2.
    """
    return _CONTRACT_SPECS
