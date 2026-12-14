"""Shared snapshot protocol DTOs."""

from typing import Annotated, Literal

from pydantic import (
    AfterValidator,
    ConfigDict,
    Field,
    FiniteFloat,
    SerializerFunctionWrapHandler,
    model_serializer,
    model_validator,
)
from typing_extensions import Self

from senior_contracts.base import MAX_SAFE_WEB_INTEGER as _MAX_SAFE_WEB_INTEGER
from senior_contracts.base import OpenBody, ShortText, StrictModel
from senior_contracts.json_types import JsonObject, serialized_object
from senior_contracts.mapping import MapRefPayload
from senior_contracts.navigation import RouteProgress
from senior_contracts.recovery import ModuleRecoverySnapshot
from senior_contracts.tasks import TaskSummaryPayload
from senior_contracts.transport import EnvelopeBase

MAX_LIDAR_PREVIEW_POINTS = 180


class BodyAverage(OpenBody):
    vx: float
    vy: float
    wz: float


class BodyReference(OpenBody):
    kind: Literal["independent_body"]
    average: BodyAverage
    source: str
    age_seconds: float
    stale: bool


class RuntimeObservation(OpenBody):
    status: Literal["current", "missing", "revoked", "ipc_unavailable"]
    last_sampled_steady: float | None = None
    age_seconds: float | None = None


class TaskExecutionView(OpenBody):
    task_id: str
    version: int
    phase: str
    completed: int
    total: int
    stopped_for: str | None
    allowed_actions: list[str]
    name: str | None = None
    definition_task_id: str | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        for name in ("name", "definition_task_id"):
            if name not in self.model_fields_set:
                value.pop(name, None)
        return value


class ModuleFault(StrictModel):
    # //Compatible: lifecycle facts may carry extra diagnostic JSON fields.
    model_config = ConfigDict(extra="allow")
    __pydantic_extra__: JsonObject
    module: str
    phase: str
    detail: str
    lost: int | None = None
    pid: int | None = None
    returncode: int | None = None
    component: str | None = None
    resource_module: str | None = None
    process_start: int | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        return {
            key: item
            for key, item in value.items()
            if key not in type(self).model_fields or key in self.model_fields_set
        }


class UIManualAuthority(OpenBody):
    authority_id: str
    state: Literal["prepared", "active", "closed"]


class ImuYaw(StrictModel):
    """Signed body gyro integral since startup, timestamped independently of attitude."""

    stamp_ns: str = Field(pattern=r"^[1-9][0-9]{0,18}$")
    rad: FiniteFloat


class VehicleTelemetry(StrictModel):
    """Display-only native sample. Nanosecond identities stay exact in JavaScript."""

    model_config = ConfigDict(populate_by_name=True)
    schema_version: Literal[1] = Field(alias="schema")
    source_id: str
    sequence: int
    body_frame: str
    linear_unit: Literal["m/s"]
    angular_unit: Literal["rad/s"]
    attitude_unit: Literal["rad"]
    interval_start_ns: str | None
    interval_end_ns: str
    valid: bool
    reason: str
    vx_mps: float | None
    vy_mps: float | None
    wz_rad_s: float | None
    imu_stamp_ns: str | None
    imu_frame: str | None
    pitch_rad: float | None
    roll_rad: float | None
    # //Compatible: previous native encoders omit this extension entirely.
    imu_yaw: ImuYaw | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> JsonObject:
        value: JsonObject = handler(self)
        if "schema_version" in value:
            value["schema"] = value.pop("schema_version")
        # //Compatible: do not add a null key when forwarding an older sample.
        if "imu_yaw" not in self.model_fields_set:
            value.pop("imu_yaw", None)
        return value


class VehicleUI(StrictModel):
    # //Compatible: existing display extensions are passed through, never used for admission.
    model_config = ConfigDict(extra="allow", populate_by_name=True)
    __pydantic_extra__: JsonObject
    schema_version: Literal[1] = Field(alias="schema")
    sequence: int
    mode: str
    reason: str
    estop_revision: int
    fault_revision: int
    confirmed_estop_status: str
    body_reference: BodyReference | None
    wheel_linear_mps: float | None
    # //Compatible: previous Agents omit this display extension.
    vehicle_telemetry: VehicleTelemetry | None = None
    task: TaskExecutionView | None
    allowed_actions: list[str]
    capabilities: list[str]
    manual_authority: UIManualAuthority | None
    observation: RuntimeObservation | None = None
    module_faults: dict[str, ModuleFault] = Field(default_factory=dict)

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        if "schema_version" in value:
            value["schema"] = value.pop("schema_version")
        for name in ("observation", "module_faults", "vehicle_telemetry"):
            if name not in self.model_fields_set:
                value.pop(name, None)
        return value


class HomePayload(StrictModel):
    waypoint_id: ShortText
    map_ref: MapRefPayload
    status: ShortText
    # //Compatible: old snapshots have no saved Home coordinates.
    pose: "RobotPosePayload | None" = None


class ScanPointPayload(StrictModel):
    x: float
    y: float


def _paired_coordinates(values: list[float]) -> list[float]:
    if len(values) % 2:
        raise ValueError("scan coordinates require x/y pairs")
    return values


# //Compatible: accept legacy point objects without rebuilding them for flat scans.
ScanCoordinates = Annotated[
    Annotated[
        list[FiniteFloat],
        Field(max_length=2 * MAX_LIDAR_PREVIEW_POINTS),
        AfterValidator(_paired_coordinates),
    ]
    | Annotated[list[ScanPointPayload], Field(max_length=MAX_LIDAR_PREVIEW_POINTS)],
    Field(union_mode="left_to_right"),
]


def scan_point_count(points: ScanCoordinates) -> int:
    return len(points) if points and isinstance(points[0], ScanPointPayload) else len(points) // 2


class ScanLayerPayload(StrictModel):
    """Display-only Q identity and its original vehicle monotonic deadline."""

    map_ref: MapRefPayload
    map_generation: ShortText
    backend_boot: ShortText
    source_id: str = Field(pattern=r"^[0-9a-f]{64}$")
    sequence: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    sampled_at: float = Field(ge=0)
    expires_at: float = Field(ge=0)
    remaining_s: float = Field(ge=0, le=0.5)
    hit_count: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    preview_count: int = Field(ge=0, le=MAX_LIDAR_PREVIEW_POINTS)
    display_mode: Literal["preview"]
    valid: bool

    @model_validator(mode="after")
    def display_bounds(self) -> "ScanLayerPayload":
        if (
            self.map_ref.reference_revision > _MAX_SAFE_WEB_INTEGER
            or not 0 <= self.expires_at - self.sampled_at <= 0.5
            or self.preview_count > self.hit_count
            or (not self.valid and self.preview_count != 0)
        ):
            raise ValueError("invalid display observation")
        return self


class RobotPosePayload(ScanPointPayload):
    yaw: float


class VehicleDimensions(StrictModel):
    """Overall chassis length and width in metres, including the wheels."""

    length_m: FiniteFloat = Field(gt=0)
    width_m: FiniteFloat = Field(gt=0)


class LocalSensorSample(StrictModel):
    frame: ShortText
    source_id: str = Field(pattern=r"^[a-f0-9]{64}$")
    sequence: int = Field(ge=1, le=_MAX_SAFE_WEB_INTEGER)
    stamp_ns: str = Field(pattern=r"^(0|[1-9][0-9]{0,18})$")
    sampled_at: float = Field(ge=0)
    expires_at: float = Field(gt=0)
    remaining_s: float = Field(gt=0)

    @model_validator(mode="after")
    def sample_deadline(self) -> "LocalSensorSample":
        if (
            self.expires_at <= self.sampled_at
            or self.remaining_s > self.expires_at - self.sampled_at
        ):
            raise ValueError("invalid local observation deadline")
        return self

    def at(self, now: float) -> Self | None:
        remaining = min(self.remaining_s, self.expires_at - now)
        if now < self.sampled_at or remaining <= 0:
            return None
        sample = self.model_copy()
        sample.remaining_s = remaining
        return sample


class LocalOdometry(LocalSensorSample):
    child_frame: ShortText
    pose: RobotPosePayload


class LocalLidar(LocalSensorSample):
    points: ScanCoordinates


class LocalObservations(StrictModel):
    """Independent display geometry, with no map or navigation authority."""

    odometry: LocalOdometry | None = None
    lidar: LocalLidar | None = None

    def at(self, now: float) -> "LocalObservations | None":
        odometry = self.odometry.at(now) if self.odometry is not None else None
        lidar = self.lidar.at(now) if self.lidar is not None else None
        return LocalObservations(odometry=odometry, lidar=lidar) if odometry or lidar else None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        # //Compatible: either device can be absent.
        return {
            key: value
            for key, value in serialized_object(handler(self)).items()
            if value is not None
        }


class ModulePerformance(StrictModel):
    name: Literal["video", "navigation", "mapping"]
    status: Literal["running", "inactive", "unavailable"]
    cpu_percent: float | None = Field(default=None, ge=0, le=100)
    rss_bytes: int | None = Field(default=None, ge=0)
    process_count: int = Field(ge=0, le=128)


class PerformancePayload(StrictModel):
    """CPU shares use all visible CPUs; RSS sums may count shared pages twice.

    procfs scope is deliberately explicit: container/cgroup quotas are not host
    CPU capacity and must not be inferred from these counters.
    """

    sequence: int = Field(ge=1)
    sampled_at: float
    interval_s: float | None = Field(default=None, gt=0)
    scope: Literal["procfs_visible"] = "procfs_visible"
    cpu_count: int = Field(ge=0)
    cpu_percent: float | None = Field(default=None, ge=0, le=100)
    memory_total_bytes: int | None = Field(default=None, gt=0)
    memory_used_bytes: int | None = Field(default=None, ge=0)
    modules: list[ModulePerformance] = Field(max_length=3)


class SnapshotPayload(StrictModel):
    """The robot's own view of itself, pushed on connect and after each change."""

    module_recovery: ModuleRecoverySnapshot | None = None

    # //Compatible: older vehicles omit resource telemetry.
    performance: PerformancePayload | None = None
    # //Compatible: older managers do not understand lifecycle catalog commands.
    mapping_protocol_version: Literal[1, 2] | None = None
    connected: bool
    localized: bool
    map_ref: MapRefPayload | None
    home: HomePayload | None
    task_revision: int = Field(ge=0)
    runnable_task_ids: list[ShortText] = Field(max_length=200)
    execution_status: str = Field(min_length=1, max_length=64)
    collected_at: float
    # Set only by the cloud when it sends its cached copy to a browser; an agent may omit both.
    stale: bool = False
    last_synced_at: float | None = None
    tasks: list[TaskSummaryPayload] = Field(default_factory=list, max_length=200)
    # home_edit.revision. 0 is the store's answer when that row does not exist yet.
    home_revision: int = Field(default=0, ge=0)
    map_generation: ShortText | None = None
    # //Compatible: absent on legacy snapshots; map_generation remains their grid ID.
    map_grid_id: ShortText | None = None
    route_progress: RouteProgress | None = None
    navigation_ready: bool = False
    # //Compatible: legacy snapshots have no live geometry.
    robot_pose: RobotPosePayload | None = None
    # //Compatible: older vehicles do not report measured dimensions.
    vehicle_dimensions: VehicleDimensions | None = None
    navigation_block_reason: str | None = Field(default=None, max_length=256)
    scan_points: ScanCoordinates = Field(default_factory=list)
    # //Compatible: legacy points do not establish qualified current coverage.
    scan_layer: ScanLayerPayload | None = None
    # //Compatible: earlier vehicles report only qualified map overlays.
    local_observations: LocalObservations | None = None
    # //Compatible: absent on unmigrated vehicles; never fabricate a new capability.
    vehicle_ui: VehicleUI | None = None
    # Relay-only owner metadata; stripped before control-socket delivery.
    manual_controller_generation: int | None = None
    manual_agent_epoch: int | None = None

    @model_validator(mode="after")
    def scan_count(self) -> "SnapshotPayload":
        if self.scan_layer is not None and self.scan_layer.preview_count != scan_point_count(
            self.scan_points
        ):
            raise ValueError("scan preview count mismatch")
        return self

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        result: dict[str, object] = serialized_object(handler(self))
        for optional in (
            "scan_layer",
            "local_observations",
            "module_recovery",
            "performance",
            "mapping_protocol_version",
            "vehicle_dimensions",
            "vehicle_ui",
            "manual_controller_generation",
            "manual_agent_epoch",
        ):
            if getattr(self, optional) is None:
                result.pop(optional, None)
        # //Compatible: do not add even a null field to legacy snapshot bytes.
        if self.map_grid_id is None:
            result.pop("map_grid_id", None)
        # //Compatible: omit generation in snapshots without a qualified source.
        if self.map_generation is None:
            result.pop("map_generation", None)
        if self.route_progress is None:
            result.pop("route_progress", None)
        # //Compatible: omit optional geometry when the source has no live observation.
        if self.navigation_block_reason is None:
            result.pop("navigation_block_reason", None)
        if self.robot_pose is None:
            result.pop("robot_pose", None)
        if not self.scan_points:
            result.pop("scan_points", None)
        # //Compatible: a missing readiness bit keeps the legacy manifest fallback.
        if "navigation_ready" not in self.model_fields_set:
            result.pop("navigation_ready", None)
        return result


class SnapshotEnvelope(EnvelopeBase):
    type: Literal["snapshot"]
    payload: SnapshotPayload
