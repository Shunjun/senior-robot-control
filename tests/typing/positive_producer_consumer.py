"""Shared constructors and the actual runtime report producer's typed slot."""

from senior_contracts.mapping import (
    MapCalibratePayload,
    MapCalibrateRequest,
    MapCalibrationBody,
    MapCatalogData,
    MapCatalogReply,
    MapCreateBody,
    MapSelectionPayload,
)
from senior_contracts.responses import SettingsGetSuccess, TypedResponseEnvelope
from senior_contracts.settings import (
    DrivingApplyPayload,
    DrivingValues,
    LoggingValues,
    SettingsCapabilities,
    SettingsGetData,
    SettingsSnapshot,
)
from senior_contracts.snapshot import SnapshotEnvelope, SnapshotPayload, VehicleUI
from senior_contracts.wire import serialize_envelope, validate_frame
from senior_motion_control.hardware_profile import HardwareMotionProfile
from senior_motion_control.runtime_reports import RuntimeReports
from senior_motion_estimation.motion_observation_adapter import NativeObservations
from senior_perception.collision import CollisionPrediction
from senior_perception.scan_access import SensorAccess, SensorAccessPorts
from senior_perception.scan_gap_compensation import ScanGapCompensator

from vehicle_core.pose_history import ReferencePose
from vehicle_core.process_resources import LatestSnapshot
from vehicle_core.runtime_state import MotionRuntimeState


def report_owner(
    reports: RuntimeReports, runtime: MotionRuntimeState
) -> LatestSnapshot[MotionRuntimeState]:
    reports.publish(runtime)
    return reports.slot


selection = MapSelectionPayload(map_ref=None, generation=0, state="none")
catalog: MapCatalogData = MapCatalogReply(
    v=1,
    robot_id="r",
    entries=[],
    selection=selection,
    runtime_available=False,
    phase="idle",
)
create = MapCreateBody(name="Map", expected_generation=0)
calibration = MapCalibrationBody(
    map_id="map",
    reference_revision=0,
    expected_generation=0,
    x=0.0,
    y=0.0,
    yaw=0.0,
)
request = MapCalibrateRequest(
    v=1,
    type="map.calibrate",
    robot_id="r",
    session_id="s",
    connection_epoch=1,
    request_id="q",
    seq=1,
    expires_at=1.0,
    payload=MapCalibratePayload(operation_id="op", body=calibration),
)
# Exercise the shared serializer/decoder alongside the actual report owner above.
decoded = validate_frame(request.model_dump_json().encode(), "r")
round_trip = validate_frame(serialize_envelope(decoded), "r")
driving = DrivingValues(
    low_linear_mps=0.0,
    high_linear_mps=1.0,
    low_angular_rps=0.0,
    high_angular_rps=1.0,
    reverse_linear_mps=0.0,
)
logging = LoggingValues()
settings = SettingsGetData(
    snapshot=SettingsSnapshot(driving=driving, logging=logging),
    capabilities=SettingsCapabilities(
        driving_defaults=driving,
        driving_minimum=driving,
        driving_maximum=driving,
        logging_defaults=logging,
    ),
    can_apply_driving=True,
)
response = TypedResponseEnvelope(
    v=1,
    type="response",
    robot_id="r",
    session_id="s",
    connection_epoch=1,
    request_id="q",
    seq=2,
    expires_at=1.0,
    payload=SettingsGetSuccess(request_type="settings.get", ok=True, data=settings),
)
parsed = TypedResponseEnvelope.model_validate_json(response.model_dump_json())
if isinstance(parsed.payload, SettingsGetSuccess):
    low_speed: float = parsed.payload.data.snapshot.driving.low_linear_mps

apply = DrivingApplyPayload(
    request_id="settings", expected_version=0, group="driving", values=driving
)
ui = VehicleUI(
    schema_version=1,
    sequence=1,
    mode="unknown",
    reason="missing",
    estop_revision=0,
    fault_revision=0,
    confirmed_estop_status="unknown",
    body_reference=None,
    wheel_linear_mps=None,
    task=None,
    allowed_actions=[],
    capabilities=[],
    manual_authority=None,
)
snapshot = SnapshotEnvelope(
    v=1,
    type="snapshot",
    robot_id="r",
    session_id="s",
    connection_epoch=1,
    request_id="snapshot",
    seq=3,
    expires_at=1.0,
    payload=SnapshotPayload(
        connected=True,
        localized=False,
        map_ref=None,
        home=None,
        task_revision=0,
        runnable_task_ids=[],
        execution_status="idle",
        collected_at=1.0,
        vehicle_ui=ui,
    ),
)
snapshot_frame = validate_frame(serialize_envelope(snapshot), "r")


def perception_consumers(
    profile: HardwareMotionProfile, producer: NativeObservations, pose: ReferencePose
) -> tuple[CollisionPrediction, ScanGapCompensator, SensorAccess]:
    producer.poses.append(pose)
    geometry = CollisionPrediction(profile)
    compensator = ScanGapCompensator(profile)
    ports = SensorAccessPorts(
        get_body_frame=lambda: "base_link",
        get_dimensions=lambda: (profile.length, profile.width),
    )
    return geometry, compensator, SensorAccess(ports)
