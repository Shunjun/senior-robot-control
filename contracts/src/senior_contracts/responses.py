"""Request-correlated response payloads for producer/consumer migration."""

from typing import Literal

from pydantic import Field, SerializerFunctionWrapHandler, model_serializer

from senior_contracts.base import MAX_SAFE_WEB_INTEGER, StrictModel
from senior_contracts.errors import ErrorCode
from senior_contracts.imu_calibration import ImuCalibrationStatus
from senior_contracts.json_types import serialized_object
from senior_contracts.learning import LearningStartReceipt, LearningStatus
from senior_contracts.manual import PreparedAuthorityPayload
from senior_contracts.mapping import MapCatalogData
from senior_contracts.recovery import (
    ModuleRecoverySnapshot,
    ModuleRestartReceipt,
    ModuleRestartResult,
)
from senior_contracts.settings import SettingsGetData, SettingsResultData
from senior_contracts.tasks import TaskCommandReceiptPayload, TaskNavigationState
from senior_contracts.transport import EnvelopeBase
from senior_contracts.workspace import MapManifestData, MapTileData, TaskGetData, WaypointListData

OperationStatus = Literal[
    "accepted", "dispatching", "running", "succeeded", "failed", "needs_review"
]

RequestType = Literal[
    "control.acquire",
    "control.release",
    "drive.stop",
    "safety.estop",
    "safety.estop.reset",
    "safety.fault.recover",
    "settings.get",
    "settings.apply",
    "settings.result",
    "imu.calibration.start",
    "imu.calibration.status",
    "learning.start",
    "learning.status",
    "task.execution.command",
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
    "video.offer",
    "video.answer",
    "video.candidate",
    "video.close",
    "task.get",
    "waypoint.list",
    "map.manifest",
    "map.tile",
    "map.catalog",
    "module.status",
    "module.restart",
    "module.restart.status",
]


class ResponseFields(StrictModel):
    operation_id: str | None = None
    status: OperationStatus | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        # //Compatible: settings.result includes explicit null; other absent data is omitted.
        if value.get("data") is None and value.get("request_type") != "settings.result":
            value.pop("data", None)
        return value


class Failure(ResponseFields):
    request_type: RequestType
    ok: Literal[False]
    error: ErrorCode
    data: None = None


class SuccessFields(ResponseFields):
    ok: Literal[True]
    error: None = None


class ControlAcquireSuccess(SuccessFields):
    request_type: Literal["control.acquire"]
    data: PreparedAuthorityPayload | None = None


class ControlReleaseSuccess(SuccessFields):
    request_type: Literal["control.release"]
    data: None = None


class DriveStopSuccess(SuccessFields):
    request_type: Literal["drive.stop"]
    data: None = None


class SafetyEstopSuccess(SuccessFields):
    request_type: Literal["safety.estop"]
    data: None = None


class EstopResetSuccess(SuccessFields):
    request_type: Literal["safety.estop.reset"]
    data: None = None


class FaultRecoverSuccess(SuccessFields):
    request_type: Literal["safety.fault.recover"]
    data: None = None


class SettingsGetSuccess(SuccessFields):
    request_type: Literal["settings.get"]
    data: SettingsGetData


class SettingsApplySuccess(SuccessFields):
    request_type: Literal["settings.apply"]
    data: SettingsResultData


class SettingsResultSuccess(SuccessFields):
    request_type: Literal["settings.result"]
    data: SettingsResultData | None


class ImuCalibrationStartSuccess(SuccessFields):
    request_type: Literal["imu.calibration.start"]
    data: ImuCalibrationStatus


class ImuCalibrationStatusSuccess(SuccessFields):
    request_type: Literal["imu.calibration.status"]
    data: ImuCalibrationStatus


class LearningStartSuccess(SuccessFields):
    request_type: Literal["learning.start"]
    data: LearningStartReceipt


class LearningStatusSuccess(SuccessFields):
    request_type: Literal["learning.status"]
    data: LearningStatus


class TaskExecutionSuccess(SuccessFields):
    request_type: Literal["task.execution.command"]
    data: TaskCommandReceiptPayload


class TaskCreateSuccess(SuccessFields):
    request_type: Literal["task.create"]
    data: None = None


class TaskUpdateSuccess(SuccessFields):
    request_type: Literal["task.update"]
    data: None = None


class TaskDeleteSuccess(SuccessFields):
    request_type: Literal["task.delete"]
    data: None = None


class TaskEnableSuccess(SuccessFields):
    request_type: Literal["task.enable"]
    data: None = None


class HomeSetSuccess(SuccessFields):
    request_type: Literal["home.set"]
    data: None = None


class NavigationGoalSuccess(SuccessFields):
    request_type: Literal["navigation.goal"]
    data: TaskNavigationState | None = None


class NavigationReturnHomeSuccess(SuccessFields):
    request_type: Literal["navigation.return_home"]
    data: TaskNavigationState | None = None


class WaypointCreateSuccess(SuccessFields):
    request_type: Literal["waypoint.create"]
    data: None = None


class MapExportSuccess(SuccessFields):
    request_type: Literal["map.export"]
    data: None = None


class MapImportSuccess(SuccessFields):
    request_type: Literal["map.import"]
    data: None = None


class MapClearSuccess(SuccessFields):
    request_type: Literal["map.clear"]
    data: None = None


class MapCreateSuccess(SuccessFields):
    request_type: Literal["map.create"]
    data: None = None


class MapActivateSuccess(SuccessFields):
    request_type: Literal["map.activate"]
    data: None = None


class MapDeleteSuccess(SuccessFields):
    request_type: Literal["map.delete"]
    data: None = None


class MapCalibrateSuccess(SuccessFields):
    request_type: Literal["map.calibrate"]
    data: None = None


class MapHomeSuccess(SuccessFields):
    request_type: Literal["map.home"]
    data: None = None


class OperationQuerySuccess(SuccessFields):
    request_type: Literal["operation.query"]
    data: TaskNavigationState | None = None


class VideoOfferSuccess(SuccessFields):
    request_type: Literal["video.offer"]
    data: None = None


class VideoAnswerSuccess(SuccessFields):
    request_type: Literal["video.answer"]
    data: None = None


class VideoCandidateSuccess(SuccessFields):
    request_type: Literal["video.candidate"]
    data: None = None


class VideoCloseSuccess(SuccessFields):
    request_type: Literal["video.close"]
    data: None = None


class TaskGetSuccess(SuccessFields):
    request_type: Literal["task.get"]
    data: TaskGetData


class WaypointListSuccess(SuccessFields):
    request_type: Literal["waypoint.list"]
    data: WaypointListData


class MapManifestSuccess(SuccessFields):
    request_type: Literal["map.manifest"]
    data: MapManifestData


class MapTileSuccess(SuccessFields):
    request_type: Literal["map.tile"]
    data: MapTileData


class MapCatalogSuccess(SuccessFields):
    request_type: Literal["map.catalog"]
    data: MapCatalogData


class ModuleStatusSuccess(SuccessFields):
    request_type: Literal["module.status"]
    data: ModuleRecoverySnapshot


class ModuleRestartSuccess(SuccessFields):
    request_type: Literal["module.restart"]
    data: ModuleRestartReceipt


class ModuleRestartStatusSuccess(SuccessFields):
    request_type: Literal["module.restart.status"]
    data: ModuleRestartResult


Success = (
    ModuleStatusSuccess
    | ModuleRestartSuccess
    | ModuleRestartStatusSuccess
    | ControlAcquireSuccess
    | ControlReleaseSuccess
    | DriveStopSuccess
    | SafetyEstopSuccess
    | EstopResetSuccess
    | FaultRecoverSuccess
    | SettingsGetSuccess
    | SettingsApplySuccess
    | SettingsResultSuccess
    | ImuCalibrationStartSuccess
    | ImuCalibrationStatusSuccess
    | LearningStartSuccess
    | LearningStatusSuccess
    | TaskExecutionSuccess
    | TaskCreateSuccess
    | TaskUpdateSuccess
    | TaskDeleteSuccess
    | TaskEnableSuccess
    | HomeSetSuccess
    | NavigationGoalSuccess
    | NavigationReturnHomeSuccess
    | WaypointCreateSuccess
    | MapExportSuccess
    | MapImportSuccess
    | MapClearSuccess
    | MapCreateSuccess
    | MapActivateSuccess
    | MapDeleteSuccess
    | MapCalibrateSuccess
    | MapHomeSuccess
    | OperationQuerySuccess
    | VideoOfferSuccess
    | VideoAnswerSuccess
    | VideoCandidateSuccess
    | VideoCloseSuccess
    | TaskGetSuccess
    | WaypointListSuccess
    | MapManifestSuccess
    | MapTileSuccess
    | MapCatalogSuccess
)

Response = Success | Failure


class TypedResponseEnvelope(EnvelopeBase):
    type: Literal["response"]
    payload: Response
    controller_generation: int | None = Field(default=None, ge=1, le=MAX_SAFE_WEB_INTEGER)

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        if self.controller_generation is None:
            value.pop("controller_generation", None)
        return value
