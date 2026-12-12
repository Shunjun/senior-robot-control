"""Agent-owned request identity and first-publication confirmation, held only in memory."""

from collections.abc import Callable
from typing import Protocol, TypedDict
from uuid import uuid4

from minimal_vehicle.imu_calibrate import CaptureConfig
from minimal_vehicle.imu_calibration import matching_calibration

CORRECTED_TOPIC = "/minimal_vehicle/imu_corrected"
REQUEST_TOPIC = "/minimal_vehicle/imu_calibration"
APPLIED_TOPIC = "/minimal_vehicle/imu_applied"


class CalibrationRequest(TypedDict):
    calibration_id: str
    robot_id: str
    source_topic: str
    frame_id: str
    bias_z_rad_s: float
    request_token: str


class CalibrationAck(Protocol):
    calibration_id: str
    request_token: str


class CalibrationApplication:
    """Publish only at startup or a successful commit; queries never send requests."""

    # 保存标定配置和发送接口，分别跟踪目标请求与已确认请求。
    def __init__(self, config: CaptureConfig, send: Callable[[CalibrationRequest], None]) -> None:
        self.config = config
        self.send = send
        self.desired: CalibrationRequest | None = None
        self.confirmed: tuple[str, str] | None = None

    # 选择最新匹配记录，跳过编号不符或已发送的结果，换用新令牌并清除旧确认。
    def select(self, calibration_id: int | None = None) -> None:
        selected = matching_calibration(
            self.config.output_path,
            robot_id=self.config.robot_id,
            source_topic=self.config.raw_topic,
            frame_id=self.config.expected_frame_id or "gyro_link",
        )
        if selected is None or (calibration_id is not None and selected[0] != calibration_id):
            return
        identity, record = selected
        if self.desired is not None and self.desired["calibration_id"] == str(identity):
            return
        self.desired = CalibrationRequest(
            calibration_id=str(identity),
            robot_id=record.robot_id,
            source_topic=record.source_topic,
            frame_id=record.frame_id,
            bias_z_rad_s=record.bias_z_rad_s,
            request_token=uuid4().hex,
        )
        self.confirmed = None
        self.send(self.desired)

    # 只有回执逐字段匹配当前请求时才记下标定编号和令牌。
    def receive(self, message: CalibrationAck) -> None:
        if self.desired is not None and all(
            getattr(message, key, None) == value for key, value in self.desired.items()
        ):
            self.confirmed = (message.calibration_id, message.request_token)

    # 同时核对目标编号和本次令牌，防止旧回执被当作当前确认。
    def applied(self, calibration_id: int | None) -> bool:
        return (
            self.desired is not None
            and str(calibration_id) == self.desired["calibration_id"]
            and self.confirmed == (str(calibration_id), self.desired["request_token"])
        )
