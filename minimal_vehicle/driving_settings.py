"""Versioned driving settings persisted independently of vehicle configuration."""

import asyncio
import sqlite3
from pathlib import Path
from sys import float_info

from pydantic import Field
from senior_contracts.base import MAX_SAFE_WEB_INTEGER, StrictModel
from senior_contracts.errors import ErrorCode
from senior_contracts.settings import (
    DrivingValues,
    LoggingValues,
    SettingsApplyRequest,
    SettingsCapabilities,
    SettingsGetData,
    SettingsGetEnvelope,
    SettingsResultData,
    SettingsResultEnvelope,
    SettingsSnapshot,
)

from minimal_vehicle.database import Database, now_us
from minimal_vehicle.drive import Drive, DriveConfig

SettingsRequest = SettingsGetEnvelope | SettingsApplyRequest | SettingsResultEnvelope
SettingsData = SettingsGetData | SettingsResultData | None
SettingsReply = tuple[SettingsData, ErrorCode | None]


class SavedDriving(StrictModel):
    """On-disk speed settings and their compare-and-swap version."""

    version: int = Field(ge=0, le=MAX_SAFE_WEB_INTEGER)
    driving: DrivingValues


# 将车辆、版本、各项驾驶参数及保存时间写入同一条记录。
def insert_driving(
    db: sqlite3.Connection,
    robot_id: str,
    state: SavedDriving,
    saved_at_us: int | None = None,
) -> None:
    values = state.driving.model_dump()
    db.execute(
        f"INSERT INTO driving_settings (robot_id, version, {', '.join(values)}, saved_at_us) "
        f"VALUES ({', '.join('?' for _ in range(len(values) + 3))})",
        (robot_id, state.version, *values.values(), saved_at_us),
    )


# 提取共享设置中的五项速度上限供驾驶模块使用。
def drive_config(values: DrivingValues) -> DriveConfig:
    """Project shared settings into the local drive configuration."""
    # //Compatible: degraded_linear_mps is retained on the wire and on disk only.
    return DriveConfig(
        values.low_linear_mps,
        values.high_linear_mps,
        values.low_angular_rps,
        values.high_angular_rps,
        values.reverse_linear_mps,
    )


class DrivingSettings:
    """Accept and serialize driving updates for the lifetime of the vehicle process."""

    # 核验默认值和已保存值是否在能力范围内，并将当前参数应用到驾驶模块。
    def __init__(
        self,
        path: Path,
        defaults: DrivingValues,
        drive: Drive,
        *,
        robot_id: str,
        maximum: DrivingValues | None = None,
    ) -> None:
        self._database = Database(path)
        self._robot_id = robot_id
        self._drive = drive
        self._lock = asyncio.Lock()
        self._results: dict[
            tuple[int | None, str, str],
            tuple[SettingsApplyRequest, SettingsResultData, ErrorCode | None],
        ] = {}
        maximum = (maximum or defaults).model_copy(update={"degraded_linear_mps": float_info.max})
        self.capabilities = SettingsCapabilities(
            driving_defaults=defaults,
            driving_minimum=DrivingValues(
                low_linear_mps=0,
                high_linear_mps=0,
                low_angular_rps=0,
                high_angular_rps=0,
                reverse_linear_mps=0,
                degraded_linear_mps=0,
            ),
            driving_maximum=maximum,
            logging_defaults=LoggingValues(),
        )
        if not self._within_limits(defaults):
            raise ValueError("driving defaults exceed configured limits")
        self._state = self._read() or SavedDriving(version=0, driving=defaults)
        if not self._within_limits(self._state.driving):
            raise ValueError("saved driving settings exceed configured limits")
        self._drive.update_config(drive_config(self._state.driving))

    # 逐项比对能力声明中的最小值和最大值。
    def _within_limits(self, values: DrivingValues) -> bool:
        minimum = self.capabilities.driving_minimum.model_dump()
        maximum = self.capabilities.driving_maximum.model_dump()
        return all(
            minimum[key] <= value <= maximum[key] for key, value in values.model_dump().items()
        )

    # 组合当前驾驶参数、版本和默认日志设置生成快照。
    def _snapshot(self) -> SettingsSnapshot:
        return SettingsSnapshot(
            driving=self._state.driving,
            driving_version=self._state.version,
            logging=self.capabilities.logging_defaults,
        )

    # 按请求类型处理查询和修改，复用重复请求的结果并拒绝同一标识下不同的内容。
    async def handle(self, request: SettingsRequest) -> SettingsReply:
        """Return a typed reply for a settings request from one controller."""
        if isinstance(request, SettingsGetEnvelope):
            return SettingsGetData(
                snapshot=self._snapshot(),
                capabilities=self.capabilities,
                can_apply_driving=True,
            ), None

        key = (request.controller_generation, request.session_id, request.payload.request_id)
        async with self._lock:
            previous = self._results.get(key)
            if isinstance(request, SettingsResultEnvelope):
                return (previous[1] if previous is not None else None), None

            payload = request.payload
            if payload.group != "driving":
                return None, ErrorCode.UNAVAILABLE
            if previous is not None:
                original, result, error = previous
                if payload != original.payload:
                    return None, ErrorCode.CONFLICT
                return (result if error is None else None), error

            error, reason = await self._apply(request)
            result = SettingsResultData(
                request_id=payload.request_id,
                group="driving",
                reason=reason,
                snapshot=self._snapshot(),
                capabilities=self.capabilities,
            )
            self._results[key] = (request, result, error)
            return (result if error is None else None), error

    # 核对预期版本和参数范围，保存成功后更新内存状态和驾驶限速。
    async def _apply(self, request: SettingsApplyRequest) -> tuple[ErrorCode | None, str]:
        payload = request.payload
        if (
            payload.expected_version != self._state.version
            or self._state.version == MAX_SAFE_WEB_INTEGER
        ):
            return ErrorCode.CONFLICT, "version_conflict"

        if payload.restore_defaults:
            values = self.capabilities.driving_defaults
        else:
            values = payload.values
            # //Compatible: a client omitting the legacy setting retains its recorded value.
            if "degraded_linear_mps" not in values.model_fields_set:
                values = values.model_copy(
                    update={"degraded_linear_mps": self._state.driving.degraded_linear_mps}
                )
        if not self._within_limits(values):
            return ErrorCode.VALIDATION, "out_of_range"

        state = SavedDriving(version=self._state.version + 1, driving=values)
        try:
            await asyncio.to_thread(self._write, state)
        except VersionConflict:
            self._state = self._read() or self._state
            self._drive.update_config(drive_config(self._state.driving))
            return ErrorCode.CONFLICT, "version_conflict"
        except (OSError, sqlite3.Error):
            return ErrorCode.UNAVAILABLE, "persistence_failed"

        self._state = state
        self._drive.update_config(drive_config(values))
        return None, "applied"

    # 在写事务中核对数据库最新版本，避免并发修改覆盖彼此。
    def _write(self, state: SavedDriving) -> None:
        with self._database.connect(write=True) as db:
            latest = db.execute(
                "SELECT max(version) FROM driving_settings WHERE robot_id=?", (self._robot_id,)
            ).fetchone()[0]
            if (latest if latest is not None else 0) != state.version - 1:
                raise VersionConflict
            insert_driving(db, self._robot_id, state, now_us())

    # 按车辆读取已保存版本和驾驶字段，无记录时走默认值分支。
    def _read(self) -> SavedDriving | None:
        with self._database.connect() as db:
            db.row_factory = sqlite3.Row
            row = db.execute(
                "SELECT * FROM driving_settings WHERE robot_id=? ORDER BY version DESC LIMIT 1",
                (self._robot_id,),
            ).fetchone()
        if row is None:
            return None
        return SavedDriving(
            version=row["version"],
            driving=DrivingValues.model_validate(
                {key: row[key] for key in DrivingValues.model_fields}
            ),
        )


class VersionConflict(ValueError):
    """Another connection already saved the expected version."""
