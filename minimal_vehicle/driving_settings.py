"""Versioned driving settings persisted independently of vehicle configuration."""

import asyncio
import os
import tempfile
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

from minimal_vehicle.drive import Drive, DriveConfig

SettingsRequest = SettingsGetEnvelope | SettingsApplyRequest | SettingsResultEnvelope
SettingsData = SettingsGetData | SettingsResultData | None
SettingsReply = tuple[SettingsData, ErrorCode | None]


class SavedDriving(StrictModel):
    """On-disk speed settings and their compare-and-swap version."""

    version: int = Field(ge=0, le=MAX_SAFE_WEB_INTEGER)
    driving: DrivingValues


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

    def __init__(
        self,
        path: Path,
        defaults: DrivingValues,
        drive: Drive,
        *,
        maximum: DrivingValues | None = None,
    ) -> None:
        self._path = path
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
        try:
            self._state = SavedDriving.model_validate_json(path.read_bytes())
        except FileNotFoundError:
            self._state = SavedDriving(version=0, driving=defaults)
        if not self._within_limits(self._state.driving):
            raise ValueError("saved driving settings exceed configured limits")
        self._drive.update_config(drive_config(self._state.driving))

    def _within_limits(self, values: DrivingValues) -> bool:
        minimum = self.capabilities.driving_minimum.model_dump()
        maximum = self.capabilities.driving_maximum.model_dump()
        return all(
            minimum[key] <= value <= maximum[key] for key, value in values.model_dump().items()
        )

    def _snapshot(self) -> SettingsSnapshot:
        return SettingsSnapshot(
            driving=self._state.driving,
            driving_version=self._state.version,
            logging=self.capabilities.logging_defaults,
        )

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
        except OSError:
            return ErrorCode.UNAVAILABLE, "persistence_failed"

        self._state = state
        self._drive.update_config(drive_config(values))
        return None, "applied"

    def _write(self, state: SavedDriving) -> None:
        descriptor, temporary = tempfile.mkstemp(dir=self._path.parent)
        try:
            with os.fdopen(descriptor, "wb") as output:
                output.write(state.model_dump_json().encode())
                output.flush()
                os.fsync(output.fileno())
            os.replace(temporary, self._path)
        except BaseException:
            Path(temporary).unlink(missing_ok=True)
            raise
