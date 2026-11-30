"""Catalog metadata endpoint plus an explicitly supplied production lifecycle owner."""

import asyncio
from typing import Literal, Protocol, overload

from pydantic import TypeAdapter, ValidationError
from senior_contracts.json_types import JsonValue
from senior_contracts.mapping import (
    MapCalibrationBody,
    MapCatalogEntryPayload,
    MapCatalogReply,
    MapCreateBody,
    MapHomeBody,
    MapPhase,
    MapRefPayload,
    MapRuntimeStatus,
    MapSelectionPayload,
    MapTargetBody,
)

from senior_mapping.catalog import MapCatalog
from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.ipc_models import IpcFailure
from vehicle_core.map_messages import (
    CatalogRequest,
    MapCalibrationRequest,
    MapCreateRequest,
    MapHomeRequest,
    MapOperationReply,
    MapStatusRequest,
    MapTargetRequest,
    MapWriteRequest,
)

MapCommand = Literal["map.create", "map.activate", "map.delete", "map.calibrate", "map.home"]
SelectionState = Literal["none", "matching", "ready", "pending_calibration"]


class MapRuntime(Protocol):
    @property
    def phase(self) -> MapPhase: ...

    @overload
    async def execute(
        self, kind: Literal["map.create"], operation_id: str, body: MapCreateBody
    ) -> None: ...
    @overload
    async def execute(
        self, kind: Literal["map.activate", "map.delete"], operation_id: str, body: MapTargetBody
    ) -> None: ...
    @overload
    async def execute(
        self, kind: Literal["map.home"], operation_id: str, body: MapHomeBody
    ) -> None: ...
    @overload
    async def execute(
        self, kind: Literal["map.calibrate"], operation_id: str, body: MapCalibrationBody
    ) -> None: ...


class CatalogEndpoint:
    def __init__(
        self, catalog: MapCatalog, *, robot_id: str, runtime: MapRuntime | None = None
    ) -> None:
        self.catalog, self.robot_id, self.runtime = catalog, robot_id, runtime
        self._commands = asyncio.Lock()

    async def map_status(self, request: MapStatusRequest) -> MapRuntimeStatus | IpcFailure:
        return MapRuntimeStatus(
            v=1, phase="unavailable" if self.runtime is None else self.runtime.phase
        )

    async def read_catalog(self, request: CatalogRequest) -> MapCatalogReply | IpcFailure:
        try:
            phase = "unavailable" if self.runtime is None else self.runtime.phase
            entries, selection = await self.catalog.view()
            return MapCatalogReply(
                v=1,
                robot_id=self.robot_id,
                entries=[
                    MapCatalogEntryPayload(
                        map_ref=MapRefPayload(
                            map_id=entry.map_ref.map_id,
                            reference_revision=entry.map_ref.reference_revision,
                        ),
                        name=entry.name,
                        checkpoint_id=entry.checkpoint_id,
                        home_id=entry.home_id,
                        version=entry.version,
                        saved_at=entry.saved_at,
                    )
                    for entry in entries
                ],
                selection=MapSelectionPayload(
                    map_ref=None
                    if selection.map_ref is None
                    else MapRefPayload(
                        map_id=selection.map_ref.map_id,
                        reference_revision=selection.map_ref.reference_revision,
                    ),
                    generation=selection.generation,
                    state=TypeAdapter(SelectionState).validate_python(selection.state),
                ),
                runtime_available=self.runtime is not None
                and phase not in {"unavailable", "failed"},
                phase=phase,
            )
        except ValidationError:
            return IpcFailure(v=1, error=ErrorCode.VALIDATION.value)
        except DomainError as exc:
            return IpcFailure(v=1, error=exc.code.value)

    async def map_write(self, request: MapWriteRequest) -> MapOperationReply | IpcFailure:
        try:
            if not isinstance(
                request, (MapCreateRequest, MapTargetRequest, MapCalibrationRequest, MapHomeRequest)
            ):
                raise DomainError(ErrorCode.VALIDATION, "unsupported map command")
            if not 1 <= len(request.operation_id) <= 128:
                raise DomainError(ErrorCode.VALIDATION, "map operation identity is required")
            runtime = self.runtime
            if runtime is None or runtime.phase in {"unavailable", "failed"}:
                raise DomainError(ErrorCode.UNAVAILABLE, "production mapping runtime unavailable")
            async with self._commands:
                selected = await self.catalog.selection()
                if selected.generation != request.expected_generation:
                    raise DomainError(ErrorCode.CONFLICT, "map selection changed")
                if isinstance(request, MapCreateRequest):
                    await runtime.execute(
                        "map.create",
                        request.operation_id,
                        MapCreateBody(
                            name=request.name, expected_generation=request.expected_generation
                        ),
                    )
                elif isinstance(request, MapHomeRequest):
                    await runtime.execute(
                        "map.home",
                        request.operation_id,
                        MapHomeBody(
                            map_id=request.map_id,
                            reference_revision=request.reference_revision,
                            expected_generation=request.expected_generation,
                            x=request.x,
                            y=request.y,
                            yaw=request.yaw,
                            expected_home_revision=request.expected_home_revision,
                        ),
                    )
                elif isinstance(request, MapCalibrationRequest):
                    await runtime.execute(
                        "map.calibrate",
                        request.operation_id,
                        MapCalibrationBody(
                            map_id=request.map_id,
                            reference_revision=request.reference_revision,
                            expected_generation=request.expected_generation,
                            x=request.x,
                            y=request.y,
                            yaw=request.yaw,
                        ),
                    )
                else:
                    await runtime.execute(
                        request.type,
                        request.operation_id,
                        MapTargetBody(
                            map_id=request.map_id,
                            reference_revision=request.reference_revision,
                            expected_generation=request.expected_generation,
                        ),
                    )
                if isinstance(request, MapCalibrationRequest) and runtime.phase != "mapping":
                    raise DomainError(ErrorCode.LOCALIZATION_UNAVAILABLE, "local match failed")
            return MapOperationReply(v=1, operation_id=request.operation_id)
        except ValidationError:
            return IpcFailure(v=1, error=ErrorCode.VALIDATION.value)
        except DomainError as exc:
            return IpcFailure(v=1, error=exc.code.value)

    async def request(self, kind: str, **fields: JsonValue) -> dict[str, object]:
        # //Compatible: old manager callers decode at this boundary until task4 integration.
        try:
            if kind == "map.catalog":
                if fields:
                    return IpcFailure(v=1, error="validation").model_dump(mode="json")
                return (await self.read_catalog(CatalogRequest(v=1))).model_dump(mode="json")
            if kind == "map.status":
                return (await self.map_status(MapStatusRequest(v=1))).model_dump(mode="json")
            request = TypeAdapter(MapWriteRequest).validate_python({"v": 1, "type": kind, **fields})
            return (await self.map_write(request)).model_dump(mode="json")
        except ValidationError:
            return IpcFailure(v=1, error="validation").model_dump(mode="json")
