"""Shared mapping protocol DTOs."""

from typing import Literal, overload

from pydantic import Field, model_validator

from senior_contracts.base import MAX_SAFE_WEB_INTEGER as _MAX_SAFE_WEB_INTEGER
from senior_contracts.base import OpenBody, OperationParameters, ShortText, StrictModel
from senior_contracts.transport import EnvelopeBase


class MapRefPayload(StrictModel):
    map_id: ShortText
    reference_revision: int = Field(ge=0)


class MapCreateBody(StrictModel):
    name: str = Field(min_length=1, max_length=64)
    expected_generation: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)

    @model_validator(mode="after")
    def nonblank_name(self) -> "MapCreateBody":
        if not self.name.strip():
            raise ValueError("map name is blank")
        return self


class MapTargetBody(MapRefPayload):
    expected_generation: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)


class MapCalibrationBody(MapTargetBody):
    x: float = Field(ge=-1_000_000, le=1_000_000)
    y: float = Field(ge=-1_000_000, le=1_000_000)
    yaw: float = Field(ge=-6.2831853072, le=6.2831853072)


class MapHomeBody(MapCalibrationBody):
    expected_home_revision: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)


@overload
def parse_mapping_body(kind: Literal["map.create"], body: object) -> MapCreateBody: ...


@overload
def parse_mapping_body(kind: Literal["map.calibrate"], body: object) -> MapCalibrationBody: ...


@overload
def parse_mapping_body(kind: Literal["map.home"], body: object) -> MapHomeBody: ...


@overload
def parse_mapping_body(
    kind: Literal["map.activate", "map.delete"], body: object
) -> MapTargetBody: ...


@overload
def parse_mapping_body(kind: str, body: object) -> MapCreateBody | MapTargetBody: ...


def parse_mapping_body(kind: str, body: object) -> MapCreateBody | MapTargetBody:
    if kind == "map.create":
        return MapCreateBody.model_validate(body)
    if kind == "map.calibrate":
        return MapCalibrationBody.model_validate(body)
    if kind == "map.home":
        return MapHomeBody.model_validate(body)
    if kind in {"map.activate", "map.delete"}:
        return MapTargetBody.model_validate(body)
    raise ValueError("unsupported map command")


class MapCatalogEntryPayload(StrictModel):
    map_ref: MapRefPayload
    name: str = Field(min_length=1, max_length=64)
    checkpoint_id: ShortText | None
    home_id: ShortText | None
    version: int = Field(ge=0)
    saved_at: float | None


class MapSelectionPayload(StrictModel):
    map_ref: MapRefPayload | None
    generation: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    state: Literal["none", "matching", "ready", "pending_calibration"]


MapPhase = Literal[
    "idle",
    "loading",
    "mapping",
    "saving",
    "matching",
    "pending_calibration",
    "unavailable",
    "failed",
]


class MapCatalogPayload(StrictModel):
    robot_id: ShortText
    entries: list[MapCatalogEntryPayload] = Field(max_length=64)
    selection: MapSelectionPayload
    runtime_available: bool
    phase: MapPhase


class MapCatalogReply(MapCatalogPayload):
    v: Literal[1]
    ok: Literal[True] = True


class MapRuntimeStatus(StrictModel):
    v: Literal[1]
    ok: Literal[True] = True
    phase: MapPhase


class MapImportBody(OpenBody):
    name: str


class MapExportBody(MapImportBody):
    map_id: str
    reference_revision: int


class MapClearBody(OpenBody):
    map_id: str
    reference_revision: int


# Business data and the versioned IPC reply are deliberately distinct.
MapCatalogData = MapCatalogPayload


class MapCreatePayload(OperationParameters[MapCreateBody]):
    expected_revision: None = None


class MapCreateRequest(EnvelopeBase):
    type: Literal["map.create"]
    payload: MapCreatePayload


class MapActivatePayload(OperationParameters[MapTargetBody]):
    expected_revision: None = None


class MapActivateRequest(EnvelopeBase):
    type: Literal["map.activate"]
    payload: MapActivatePayload


class MapDeletePayload(OperationParameters[MapTargetBody]):
    expected_revision: None = None


class MapDeleteRequest(EnvelopeBase):
    type: Literal["map.delete"]
    payload: MapDeletePayload


class MapCalibratePayload(OperationParameters[MapCalibrationBody]):
    expected_revision: None = None


class MapCalibrateRequest(EnvelopeBase):
    type: Literal["map.calibrate"]
    payload: MapCalibratePayload


class MapHomePayload(OperationParameters[MapHomeBody]):
    expected_revision: None = None


class MapHomeRequest(EnvelopeBase):
    type: Literal["map.home"]
    payload: MapHomePayload


class MapExportPayload(OperationParameters[MapExportBody]):
    pass


class MapExportRequest(EnvelopeBase):
    type: Literal["map.export"]
    payload: MapExportPayload


class MapImportPayload(OperationParameters[MapImportBody]):
    pass


class MapImportRequest(EnvelopeBase):
    type: Literal["map.import"]
    payload: MapImportPayload


class MapClearPayload(OperationParameters[MapClearBody]):
    pass


class MapClearRequest(EnvelopeBase):
    type: Literal["map.clear"]
    payload: MapClearPayload
