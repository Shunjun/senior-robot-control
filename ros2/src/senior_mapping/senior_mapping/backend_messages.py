"""Private mapping backend RPCs; these are local IPC, never public WS commands."""

import json
from typing import TYPE_CHECKING, Annotated, Literal, TypeVar, overload

from pydantic import BaseModel, Field, TypeAdapter
from senior_contracts.base import StrictModel
from senior_contracts.json_types import JsonObject

from senior_mapping.evidence import FixedWatermark
from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.ipc_models import IpcFailure, IpcRequest, IpcSuccess
from vehicle_core.map_messages import BackendStopRequest as BackendStopRequest

_JSON_OBJECT = TypeAdapter(JsonObject)

if TYPE_CHECKING:
    from vehicle_manager.agent.local_clients import LocalTransport


class BackendStatusRequest(IpcRequest):
    type: Literal["map.backend.status"] = "map.backend.status"


class BackendStartRequest(IpcRequest):
    type: Literal["map.backend.start"] = "map.backend.start"
    capture_root: str
    prefix: str | None = None
    pair_digest: str | None = None
    seed: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0], min_length=3, max_length=3)
    odom_frame: str | None = None
    base_frame: str | None = None
    lidar_frame: str | None = None


class BackendGateRequest(IpcRequest):
    type: Literal["map.backend.gate"] = "map.backend.gate"
    boot_id: str
    accepting: bool


class BackendGridRequest(IpcRequest):
    type: Literal["map.backend.grid"] = "map.backend.grid"
    boot_id: str
    sequence: int
    purpose: Literal["diagnostic", "migrate_legacy"]


class BackendReferenceRequest(IpcRequest):
    type: Literal["map.backend.reference"] = "map.backend.reference"
    boot_id: str
    active: bool
    sequence: int | None = None
    map_id: str | None = None
    reference_revision: int | None = None
    generation: str | None = None
    acceptance_floor_steady_ns: int | None = None
    coverage_reason: Literal["coverage_limit"] | None = None
    navigation_selected: bool = False
    selection_token: str | None = None
    selection_generation: int | None = None


class BackendInstallRequest(IpcRequest):
    type: Literal["map.backend.install_fixed"] = "map.backend.install_fixed"
    boot_id: str
    path: str
    sha256: str
    acceptance_floor_steady_ns: int
    map_id: str
    reference_revision: int
    generation: str
    coverage_reason: Literal["coverage_limit"] | None = None


class BackendNextRequest(IpcRequest):
    type: Literal["map.backend.next"] = "map.backend.next"
    boot_id: str
    sequence: int


class BackendCaptureRequest(IpcRequest):
    type: Literal["map.backend.capture"] = "map.backend.capture"
    boot_id: str


BackendRequest = (
    BackendStatusRequest
    | BackendStartRequest
    | BackendStopRequest
    | BackendGateRequest
    | BackendGridRequest
    | BackendReferenceRequest
    | BackendInstallRequest
    | BackendNextRequest
    | BackendCaptureRequest
)
BACKEND_REQUEST = TypeAdapter(Annotated[BackendRequest, Field(discriminator="type")])


class BackendStatusReply(IpcSuccess):
    stopped: bool


class TransferReceipt(StrictModel):
    ok: Literal[True] = True
    path: str
    sha256: str


class BackendTransferReply(TransferReceipt, IpcSuccess):
    pass


class ScanChannelInfo(StrictModel):
    odom_frame: str
    lidar_frame: str
    map_frame: str
    qualified_scan_path: str
    qualified_scan_nonce: str
    qualified_scan_schema: Literal[1] = 1
    host_boot_id: str


class BackendStartReply(ScanChannelInfo, IpcSuccess):
    boot_id: str
    loaded: TransferReceipt


class BackendGateReply(IpcSuccess):
    sequence: int


class BackendGateFailure(IpcFailure):
    sequence: int


class BackendPendingReply(IpcSuccess):
    pending: Literal[True] = True


class BackendInstallReply(IpcSuccess):
    watermark: FixedWatermark
    grid_id: str


BackendReply = (
    BackendStatusReply
    | BackendStartReply
    | BackendTransferReply
    | BackendGateReply
    | BackendPendingReply
    | BackendInstallReply
    | IpcSuccess
    | IpcFailure
)

_ReplyT = TypeVar("_ReplyT", bound=BaseModel)


def _decode(model: type[_ReplyT], value: object) -> _ReplyT:
    # Actual transport codec boundary; native structured results are parsed here.
    raw = value.model_dump(mode="json") if isinstance(value, BaseModel) else value
    fields = _JSON_OBJECT.validate_python(raw)
    if fields.get("ok") is not True:
        try:
            code = ErrorCode(fields.get("error", "unavailable"))
        except ValueError:
            code = ErrorCode.UNAVAILABLE
        raise DomainError(code, "mapping backend rejected request")
    return model.model_validate_json(json.dumps(fields))


@overload
async def exchange_backend(
    transport: "LocalTransport", request: BackendStatusRequest
) -> BackendStatusReply: ...
@overload
async def exchange_backend(
    transport: "LocalTransport", request: BackendStartRequest
) -> BackendStartReply: ...
@overload
async def exchange_backend(
    transport: "LocalTransport", request: BackendGateRequest
) -> BackendGateReply: ...
@overload
async def exchange_backend(
    transport: "LocalTransport", request: BackendInstallRequest
) -> BackendInstallReply: ...
@overload
async def exchange_backend(
    transport: "LocalTransport", request: BackendCaptureRequest
) -> BackendTransferReply: ...
@overload
async def exchange_backend(
    transport: "LocalTransport", request: BackendGridRequest | BackendNextRequest
) -> BackendTransferReply | BackendPendingReply: ...
@overload
async def exchange_backend(
    transport: "LocalTransport", request: BackendReferenceRequest | BackendStopRequest
) -> IpcSuccess: ...


async def exchange_backend(transport: "LocalTransport", request: BackendRequest) -> BackendReply:
    raw = await transport.exchange(request)
    if isinstance(request, BackendStatusRequest):
        return _decode(BackendStatusReply, raw)
    if isinstance(request, BackendStartRequest):
        return _decode(BackendStartReply, raw)
    if isinstance(request, BackendGateRequest):
        return _decode(BackendGateReply, raw)
    if isinstance(request, BackendInstallRequest):
        return _decode(BackendInstallReply, raw)
    if isinstance(request, BackendCaptureRequest):
        return _decode(BackendTransferReply, raw)
    if isinstance(request, (BackendGridRequest, BackendNextRequest)):
        fields = _JSON_OBJECT.validate_python(
            raw.model_dump(mode="json") if isinstance(raw, BaseModel) else raw
        )
        if fields.get("pending") is True:
            return _decode(BackendPendingReply, fields)
        return _decode(BackendTransferReply, fields)
    return _decode(IpcSuccess, raw)
