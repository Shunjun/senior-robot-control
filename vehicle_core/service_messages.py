"""Existing service.sock RPCs, distinct from agent.sock safety and lifecycle calls."""

from typing import Annotated, Literal, Protocol, TypeVar

from pydantic import BaseModel, Field, TypeAdapter, ValidationError
from senior_contracts.json_types import JsonObject
from senior_contracts.recovery import (
    ModuleRecoverySnapshot,
    ModuleRestartBody,
    ModuleRestartReceipt,
    ModuleRestartResult,
    RecoveryIdentity,
)

from vehicle_core.ipc import IpcError
from vehicle_core.ipc_models import IpcFailure, IpcRequest, IpcSuccess

_JSON_OBJECT = TypeAdapter(JsonObject)


class ServiceStatusRequest(IpcRequest):
    type: Literal["status"] = "status"


class ServiceStopRequest(IpcRequest):
    type: Literal["stop"] = "stop"


class CameraAcquireRequest(IpcRequest):
    type: Literal["camera.acquire"] = "camera.acquire"
    token: str
    capabilities: list[str] | None = None


class CameraRenewRequest(IpcRequest):
    type: Literal["camera.renew"] = "camera.renew"
    token: str


class CameraReleaseRequest(IpcRequest):
    type: Literal["camera.release"] = "camera.release"
    token: str


class ModuleStatusRequest(IpcRequest):
    type: Literal["module.status"] = "module.status"


class ModuleRestartRequest(IpcRequest):
    type: Literal["module.restart"] = "module.restart"
    body: ModuleRestartBody


class ModuleResultRequest(IpcRequest):
    type: Literal["module.restart.status"] = "module.restart.status"
    restart_id: RecoveryIdentity


class ModuleStatusReply(IpcSuccess):
    data: ModuleRecoverySnapshot


class ModuleRestartReply(IpcSuccess):
    data: ModuleRestartReceipt


class ModuleResultReply(IpcSuccess):
    data: ModuleRestartResult


CameraRequest = CameraAcquireRequest | CameraRenewRequest | CameraReleaseRequest
ServiceRequest = ServiceStatusRequest | ServiceStopRequest | CameraRequest
SERVICE_REQUEST = TypeAdapter(Annotated[ServiceRequest, Field(discriminator="type")])
CAMERA_REQUEST = TypeAdapter(Annotated[CameraRequest, Field(discriminator="type")])

_SERVICE_MODELS: dict[str, type[IpcRequest]] = {
    "status": ServiceStatusRequest,
    "stop": ServiceStopRequest,
    "camera.acquire": CameraAcquireRequest,
    "camera.renew": CameraRenewRequest,
    "camera.release": CameraReleaseRequest,
}


def decode_service_request(value: object) -> ServiceRequest | IpcFailure:
    try:
        raw = _JSON_OBJECT.validate_python(value)
        kind = raw.get("type")
        if not isinstance(kind, str):
            return IpcFailure(v=1, error="unsupported")
        if kind.startswith("camera."):
            token = raw.get("token")
            if not isinstance(token, str) or not 1 <= len(token) <= 128:
                return IpcFailure(v=1, error="invalid_camera_lease")
        model = _SERVICE_MODELS.get(kind)
        if model is None:
            return IpcFailure(v=1, error="unsupported")
        # //Compatible: service.sock has always ignored unrelated top-level fields.
        fields = {key: item for key, item in raw.items() if key in model.model_fields}
        try:
            return SERVICE_REQUEST.validate_python(fields)
        except ValidationError:
            error = "invalid_camera_capabilities" if kind == "camera.acquire" else "unsupported"
            return IpcFailure(v=1, error=error)
    except ValidationError:
        return IpcFailure(v=1, error="unsupported")


class ServiceStatusReply(IpcSuccess):
    running: bool


class ServiceTransport(Protocol):
    async def exchange(self, request: IpcRequest) -> object: ...
    async def close(self) -> None: ...


_ReplyT = TypeVar("_ReplyT", bound=BaseModel)


def _decode(model: type[_ReplyT], value: object) -> _ReplyT | IpcFailure:
    try:
        if isinstance(value, IpcFailure):
            return value
        if isinstance(value, dict) and value.get("ok") is False:
            return IpcFailure.model_validate(value)
        return model.model_validate(value)
    except ValidationError as exc:
        raise IpcError("invalid service IPC reply") from exc


class ServiceClient:
    def __init__(self, transport: ServiceTransport) -> None:
        self.transport = transport

    async def module_status(self, request: ModuleStatusRequest) -> ModuleStatusReply | IpcFailure:
        return _decode(ModuleStatusReply, await self.transport.exchange(request))

    async def module_restart(
        self, request: ModuleRestartRequest
    ) -> ModuleRestartReply | IpcFailure:
        return _decode(ModuleRestartReply, await self.transport.exchange(request))

    async def module_result(self, request: ModuleResultRequest) -> ModuleResultReply | IpcFailure:
        return _decode(ModuleResultReply, await self.transport.exchange(request))

    async def status(self, request: ServiceStatusRequest) -> ServiceStatusReply | IpcFailure:
        return _decode(ServiceStatusReply, await self.transport.exchange(request))

    async def stop(self, request: ServiceStopRequest) -> IpcSuccess | IpcFailure:
        return _decode(IpcSuccess, await self.transport.exchange(request))

    async def acquire(self, request: CameraAcquireRequest) -> IpcSuccess | IpcFailure:
        return _decode(IpcSuccess, await self.transport.exchange(request))

    async def renew(self, request: CameraRenewRequest) -> IpcSuccess | IpcFailure:
        return _decode(IpcSuccess, await self.transport.exchange(request))

    async def release(self, request: CameraReleaseRequest) -> IpcSuccess | IpcFailure:
        return _decode(IpcSuccess, await self.transport.exchange(request))

    async def close(self) -> None:
        await self.transport.close()
