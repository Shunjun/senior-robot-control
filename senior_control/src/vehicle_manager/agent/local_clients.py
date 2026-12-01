"""Typed agent-side local IPC boundary; validation happens on received transport data."""

from typing import Protocol, TypeVar

from pydantic import BaseModel, TypeAdapter, ValidationError
from senior_contracts import mapping
from senior_contracts.mapping import MapCatalogReply, MapRuntimeStatus

from vehicle_core.control_messages import (
    DisableMotionRequest,
    ExitRequest,
    IdentityReply,
    IdentityRequest,
    LearningCapabilityReply,
    LearningCapabilityRequest,
    LearningReply,
    LearningRequest,
    ManualIntentRequest,
    ManualReply,
    ManualRequest,
    PingRequest,
    RosCallReply,
    RosCallRequest,
    SafetyRequest,
)
from vehicle_core.ipc import IpcError
from vehicle_core.ipc_models import IpcFailure, IpcRequest, IpcSuccess
from vehicle_core.map_messages import (
    ActiveMapRequest,
    BackendStopRequest,
    CatalogRequest,
    ManifestRequest,
    MapCalibrationRequest,
    MapCreateRequest,
    MapHomeRequest,
    MapOperationReply,
    MapStatusRequest,
    MapTargetRequest,
    MapWriteRequest,
    TileRequest,
    VersionedActiveMapReply,
    VersionedManifestReply,
    VersionedTileReply,
)
from vehicle_core.navigation_messages import (
    NavigationCurrentRequest,
    NavigationEffectRequest,
    NavigationFailure,
    NavigationReply,
    NavigationStartRequest,
)
from vehicle_core.state_messages import PoseReply, PoseRequest, StateReply, StateRequest


class LocalTransport(Protocol):
    async def exchange(self, request: IpcRequest) -> object: ...
    async def notify(self, request: ManualIntentRequest) -> None: ...
    async def close(self) -> None: ...


ReplyT = TypeVar("ReplyT", bound=BaseModel)


def _decode(model: type[ReplyT], value: object) -> ReplyT | IpcFailure:
    try:
        if isinstance(value, BaseModel):
            # Both direct owner DTOs and socket JSON enter the same reply decoder.
            value = value.model_dump(mode="json")
        if isinstance(value, dict) and value.get("ok") is False:
            return IpcFailure.model_validate(value)
        return model.model_validate(value)
    except ValidationError as exc:
        raise IpcError("invalid local IPC reply") from exc


_NAVIGATION_REPLY = TypeAdapter(NavigationReply | NavigationFailure | IpcFailure)


def _decode_navigation(value: object) -> NavigationReply | NavigationFailure | IpcFailure:
    try:
        return _NAVIGATION_REPLY.validate_python(value)
    except ValidationError as exc:
        raise IpcError("invalid navigation IPC reply") from exc


class MapReader(Protocol):
    async def active(self, request: ActiveMapRequest) -> VersionedActiveMapReply | IpcFailure: ...
    async def manifest(self, request: ManifestRequest) -> VersionedManifestReply | IpcFailure: ...
    async def tile(self, request: TileRequest) -> VersionedTileReply | IpcFailure: ...
    async def catalog(self, request: CatalogRequest) -> MapCatalogReply | IpcFailure: ...


class MapWriter(Protocol):
    async def map_write(self, request: MapWriteRequest) -> MapOperationReply | IpcFailure: ...


MapLifecycleRequest = (
    mapping.MapCreateRequest
    | mapping.MapActivateRequest
    | mapping.MapDeleteRequest
    | mapping.MapCalibrateRequest
    | mapping.MapHomeRequest
)


def lifecycle_request(request: MapLifecycleRequest) -> MapWriteRequest:
    if request.type == "map.create":
        return MapCreateRequest(
            v=1,
            operation_id=request.payload.operation_id,
            name=request.payload.body.name,
            expected_generation=request.payload.body.expected_generation,
        )
    if request.type == "map.activate" or request.type == "map.delete":
        return MapTargetRequest(
            v=1,
            type=request.type,
            operation_id=request.payload.operation_id,
            map_id=request.payload.body.map_id,
            reference_revision=request.payload.body.reference_revision,
            expected_generation=request.payload.body.expected_generation,
        )
    if request.type == "map.calibrate":
        return MapCalibrationRequest(
            v=1,
            operation_id=request.payload.operation_id,
            map_id=request.payload.body.map_id,
            reference_revision=request.payload.body.reference_revision,
            expected_generation=request.payload.body.expected_generation,
            x=request.payload.body.x,
            y=request.payload.body.y,
            yaw=request.payload.body.yaw,
        )
    return MapHomeRequest(
        v=1,
        operation_id=request.payload.operation_id,
        map_id=request.payload.body.map_id,
        reference_revision=request.payload.body.reference_revision,
        expected_generation=request.payload.body.expected_generation,
        x=request.payload.body.x,
        y=request.payload.body.y,
        yaw=request.payload.body.yaw,
        expected_home_revision=request.payload.body.expected_home_revision,
    )


class LocalClient:
    def __init__(self, transport: LocalTransport) -> None:
        self._transport = transport

    @property
    def transport(self) -> LocalTransport:
        return self._transport

    async def identity(self, request: IdentityRequest) -> IdentityReply | IpcFailure:
        return _decode(IdentityReply, await self._transport.exchange(request))

    async def ping(self, request: PingRequest) -> IpcSuccess | IpcFailure:
        return _decode(IpcSuccess, await self._transport.exchange(request))

    async def exit(self, request: ExitRequest) -> IpcSuccess | IpcFailure:
        return _decode(IpcSuccess, await self._transport.exchange(request))

    async def disable(self, request: DisableMotionRequest) -> IpcSuccess | IpcFailure:
        return _decode(IpcSuccess, await self._transport.exchange(request))

    async def safety(self, request: SafetyRequest) -> ManualReply | IpcFailure:
        return _decode(ManualReply, await self._transport.exchange(request))

    async def manual(self, request: ManualRequest) -> ManualReply | IpcFailure:
        return _decode(ManualReply, await self._transport.exchange(request))

    async def learning_capability(
        self, request: LearningCapabilityRequest
    ) -> LearningCapabilityReply | IpcFailure:
        return _decode(LearningCapabilityReply, await self._transport.exchange(request))

    async def learning(self, request: LearningRequest) -> LearningReply | IpcFailure:
        return _decode(LearningReply, await self._transport.exchange(request))

    async def active(self, request: ActiveMapRequest) -> VersionedActiveMapReply | IpcFailure:
        return _decode(VersionedActiveMapReply, await self._transport.exchange(request))

    async def manifest(self, request: ManifestRequest) -> VersionedManifestReply | IpcFailure:
        return _decode(VersionedManifestReply, await self._transport.exchange(request))

    async def tile(self, request: TileRequest) -> VersionedTileReply | IpcFailure:
        return _decode(VersionedTileReply, await self._transport.exchange(request))

    async def catalog(self, request: CatalogRequest) -> MapCatalogReply | IpcFailure:
        return _decode(MapCatalogReply, await self._transport.exchange(request))

    async def map_status(self, request: MapStatusRequest) -> MapRuntimeStatus | IpcFailure:
        return _decode(MapRuntimeStatus, await self._transport.exchange(request))

    async def map_write(self, request: MapWriteRequest) -> MapOperationReply | IpcFailure:
        return _decode(MapOperationReply, await self._transport.exchange(request))

    async def navigation_current(
        self, request: NavigationCurrentRequest
    ) -> NavigationReply | NavigationFailure | IpcFailure:
        return _decode_navigation(await self._transport.exchange(request))

    async def navigation_start(
        self, request: NavigationStartRequest
    ) -> NavigationReply | NavigationFailure | IpcFailure:
        return _decode_navigation(await self._transport.exchange(request))

    async def navigation_effect(
        self, request: NavigationEffectRequest
    ) -> NavigationReply | NavigationFailure | IpcFailure:
        return _decode_navigation(await self._transport.exchange(request))

    async def state(self, request: StateRequest) -> StateReply | IpcFailure:
        return _decode(StateReply, await self._transport.exchange(request))

    async def pose(self, request: PoseRequest) -> PoseReply | IpcFailure:
        return _decode(PoseReply, await self._transport.exchange(request))

    async def send_intent(self, request: ManualIntentRequest) -> None:
        await self._transport.notify(request)

    async def close(self) -> None:
        await self._transport.close()

    async def ros_call(self, request: RosCallRequest) -> RosCallReply | IpcFailure:
        return _decode(RosCallReply, await self._transport.exchange(request))

    async def backend_stop(self, request: BackendStopRequest) -> IpcSuccess | IpcFailure:
        return _decode(IpcSuccess, await self._transport.exchange(request))
