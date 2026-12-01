"""Fixed local control requests; serialized public envelopes remain opaque transport text."""

from typing import Literal

from pydantic import SerializerFunctionWrapHandler, model_serializer
from senior_contracts.base import OpenBody
from senior_contracts.json_types import JsonValue, serialized_object
from senior_contracts.learning import LearningStartReceipt, LearningStatus
from senior_contracts.settings import DrivingValues

from vehicle_core.ipc_models import IpcRequest, IpcSuccess


class IdentityRequest(IpcRequest):
    type: Literal["identity"] = "identity"
    robot_id: str


class IdentityReply(IpcSuccess):
    ros_domain: int | None = None


class PingRequest(IpcRequest):
    type: Literal["ping"] = "ping"


class ExitRequest(IpcRequest):
    type: Literal["exit"] = "exit"


class LearningCapabilityRequest(IpcRequest):
    type: Literal["learning_capability"] = "learning_capability"


class DisableMotionRequest(IpcRequest):
    type: Literal["disable_motion"] = "disable_motion"
    connection_epoch: int


class SafetyRequest(IpcRequest):
    type: Literal["stop", "estop"]
    envelope: str
    received_at: float | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        if self.received_at is None:
            value.pop("received_at", None)
        return value


class ManualRequest(IpcRequest):
    type: Literal["manual"] = "manual"
    envelope: str
    received_steady: float | None = None
    deadline_steady: float | None = None
    driving: DrivingValues | None = None
    driving_version: int | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        if self.driving is None:
            value.pop("driving", None)
        if self.driving_version is None:
            value.pop("driving_version", None)
        return value


class ManualIntentRequest(IpcRequest):
    type: Literal["manual_intent"] = "manual_intent"
    envelope: str
    received_steady: float
    deadline_steady: float
    driving: DrivingValues
    driving_version: int


class ManualReply(IpcSuccess):
    accepted: bool | None = None
    authority_id: str | None = None
    state: Literal["prepared", "active", "closed"] | None = None


class ManualAuthority(OpenBody):
    authority_id: str
    state: Literal["prepared", "active", "closed"]
    # //Compatible: old local views omit owner metadata and cannot prove viewer ownership.
    controller_generation: int | None = None
    connection_epoch: int | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        for name in ("controller_generation", "connection_epoch"):
            if name not in self.model_fields_set:
                value.pop(name, None)
        return value


class LearningCapabilityReply(IpcSuccess):
    learning_protocol_version: int


class LearningRequest(IpcRequest):
    type: Literal["learning"] = "learning"
    envelope: str
    received_steady: float
    deadline_steady: float


class LearningReply(IpcSuccess):
    data: LearningStartReceipt | LearningStatus


class RosCallRequest(IpcRequest):
    type: Literal["ros_call"] = "ros_call"
    name: str


class RosCallReply(IpcSuccess):
    result: JsonValue = None
