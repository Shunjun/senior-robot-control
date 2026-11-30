"""Local agent IPC envelope metadata; business data has no implicit transport version."""

from typing import Literal

from pydantic import SerializerFunctionWrapHandler, model_serializer
from senior_contracts.base import StrictModel
from senior_contracts.json_types import serialized_object


class IpcRequest(StrictModel):
    v: Literal[1]
    type: str


class IpcSuccess(StrictModel):
    v: Literal[1]
    ok: Literal[True] = True

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        for name, field in type(self).model_fields.items():
            if field.default is None and name not in self.model_fields_set:
                value.pop(name, None)
        return value


class IpcFailure(StrictModel):
    v: Literal[1]
    ok: Literal[False] = False
    # //Compatible: identity refusals originally carry only ok=false.
    error: str | None = None
    accepted: Literal[False] | None = None
    execution_id: str | None = None

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        for name in ("error", "accepted", "execution_id"):
            if name not in self.model_fields_set:
                value.pop(name, None)
        return value
