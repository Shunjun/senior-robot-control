"""Shared base protocol DTOs."""

from dataclasses import dataclass
from typing import Annotated, Generic, Literal, TypeVar

from pydantic import BaseModel, ConfigDict, Field, PrivateAttr

from senior_contracts.json_types import JsonObject

MAX_SAFE_WEB_INTEGER = 2**53 - 1
ShortText = Annotated[str, Field(min_length=1, max_length=128)]


class StrictModel(BaseModel):
    model_config = ConfigDict(
        extra="forbid",
        allow_inf_nan=False,
        strict=True,
        revalidate_instances="always",
        hide_input_in_errors=True,
    )


class EnvelopeMetadata(StrictModel):
    _received_steady: float | None = PrivateAttr(default=None)
    v: Literal[1]
    robot_id: str = Field(min_length=1, max_length=128)
    session_id: str = Field(min_length=1, max_length=128)
    connection_epoch: int = Field(ge=0)
    request_id: str = Field(min_length=1, max_length=128)
    seq: int = Field(ge=0, le=2**63 - 1)
    expires_at: float


class OpenBody(StrictModel):
    """Preserve unconsumed JSON fields while constructors check all known fields."""

    # //Compatible: the operation dispatcher historically consumed only known keys.
    model_config = ConfigDict(extra="allow")
    __pydantic_extra__: JsonObject


BodyT = TypeVar("BodyT", bound=BaseModel)


class OperationParameters(StrictModel, Generic[BodyT]):
    operation_id: ShortText
    expected_revision: int | None = Field(default=None, ge=0)
    body: BodyT


@dataclass(frozen=True)
class FieldAlias:
    path: str
    wire_name: str


@dataclass(frozen=True)
class ConditionalOmission:
    path: str
    when: Literal["none", "empty", "unset", "default"]
    root: Literal["output", "success", "failure"] = "output"
    unless_request_type: tuple[str, ...] = ()


@dataclass(frozen=True)
class ContractSpec:
    """Static exporter input; all field structures come from the referenced models.

    Paths are relative to the output model and may include nested field names.
    Response associations reference payload models, not a caller-selected generic.
    """

    name: str
    channel: Literal["frame", "heartbeat", "connection", "logs", "http"]
    direction: Literal[
        "controller_to_agent",
        "agent_to_controller",
        "bidirectional",
        "agent_to_cloud",
        "cloud_to_agent",
        "cloud_to_controller",
        "client_to_cloud",
    ]
    input_model: type[BaseModel] | None
    output_model: type[BaseModel] | None
    success_model: type[BaseModel] | None = None
    failure_model: type[BaseModel] | None = None
    aliases: tuple[FieldAlias, ...] = ()
    conditional_omissions: tuple[ConditionalOmission, ...] = ()
    http_method: Literal["GET", "POST", "DELETE"] | None = None
    http_path: str | None = None
    status_code: int | None = None
