"""Shared transport protocol DTOs."""

from typing import Literal

from pydantic import Field

from senior_contracts.base import EnvelopeMetadata as EnvelopeMetadata
from senior_contracts.base import StrictModel


class HeartbeatRequest(StrictModel):
    v: Literal[1]
    type: Literal["heartbeat.request"]
    robot_id: str = Field(min_length=1, max_length=128)
    connection_epoch: int = Field(ge=1)
    nonce: str = Field(min_length=1, max_length=128)
    sent_at: float


# //Compatible: preserve the established envelope base import and class identity.
class EnvelopeBase(EnvelopeMetadata):
    """Transport base kept concrete so the Pydantic mypy plugin checks subclasses."""


class HeartbeatReply(StrictModel):
    v: Literal[1]
    type: Literal["heartbeat.reply"]
    robot_id: str = Field(min_length=1, max_length=128)
    connection_epoch: int = Field(ge=1)
    nonce: str = Field(min_length=1, max_length=128)
    sent_at: float
    server_time: float


class ControlConnection(StrictModel):
    v: Literal[1]
    type: Literal["control.connection"]
    robot_id: str = Field(min_length=1, max_length=128)
    connection_epoch: int = Field(ge=0)
