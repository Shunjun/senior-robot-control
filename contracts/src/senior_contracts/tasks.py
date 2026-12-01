"""Shared tasks protocol DTOs."""

from typing import Annotated, Literal

from pydantic import Field, SerializerFunctionWrapHandler, model_serializer, model_validator

from senior_contracts.base import MAX_SAFE_WEB_INTEGER as _MAX_SAFE_WEB_INTEGER
from senior_contracts.base import OpenBody, OperationParameters, ShortText, StrictModel
from senior_contracts.json_types import serialized_object
from senior_contracts.navigation import (
    NavigationGoalBody,
    NavigationReferenceBody,
    WaypointCreateBody,
)
from senior_contracts.task_names import normalize_task_name
from senior_contracts.transport import EnvelopeBase


# //Compatible: schedules preserve ignored JSON extensions from legacy operation bodies.
class IntervalSchedule(OpenBody):
    kind: Literal["interval"]
    every_seconds: int


# //Compatible: the parent timezone remains the business policy owner.
class ExpressionSchedule(OpenBody):
    kind: Literal["cron"]
    expression: str


Schedule = IntervalSchedule | ExpressionSchedule


class TaskEditBody(OpenBody):
    map_id: str
    reference_revision: int
    task_id: str
    waypoint_ids: list[str]
    schedule: Schedule
    timezone: str
    enabled: bool
    created_at: str
    # //Compatible: create falls back to task ID; update preserves the stored name.
    name: str | None = None
    grid_id: str | None = None

    @model_validator(mode="after")
    def metadata(self) -> "TaskEditBody":
        if "name" in self.model_fields_set:
            self.name = normalize_task_name(self.name)
        if "grid_id" in self.model_fields_set and (
            self.grid_id is None or not self.grid_id.strip() or len(self.grid_id) > 128
        ):
            raise ValueError("invalid workspace grid id")
        return self

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        value = serialized_object(handler(self))
        # //Compatible: absent edit metadata must stay absent for the dispatcher.
        for name in ("name", "grid_id"):
            if name not in self.model_fields_set:
                value.pop(name, None)
        return value


class TaskDeleteBody(OpenBody):
    task_id: str


class TaskEnableBody(TaskDeleteBody):
    enabled: bool


class HomeSetBody(OpenBody):
    pass


class OperationQueryBody(OpenBody):
    pass


class TaskExecutionCommandPayload(StrictModel):
    request_id: str = Field(min_length=1, max_length=128)
    expected_version: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    task_id: str = Field(min_length=1, max_length=128)
    action: Literal["pause", "resume", "cancel", "takeover"]


class TaskExecutionEnvelope(EnvelopeBase):
    type: Literal["task.execution.command"]
    payload: TaskExecutionCommandPayload


class TaskSummaryPayload(StrictModel):
    task_id: ShortText
    revision: int = Field(ge=0)
    enabled: bool
    # //Compatible: old producers omit display metadata.
    name: str | None = None

    @model_validator(mode="after")
    def validate_name(self) -> "TaskSummaryPayload":
        if "name" in self.model_fields_set:
            self.name = normalize_task_name(self.name)
        return self

    @model_serializer(mode="wrap")
    def serialize(self, handler: SerializerFunctionWrapHandler) -> dict[str, object]:
        result: dict[str, object] = serialized_object(handler(self))
        # //Compatible: old frames retain omission rather than acquire a null name.
        if self.name is None:
            result.pop("name", None)
        return result


class TaskNavigationState(StrictModel):
    """Optional lifecycle details on navigation acceptance and operation query."""

    execution_id: str = Field(min_length=1, max_length=128)
    phase: Literal["starting", "running", "revoking", "paused", "succeeded", "canceled", "failed"]
    epoch: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)
    completed: list[Annotated[str, Field(min_length=1, max_length=256)]]
    remaining: list[Annotated[str, Field(min_length=1, max_length=256)]]

    @model_validator(mode="after")
    def unique_actions(self) -> "TaskNavigationState":
        actions = self.completed + self.remaining
        if len(set(actions)) != len(actions):
            raise ValueError("task action identities must be unique")
        return self


class TaskCommandReceiptPayload(StrictModel):
    request_id: str = Field(min_length=1, max_length=128)
    task_id: str = Field(min_length=1, max_length=128)
    accepted: bool
    reason: str = Field(min_length=1, max_length=512)
    version: int = Field(ge=0, le=_MAX_SAFE_WEB_INTEGER)


class TaskCreatePayload(OperationParameters[TaskEditBody]):
    expected_revision: None = None


class TaskCreateRequest(EnvelopeBase):
    type: Literal["task.create"]
    payload: TaskCreatePayload


class TaskUpdatePayload(OperationParameters[TaskEditBody]):
    expected_revision: int = Field(ge=0)


class TaskUpdateRequest(EnvelopeBase):
    type: Literal["task.update"]
    payload: TaskUpdatePayload


class TaskDeletePayload(OperationParameters[TaskDeleteBody]):
    expected_revision: int = Field(ge=0)


class TaskDeleteRequest(EnvelopeBase):
    type: Literal["task.delete"]
    payload: TaskDeletePayload


class TaskEnablePayload(OperationParameters[TaskEnableBody]):
    expected_revision: int = Field(ge=0)


class TaskEnableRequest(EnvelopeBase):
    type: Literal["task.enable"]
    payload: TaskEnablePayload


class HomeSetPayload(OperationParameters[HomeSetBody]):
    expected_revision: int = Field(ge=0)


class HomeSetRequest(EnvelopeBase):
    type: Literal["home.set"]
    payload: HomeSetPayload


class OperationQueryPayload(OperationParameters[OperationQueryBody]):
    pass


class OperationQueryRequest(EnvelopeBase):
    type: Literal["operation.query"]
    payload: OperationQueryPayload


class NavigationGoalPayload(OperationParameters[NavigationGoalBody]):
    expected_revision: None = None


class NavigationGoalRequest(EnvelopeBase):
    type: Literal["navigation.goal"]
    payload: NavigationGoalPayload


class NavigationReturnHomePayload(OperationParameters[NavigationReferenceBody]):
    expected_revision: None = None


class NavigationReturnHomeRequest(EnvelopeBase):
    type: Literal["navigation.return_home"]
    payload: NavigationReturnHomePayload


class WaypointCreatePayload(OperationParameters[WaypointCreateBody]):
    expected_revision: None = None


class WaypointCreateRequest(EnvelopeBase):
    type: Literal["waypoint.create"]
    payload: WaypointCreatePayload
