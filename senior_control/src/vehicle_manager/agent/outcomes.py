"""Business outcomes are independent of WebSocket or local transport envelopes."""

from dataclasses import dataclass

from senior_contracts.manual import PreparedAuthorityPayload
from senior_contracts.tasks import TaskCommandReceiptPayload, TaskNavigationState

from vehicle_core.errors import DomainError, ErrorCode
from vehicle_core.ipc import IpcError
from vehicle_core.values import OperationResult, OperationStatus


class MotionRejected(IpcError):
    def __init__(self, kind: str, code: ErrorCode | None) -> None:
        super().__init__(f"ros side rejected {kind}")
        self.code = code


@dataclass(frozen=True)
class ManualOperationResult(OperationResult):
    authority: PreparedAuthorityPayload


@dataclass(frozen=True)
class TaskOperationResult(OperationResult):
    task_state: TaskNavigationState | TaskCommandReceiptPayload


class OperationNotCommitted(DomainError):
    def __init__(self, code: ErrorCode, message: str, status: OperationStatus) -> None:
        super().__init__(code, message)
        self.status = status
