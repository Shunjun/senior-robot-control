"""Management motion requests; no codec, ROS executor or actuator ownership."""

import asyncio
import time
from collections.abc import Callable
from typing import TypeVar, overload

from senior_contracts.errors import ErrorCode
from senior_contracts.json_types import JsonValue
from senior_contracts.learning import (
    LearningStartEnvelope,
    LearningStartReceipt,
    LearningStatus,
    LearningStatusEnvelope,
)
from senior_contracts.settings import DrivingValues
from senior_contracts.wire import Envelope, ManualIntentEnvelope, SimpleEnvelope, serialize_envelope

from vehicle_core.control_messages import (
    DisableMotionRequest,
    ExitRequest,
    IdentityRequest,
    LearningCapabilityRequest,
    LearningRequest,
    ManualIntentRequest,
    ManualReply,
    ManualRequest,
    RosCallRequest,
    SafetyRequest,
)
from vehicle_core.ipc_models import IpcFailure, IpcSuccess
from vehicle_manager.agent.local_clients import LocalClient as MotionClient
from vehicle_manager.agent.local_ports import MotionErrors
from vehicle_manager.settings.service import SettingsService
from vehicle_manager.tasks.executor import TaskExecutor

SuccessT = TypeVar("SuccessT", bound=IpcSuccess)


class IpcMotion:
    """``MotionPort`` over the local socket. It never touches rclpy or ``/cmd_vel``."""

    def __init__(
        self,
        client: MotionClient,
        *,
        errors: MotionErrors,
        intent_client: MotionClient,
        disable_client: MotionClient | None = None,
        safety_client: MotionClient | None = None,
    ) -> None:
        self._errors = errors
        self._client = client
        self._learning_available: bool | None = None
        self._intent_client = intent_client
        # //Compatible: isolated callers can still supply one serialized IPC client.
        self._disable_client = disable_client if disable_client is not None else client
        self._safety_client = safety_client if safety_client is not None else client

    def _ok(self, reply: SuccessT | IpcFailure, kind: str) -> SuccessT:
        if isinstance(reply, IpcFailure):
            if reply.error in {"unsupported", "unavailable"}:
                raise self._errors.domain(ErrorCode.UNAVAILABLE, f"ROS {kind} is unavailable")
            if reply.accepted is False:
                try:
                    code = ErrorCode(reply.error)
                except ValueError:
                    code = None
                raise self._errors.rejected(kind, code)
            raise self._errors.ipc(f"ros side refused {kind}")
        return reply

    async def verify_robot(self, robot_id: str) -> None:
        self._ok(await self._client.identity(IdentityRequest(v=1, robot_id=robot_id)), "identity")

    async def stop(self, envelope: SimpleEnvelope) -> None:
        self._ok(
            await self._safety_client.safety(
                SafetyRequest(v=1, type="stop", envelope=serialize_envelope(envelope).decode())
            ),
            "stop",
        )

    async def estop(self, envelope: SimpleEnvelope) -> None:
        self._ok(
            await self._safety_client.safety(
                SafetyRequest(v=1, type="estop", envelope=serialize_envelope(envelope).decode())
            ),
            "estop",
        )

    async def estop_received(self, envelope: SimpleEnvelope, *, received_steady: float) -> None:
        self._ok(
            await self._safety_client.safety(
                SafetyRequest(
                    v=1,
                    type="estop",
                    envelope=serialize_envelope(envelope).decode(),
                    received_at=received_steady,
                )
            ),
            "estop",
        )

    async def learning_available(self) -> bool:
        if self._learning_available is None:
            try:
                reply = await self._client.learning_capability(LearningCapabilityRequest(v=1))
                self._learning_available = (
                    not isinstance(reply, IpcFailure) and reply.learning_protocol_version == 1
                )
            except (self._errors.ipc, OSError):
                return False
        return self._learning_available

    @overload
    async def learning(
        self, envelope: LearningStartEnvelope, *, received_steady: float, deadline_steady: float
    ) -> LearningStartReceipt: ...
    @overload
    async def learning(
        self, envelope: LearningStatusEnvelope, *, received_steady: float, deadline_steady: float
    ) -> LearningStatus: ...

    async def learning(
        self,
        envelope: LearningStartEnvelope | LearningStatusEnvelope,
        *,
        received_steady: float,
        deadline_steady: float,
    ) -> LearningStartReceipt | LearningStatus:
        try:
            reply = self._ok(
                await self._client.learning(
                    LearningRequest(
                        v=1,
                        envelope=serialize_envelope(envelope).decode(),
                        received_steady=received_steady,
                        deadline_steady=deadline_steady,
                    )
                ),
                "learning",
            )
        except self._errors.rejected as exc:
            raise self._errors.domain(
                exc.code or ErrorCode.CONFLICT, "learning request was refused"
            ) from exc
        if isinstance(envelope, LearningStartEnvelope) and isinstance(
            reply.data, LearningStartReceipt
        ):
            return reply.data
        if isinstance(envelope, LearningStatusEnvelope) and isinstance(reply.data, LearningStatus):
            return reply.data
        raise self._errors.domain(ErrorCode.UNAVAILABLE, "learning reply unavailable")

    async def send_intent_frame(
        self,
        envelope: ManualIntentEnvelope,
        *,
        received_steady: float,
        deadline_steady: float,
        driving: DrivingValues,
        driving_version: int,
    ) -> None:
        await self._intent_client.send_intent(
            ManualIntentRequest(
                v=1,
                envelope=serialize_envelope(envelope).decode(),
                received_steady=received_steady,
                deadline_steady=deadline_steady,
                driving=driving,
                driving_version=driving_version,
            )
        )

    async def manual(
        self,
        envelope: Envelope,
        *,
        received_steady: float | None = None,
        deadline_steady: float | None = None,
        driving: DrivingValues | None = None,
        driving_version: int | None = None,
    ) -> ManualReply:
        client = self._safety_client if envelope.type == "control.release" else self._client
        try:
            return self._ok(
                await client.manual(
                    ManualRequest(
                        v=1,
                        envelope=serialize_envelope(envelope).decode(),
                        received_steady=received_steady,
                        deadline_steady=deadline_steady,
                        driving=driving,
                        driving_version=driving_version,
                    )
                ),
                "manual",
            )
        except self._errors.rejected as exc:
            raise self._errors.domain(
                exc.code or ErrorCode.SAFETY_REJECTED, "manual request was refused"
            ) from exc
        except (self._errors.ipc, OSError) as exc:
            raise self._errors.domain(
                ErrorCode.OPERATION_UNKNOWN, "manual IPC outcome is unknown"
            ) from exc

    async def disable(self, connection_epoch: int) -> None:
        self._ok(
            await self._disable_client.disable(
                DisableMotionRequest(v=1, connection_epoch=connection_epoch)
            ),
            "disable_motion",
        )

    async def exit(self) -> None:
        self._ok(await self._disable_client.exit(ExitRequest(v=1)), "exit")

    async def call(self, name: str) -> JsonValue:
        return self._ok(
            await self._client.ros_call(RosCallRequest(v=1, name=name)), "ros_call"
        ).result

    async def close(self) -> None:
        for client in {
            self._client,
            self._intent_client,
            self._disable_client,
            self._safety_client,
        }:
            if client is not None:
                await client.close()


class TaskAwareMotion(IpcMotion):
    """Route manual acquisition and explicit resume through the task transaction."""

    def bind_tasks(self, tasks: TaskExecutor) -> None:
        self.tasks = tasks

    settings: SettingsService | None = None
    _manual_clock: Callable[[], float] = time.monotonic

    def bind_clock(self, clock: Callable[[], float]) -> None:
        """Use the same steady domain as Agent ingress/deadline construction."""
        self._manual_clock = clock

    async def send_intent(
        self, envelope: ManualIntentEnvelope, *, received_steady: float, deadline_steady: float
    ) -> None:
        """Select vehicle-owned settings, then hand a complete frame to the transport."""
        if self.settings is None:
            raise self._errors.domain(
                ErrorCode.UNAVAILABLE, "vehicle driving profile is not selected"
            )
        if self._manual_clock() >= deadline_steady:
            return
        snapshot = self.settings.published_snapshot
        await super().send_intent_frame(
            envelope,
            received_steady=received_steady,
            deadline_steady=deadline_steady,
            driving=snapshot.driving,
            driving_version=snapshot.driving_version,
        )

    async def manual(
        self,
        envelope: Envelope,
        *,
        received_steady: float | None = None,
        deadline_steady: float | None = None,
        driving: DrivingValues | None = None,
        driving_version: int | None = None,
    ) -> ManualReply:
        if envelope.type in {"control.release", "safety.estop.reset", "safety.fault.recover"}:
            return await super().manual(
                envelope,
                received_steady=received_steady,
                deadline_steady=deadline_steady,
            )
        if self.settings is None:
            raise self._errors.domain(
                ErrorCode.UNAVAILABLE, "vehicle driving profile is not selected"
            )
        for attempt in range(5):
            if envelope.type == "control.acquire":
                try:
                    retired = await self.tasks.control_current("takeover", envelope.request_id)
                except self._errors.domain as exc:
                    if exc.code is not ErrorCode.UNAVAILABLE or attempt == 4:
                        raise
                    await asyncio.sleep(0.05)
                    continue
            async with self.settings.runtime.admission():
                if envelope.type == "control.acquire":
                    if not await self.tasks.manual_handoff_matches(retired):
                        continue  # Release the gate before retiring the changed owner.
                snapshot = self.settings.published_snapshot
                return await super().manual(
                    envelope,
                    received_steady=received_steady,
                    deadline_steady=deadline_steady,
                    driving=snapshot.driving,
                    driving_version=snapshot.driving_version,
                )
        raise self._errors.domain(
            ErrorCode.UNAVAILABLE, "task ownership changed before manual handoff"
        )
