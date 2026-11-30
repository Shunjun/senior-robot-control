"""Typed management map/navigation requests; no execution authority."""

from pathlib import Path
from typing import Protocol

from senior_contracts.errors import ErrorCode
from senior_contracts.navigation import RouteProgress

from vehicle_core.errors import DomainError
from vehicle_core.ipc_models import IpcFailure
from vehicle_core.map_messages import (
    MapClearRequest,
    MapExportRequest,
    MapImportRequest,
    MapWriteRequest,
)
from vehicle_core.navigation_messages import (
    NavigationCurrentRequest,
    NavigationEffectRequest,
    NavigationReply,
    NavigationStartRequest,
)
from vehicle_core.values import Pose2D
from vehicle_manager.agent.local_clients import (
    LocalClient,
    MapLifecycleRequest,
    MapWriter,
    lifecycle_request,
)
from vehicle_manager.agent.local_ports import NavigationValues
from vehicle_manager.tasks.lifecycle import Effect
from vehicle_manager.tasks.models import TaskDefinition
from vehicle_manager.tasks.ports import MapReference
from vehicle_manager.tasks.store import TaskStore


class RouteWaypoints(Protocol):
    async def route_poses(
        self, ref: MapReference, waypoint_ids: tuple[str, ...]
    ) -> tuple[Pose2D, ...]: ...


class IpcMapPort:
    def __init__(
        self, client: MapWriter, *, error: type[DomainError], ipc_error: type[Exception]
    ) -> None:
        self._error, self._ipc_error, self._client = error, ipc_error, client

    async def _call(self, request: MapWriteRequest) -> None:
        try:
            reply = await self._client.map_write(request)
        except (self._ipc_error, OSError) as exc:
            raise self._error(ErrorCode.UNAVAILABLE, "ROS map service unavailable") from exc
        if isinstance(reply, IpcFailure):
            raise self._error(ErrorCode.UNAVAILABLE, "ROS map service unavailable")

    async def export(self, operation_id: str, map_ref: MapReference, destination: Path) -> None:
        await self._call(
            MapExportRequest(
                v=1,
                operation_id=operation_id,
                map_id=map_ref.map_id,
                reference_revision=map_ref.reference_revision,
                path=str(destination),
            )
        )

    async def import_(self, operation_id: str, path: Path) -> None:
        await self._call(MapImportRequest(v=1, operation_id=operation_id, path=str(path)))

    async def clear(self, operation_id: str, expected: MapReference) -> None:
        await self._call(
            MapClearRequest(
                v=1,
                operation_id=operation_id,
                map_id=expected.map_id,
                reference_revision=expected.reference_revision,
            )
        )

    async def manage(self, request: MapLifecycleRequest) -> None:
        local = lifecycle_request(request)
        try:
            reply = await self._client.map_write(local)
        except (self._ipc_error, OSError) as exc:
            raise self._error(
                ErrorCode.OPERATION_UNKNOWN, "map operation acknowledgement lost"
            ) from exc
        if isinstance(reply, IpcFailure):
            try:
                code = ErrorCode(reply.error)
            except (ValueError, TypeError):
                code = ErrorCode.UNAVAILABLE
            raise self._error(code, "map operation rejected")
        if reply.operation_id != local.operation_id:
            raise self._error(ErrorCode.OPERATION_UNKNOWN, "map acknowledgement identity changed")


class IpcNavigation:
    """Only a matching explicit acknowledgement counts as an accepted action."""

    def __init__(
        self,
        client: LocalClient,
        waypoints: RouteWaypoints | None = None,
        *,
        tasks: TaskStore | None = None,
        values: NavigationValues,
    ) -> None:
        self._values = values
        self._client = client
        self._waypoints = waypoints
        self._tasks = tasks

    async def _call(
        self, request: NavigationStartRequest | NavigationEffectRequest
    ) -> NavigationReply:
        try:
            reply = (
                await self._client.navigation_start(request)
                if isinstance(request, NavigationStartRequest)
                else await self._client.navigation_effect(request)
            )
        except (self._values.ipc_error, OSError) as exc:
            raise self._values.error(ErrorCode.UNAVAILABLE, "ROS navigation unavailable") from exc
        if (
            isinstance(request, NavigationStartRequest)
            and isinstance(reply, IpcFailure)
            and reply.error == "rejected"
            and reply.execution_id == request.execution_id
        ):
            raise self._values.route_rejected()
        if isinstance(reply, IpcFailure) or reply.execution_id != request.execution_id:
            raise self._values.error(ErrorCode.UNAVAILABLE, "ROS navigation unavailable")
        return reply

    async def task_poses(self, task: TaskDefinition) -> tuple[Pose2D, ...]:
        if self._waypoints is None:
            raise self._values.route_rejected()
        return await self._waypoints.route_poses(task.map_ref, task.waypoint_ids)

    async def task_effect(self, effect: Effect, task: TaskDefinition) -> bool | None:
        if effect.kind == "plan":
            if effect.map_ref is None:
                raise self._values.route_rejected()
            direct = await self._tasks.execution_route(effect.task_id) if self._tasks else None
            if direct is None:
                raise self._values.route_rejected()
            poses = tuple(
                self._values.pose(*direct[int(action.split(":", 1)[0])])
                for action in effect.remaining
            )
            plan = self._values.route_plan(
                execution_id=effect.task_id,
                task_id=task.task_id,
                map_id=task.map_ref.map_id,
                reference_revision=task.map_ref.reference_revision,
                map_generation=effect.map_ref,
                poses=[[p.x, p.y, p.yaw] for p in poses],
                task_epoch=effect.epoch,
                effect_id=effect.effect_id,
                action_ids=list(effect.remaining),
                pose_ref=effect.pose_ref,
            )
            reply = await self._call(
                NavigationStartRequest(
                    v=1,
                    execution_id=effect.task_id,
                    plan=plan,
                    effect_sequence=effect.dispatch_sequence,
                    settled_through=effect.settled_through,
                )
            )
        elif effect.kind in {"terminal_release", "terminal_settled"}:
            reply = await self._call(
                NavigationEffectRequest(
                    v=1,
                    type="navigation.task_settled"
                    if effect.kind == "terminal_settled"
                    else "navigation.task_terminal",
                    execution_id=effect.task_id,
                    effect_id=effect.effect_id,
                    task_epoch=effect.epoch,
                    terminal_outcome=effect.terminal_outcome,
                    effect_sequence=effect.dispatch_sequence,
                    settled_through=effect.settled_through,
                )
            )
        else:
            reply = await self._call(
                NavigationEffectRequest(
                    v=1,
                    type="navigation.task_cancel",
                    execution_id=effect.task_id,
                    effect_sequence=effect.dispatch_sequence,
                    settled_through=effect.settled_through,
                    effect_id=effect.effect_id,
                    task_epoch=effect.epoch,
                )
            )
        return self._effect_result(reply, effect)

    async def task_effect_status(self, effect: Effect) -> bool | None:
        reply = await self._call(
            NavigationEffectRequest(
                v=1,
                type="navigation.task_settled"
                if effect.kind == "terminal_settled"
                else "navigation.task_status",
                execution_id=effect.task_id,
                effect_sequence=effect.dispatch_sequence,
                settled_through=effect.settled_through,
                effect_id=effect.effect_id,
                task_epoch=effect.epoch,
                effect_kind=effect.kind,
                terminal_outcome=effect.terminal_outcome,
            )
        )
        return self._effect_result(reply, effect)

    @staticmethod
    def _effect_result(reply: NavigationReply, effect: Effect) -> bool | None:
        if (
            reply.lifecycle_version != 2
            or reply.effect_id != effect.effect_id
            or reply.task_epoch != effect.epoch
        ):
            return None
        if reply.execution_id != effect.task_id:
            return None
        if effect.kind == "terminal_settled":
            return True if reply.collected is True and reply.accepted is True else None
        if effect.kind == "terminal_release":
            return (
                True
                if (
                    reply.terminal_outcome == effect.terminal_outcome
                    and reply.identity_released is True
                    and reply.accepted is True
                )
                else None
            )
        if effect.kind == "revoke":
            return (
                True
                if (
                    (reply.sources_fenced_through_epoch or -1) >= effect.epoch
                    and reply.controller_output_exited is True
                )
                else None
            )
        result = reply.accepted
        return result if isinstance(result, bool) else None

    async def status(self, execution_id: str) -> RouteProgress | None:
        reply = await self._call(
            NavigationEffectRequest(v=1, type="navigation.task_status", execution_id=execution_id)
        )
        return self._progress(reply)

    async def current(self) -> RouteProgress | None:
        try:
            reply = await self._client.navigation_current(NavigationCurrentRequest(v=1))
        except (self._values.ipc_error, OSError) as exc:
            raise self._values.error(ErrorCode.UNAVAILABLE, "ROS navigation unavailable") from exc
        if isinstance(reply, IpcFailure):
            raise self._values.error(ErrorCode.UNAVAILABLE, "ROS navigation unavailable")
        return reply.progress

    def _progress(self, reply: NavigationReply) -> RouteProgress | None:
        return reply.progress
