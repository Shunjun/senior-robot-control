"""Original management edit lanes and durable task admission; no actuator ownership."""

import asyncio
import hashlib
import json
import logging
import re
import time
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import dataclass, replace
from datetime import datetime
from pathlib import Path
from typing import TYPE_CHECKING, Generic, Protocol, TypeVar, runtime_checkable

from senior_contracts.errors import ErrorCode
from senior_contracts.navigation import (
    WaypointCreateBody,
)
from senior_contracts.snapshot import TaskExecutionView
from senior_contracts.tasks import (
    NavigationGoalRequest,
    NavigationReturnHomeRequest,
    TaskCommandReceiptPayload,
    TaskEditBody,
    TaskNavigationState,
)
from senior_contracts.wire import (
    OperationRequest,
    TaskExecutionEnvelope,
)

from vehicle_core.values import MapRef, OperationResult, OperationStatus, Pose2D
from vehicle_manager.agent.local_clients import MapLifecycleRequest
from vehicle_manager.agent.ports import Journal, JournalEntryReading
from vehicle_manager.agent.request_ports import HomeServicePort, Metrics, RequestValues, ResultT
from vehicle_manager.agent.state_ports import StatePort
from vehicle_manager.agent.workspace import WorkspaceReader
from vehicle_manager.storage.domain_bindings import StoredWaypoint, Waypoint
from vehicle_manager.tasks.executor import TaskExecutor
from vehicle_manager.tasks.models import TaskDefinition
from vehicle_manager.tasks.ports import MapReference, PoseReading
from vehicle_manager.tasks.schedule import Schedule
from vehicle_manager.tasks.store import TaskStore
from vehicle_manager.waypoints.home_ports import LocalizedReading
from vehicle_manager.waypoints.store import WaypointStore

if TYPE_CHECKING:
    from senior_mapping.archive import BundleManifest

logger = logging.getLogger("vehicle_manager.agent")

_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")


@dataclass(frozen=True)
class Deadlines:
    """Request budgets: edit/map in seconds, safety in milliseconds."""

    edit: float = 5.0
    map: float = 120.0
    safety_ms: float = 500.0

    def __post_init__(self) -> None:
        if min(self.edit, self.map, self.safety_ms / 1000) <= 0:
            raise ValueError("deadlines must be positive")


class TaskPort(Protocol):
    async def create(self, body: TaskEditBody) -> int: ...

    async def update(self, body: TaskEditBody, expected_revision: int) -> int: ...

    async def delete(self, task_id: str, expected_revision: int, *, operation_id: str) -> int: ...

    async def set_enabled(self, task_id: str, enabled: bool, expected_revision: int) -> int: ...


class HomePort(Protocol):
    async def set_current(self, expected_revision: int) -> int: ...

    async def home_revision(self) -> int: ...


MapConsumerT = TypeVar("MapConsumerT", contravariant=True)


class MapPort(Protocol[MapConsumerT]):
    async def export(self, operation_id: str, map_ref: MapConsumerT, destination: Path) -> None: ...

    async def import_(self, operation_id: str, path: Path) -> None: ...

    async def clear(self, operation_id: str, expected: MapConsumerT) -> None: ...


@runtime_checkable
class ManagedMapPort(Protocol):
    async def manage(self, request: MapLifecycleRequest) -> None: ...


Action = Callable[[], Awaitable[int | None]]


class NavigationAction(Protocol):
    async def __call__(
        self, request: NavigationGoalRequest | NavigationReturnHomeRequest
    ) -> None: ...


class Dispatcher(Generic[ResultT]):
    """Runs task, home, and map edits on the robot. Edit and map work use separate lanes."""

    def __init__(
        self,
        robot_id: str,
        *,
        journal: Journal,
        values: RequestValues[ResultT],
        tasks: TaskPort,
        home: HomePort,
        maps: MapPort[MapReference],
        deadlines: Deadlines,
        metrics: Metrics,
        map_root: Path,
        admit: Callable[[OperationRequest], None],
        navigation: NavigationAction | None = None,
        waypoint_create: Callable[[WaypointCreateBody], Awaitable[None]] | None = None,
    ) -> None:
        self._values = values
        self._robot_id = robot_id
        self._journal = journal
        self._tasks = tasks
        self._home = home
        self._maps = maps
        self._deadlines = deadlines
        self._metrics = metrics
        self._map_root = map_root
        self._admit = admit
        self._navigation = navigation
        self._waypoint_create = waypoint_create
        self._lanes = {"edit": asyncio.Lock(), "map": asyncio.Lock()}
        self._queue_counters = {
            key: values.counter("tasks." + key + ".lock_wait") for key in self._lanes
        }

    async def run(self, envelope: OperationRequest) -> ResultT:
        payload = envelope.payload
        operation_id = payload.operation_id
        durable: LifecycleNavigationOperations[ResultT] | None = (
            self._navigation
            if isinstance(self._navigation, LifecycleNavigationOperations)
            else None
        )
        if envelope.type == "operation.query":
            if durable is not None:
                result = await durable.query(operation_id)
                if result is not None:
                    return result
            entry = await self._journal.get(operation_id)
            if entry is None:
                raise self._values.error(ErrorCode.OPERATION_UNKNOWN, "operation was never issued")
            return self._values.result(operation_id, entry.status)

        fingerprint = _fingerprint(envelope)
        existing = await self._journal.get(operation_id)
        if existing is not None and existing.fingerprint != fingerprint:
            raise self._values.error(ErrorCode.CONFLICT, "operation id was used for other content")
        if durable is not None and (
            envelope.type == "navigation.goal" or envelope.type == "navigation.return_home"
        ):
            if existing is None:
                self._admit(envelope)
            elif await durable.query(operation_id) is None:
                return self._replay(existing, fingerprint)
            return await durable.accept(envelope, fingerprint)
        if existing is not None:
            return self._replay(existing, fingerprint)
        self._admit(envelope)
        lane, action = self._plan(envelope)
        existing = await self._journal.begin(operation_id, fingerprint)
        if existing is not None:
            return self._replay(existing, fingerprint)
        self._note("operation_accepted", envelope)
        return await self._execute(envelope, lane, action)

    def _replay(self, entry: JournalEntryReading, fingerprint: str) -> ResultT:
        if entry.fingerprint != fingerprint:
            raise self._values.error(ErrorCode.CONFLICT, "operation id was used for other content")
        # A retry is acknowledged as success only when the robot's commit is on record.
        if entry.status is self._values.status.SUCCEEDED:
            return self._values.result(entry.operation_id, entry.status)
        if entry.status is self._values.status.FAILED:
            raise self._values.not_committed(
                entry.error or ErrorCode.CONFLICT, "operation failed earlier", entry.status
            )
        if entry.status is self._values.status.NEEDS_REVIEW:
            raise self._values.not_committed(
                ErrorCode.OPERATION_UNKNOWN, "operation outcome needs review", entry.status
            )
        raise self._values.not_committed(
            ErrorCode.CONFLICT, "operation is still running", entry.status
        )

    async def _execute(self, envelope: OperationRequest, lane: str, action: Action) -> ResultT:
        operation_id = envelope.payload.operation_id
        started = False

        async def guarded() -> int | None:
            nonlocal started
            token = object()
            counter = self._queue_counters[lane]
            counter.enqueue(token, time.monotonic())
            try:
                async with self._lanes[lane]:
                    counter.start(token, time.monotonic())
                    started = True
                    return await action()
            finally:
                counter.finish(token, time.monotonic())

        deadline = self._deadlines.map if lane == "map" else self._deadlines.edit
        try:
            revision = await asyncio.wait_for(guarded(), timeout=deadline)
        except self._values.error as exc:
            uncertain = started and exc.code in {ErrorCode.OPERATION_UNKNOWN, ErrorCode.TIMEOUT}
            status = self._values.status.NEEDS_REVIEW if uncertain else self._values.status.FAILED
            await self._close(envelope, status, exc.code)
            raise
        except asyncio.TimeoutError:
            # A request that never left the queue changed nothing. One that did is unknown.
            status = self._values.status.NEEDS_REVIEW if started else self._values.status.FAILED
            await self._close(envelope, status, ErrorCode.TIMEOUT)
            raise self._values.error(ErrorCode.TIMEOUT, "operation deadline passed") from None
        except asyncio.CancelledError:
            await asyncio.shield(self._close(envelope, self._values.status.NEEDS_REVIEW, None))
            raise
        except Exception:
            logger.exception("operation port failed")
            await self._close(envelope, self._values.status.NEEDS_REVIEW, None)
            raise self._values.error(
                ErrorCode.OPERATION_UNKNOWN, "operation outcome is unknown"
            ) from None
        await self._journal.finish(operation_id, self._values.status.SUCCEEDED, revision=revision)
        self._metrics.inc(
            "agent_operations_total",
            operation=envelope.type,
            result=self._values.status.SUCCEEDED.value,
        )
        self._note("operation_completed", envelope)
        return self._values.result(operation_id, self._values.status.SUCCEEDED)

    async def _close(
        self, envelope: OperationRequest, status: OperationStatus, error: ErrorCode | None
    ) -> None:
        await self._journal.finish(envelope.payload.operation_id, status, error=error)
        result = error.value if status is self._values.status.FAILED and error else status.value
        self._metrics.inc("agent_operations_total", operation=envelope.type, result=result)
        self._note("operation_failed", envelope)

    def _note(self, event: str, envelope: OperationRequest) -> None:
        # Only the event name and correlation ids are logged; bodies may hold secrets.
        logger.info(
            event,
            extra={
                "event": event,
                "robot_id": self._robot_id,
                "request_id": envelope.request_id,
                "operation_id": envelope.payload.operation_id,
            },
        )

    def _plan(self, envelope: OperationRequest) -> tuple[str, Action]:
        operation_id = envelope.payload.operation_id
        try:
            if envelope.type == "task.create":
                return "edit", lambda: self._tasks.create(envelope.payload.body)
            if envelope.type == "task.update":
                return "edit", lambda: self._tasks.update(
                    envelope.payload.body, envelope.payload.expected_revision
                )
            if envelope.type == "task.delete":
                return "edit", lambda: self._tasks.delete(
                    envelope.payload.body.task_id,
                    envelope.payload.expected_revision,
                    operation_id=operation_id,
                )
            if envelope.type == "task.enable":
                return "edit", lambda: self._tasks.set_enabled(
                    envelope.payload.body.task_id,
                    envelope.payload.body.enabled,
                    envelope.payload.expected_revision,
                )
            if envelope.type == "waypoint.create":
                waypoint_create = self._waypoint_create
                if waypoint_create is None:
                    raise self._values.error(
                        ErrorCode.UNAVAILABLE, "waypoint editing is unavailable"
                    )
                return "edit", lambda: self._none(waypoint_create(envelope.payload.body))
            if envelope.type == "home.set":
                return "edit", lambda: self._set_home(envelope.payload.expected_revision)
            if envelope.type in {"navigation.goal", "navigation.return_home"}:
                navigation = self._navigation
                if navigation is None:
                    raise self._values.error(
                        ErrorCode.UNAVAILABLE, "qualified navigation is unavailable"
                    )
                return "edit", lambda: self._none(navigation(envelope))
            if envelope.type in {
                "map.create",
                "map.activate",
                "map.delete",
                "map.calibrate",
                "map.home",
            }:
                maps = self._maps
                if not isinstance(maps, ManagedMapPort):
                    raise self._values.error(ErrorCode.UNAVAILABLE, "map lifecycle unavailable")
                return "map", lambda: self._none(maps.manage(envelope))
            if envelope.type == "map.export":
                ref = _map_ref(envelope.payload.body, self._values.map_reference)
                destination = self._transfer_path(envelope.payload.body.name)
                return "map", lambda: self._none(self._maps.export(operation_id, ref, destination))
            if envelope.type == "map.import":
                source = self._transfer_path(envelope.payload.body.name)
                return "map", lambda: self._none(self._maps.import_(operation_id, source))
            if envelope.type == "map.clear":
                ref = _map_ref(envelope.payload.body, self._values.map_reference)
                return "map", lambda: self._none(self._maps.clear(operation_id, ref))
        except (KeyError, TypeError, ValueError) as exc:
            raise self._values.error(ErrorCode.VALIDATION, "invalid operation body") from exc
        raise self._values.error(ErrorCode.VALIDATION, "unsupported operation")

    async def _set_home(self, expected_revision: int) -> int:
        return await self._home.set_current(expected_revision)

    @staticmethod
    async def _none(call: Awaitable[None]) -> int | None:
        await call
        return None

    def _transfer_path(self, name: str) -> Path:
        """Map bundles live under one robot-chosen directory; the cloud names only a file."""
        if not _NAME.fullmatch(name):
            raise ValueError("bundle name is not allowed")
        return self._map_root / name


def _fingerprint(envelope: OperationRequest) -> str:
    payload = envelope.payload
    canonical = json.dumps(
        [envelope.type, payload.expected_revision, payload.body.model_dump(mode="json")],
        sort_keys=True,
        separators=(",", ":"),
        default=str,
    )
    return hashlib.sha256(canonical.encode()).hexdigest()


def _required(expected: int | None) -> int:
    if expected is None:
        raise ValueError("expected revision is required")
    return expected


MapT = TypeVar("MapT", bound=MapReference)


# //Compatible: retained for historical external readers; actual requests use DTO attributes.
def _text(body: Mapping[str, object], key: str) -> str:
    value = body[key]
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{key} must be text")
    return value


class ReferenceBody(Protocol):
    @property
    def map_id(self) -> str: ...
    @property
    def reference_revision(self) -> int: ...


def _map_ref(body: ReferenceBody, map_reference: Callable[[str, int], MapT]) -> MapT:
    return map_reference(body.map_id, body.reference_revision)


# ---------------------------------------------------------------- adapters over the existing stores


class StoreTaskPort(Generic[ResultT]):
    """Task edits through ``TaskStore``; the store keeps its own SQL and revision check."""

    def __init__(
        self,
        store: TaskStore,
        *,
        robot_id: str,
        values: RequestValues[ResultT],
        verify_workspace: Callable[[TaskDefinition, str], Awaitable[None]] | None = None,
    ) -> None:
        self._values = values
        self._store = store
        self._robot_id = robot_id
        self._verify_workspace = verify_workspace

    async def create(self, body: TaskEditBody) -> int:
        definition = self._definition(body)
        await self._qualify_workspace(body, definition)
        stored = await self._store.create(definition)
        return stored.revision

    async def update(self, body: TaskEditBody, expected_revision: int) -> int:
        name = body.name
        if "name" not in body.model_fields_set:
            # //Compatible: old clients preserve the persisted display name.
            current = await self._store.get(body.task_id)
            if current is None:
                raise self._values.error(ErrorCode.CONFLICT, "task does not exist")
            name = current.name
        definition = self._definition(body, name=name)
        await self._qualify_workspace(body, definition)
        stored = await self._store.update(definition, expected_revision)
        return stored.revision

    async def delete(self, task_id: str, expected_revision: int, *, operation_id: str) -> int:
        return await self._store.delete(task_id, expected_revision, operation_id=operation_id)

    async def set_enabled(self, task_id: str, enabled: bool, expected_revision: int) -> int:
        current = await self._store.get(task_id)
        if current is None:
            raise self._values.error(ErrorCode.CONFLICT, "task does not exist")
        stored = await self._store.update(replace(current, enabled=enabled), expected_revision)
        return stored.revision

    async def _qualify_workspace(self, body: TaskEditBody, definition: TaskDefinition) -> None:
        if "grid_id" not in body.model_fields_set:
            return  # //Compatible: older clients omit the raster ID.
        grid_id = body.grid_id
        if grid_id is None or not grid_id.strip():
            raise self._values.error(ErrorCode.VALIDATION, "invalid workspace grid id")
        if self._verify_workspace is None:
            raise self._values.error(ErrorCode.UNAVAILABLE, "workspace editing is unavailable")
        await self._verify_workspace(definition, grid_id)

    def _definition(self, body: TaskEditBody, *, name: str | None = None) -> TaskDefinition:
        try:
            created = datetime.fromisoformat(body.created_at)
            raw = body.schedule
            schedule = (
                Schedule(
                    "interval", body.timezone, created_at=created, every_seconds=raw.every_seconds
                )
                if raw.kind == "interval"
                else Schedule("cron", body.timezone, expression=raw.expression)
            )
            return TaskDefinition(
                task_id=body.task_id,
                robot_id=self._robot_id,
                map_ref=_map_ref(body, self._values.map_reference),
                waypoint_ids=tuple(body.waypoint_ids),
                schedule=schedule,
                timezone=body.timezone,
                enabled=body.enabled,
                revision=0,
                created_at=created,
                name=name if name is not None else body.name or body.task_id,
            )
        except (TypeError, ValueError) as exc:
            raise self._values.error(ErrorCode.VALIDATION, "invalid task definition") from exc


class StoreHomePort(Generic[ResultT]):
    """Sets home from the pose the robot localizes at, never from a pose the cloud supplies."""

    def __init__(
        self,
        service: HomeServicePort,
        localized: Callable[[], LocalizedReading[Pose2D, MapRef] | None],
        *,
        values: RequestValues[ResultT],
    ) -> None:
        self._values = values
        self._service = service
        self._localized = localized

    async def set_current(self, expected_revision: int) -> int:
        pose = self._localized()
        if pose is None or not pose.healthy:
            raise self._values.error(ErrorCode.LOCALIZATION_UNAVAILABLE, "robot is not localized")
        await self._service.set_current(pose, expected_revision=expected_revision)
        return await self._service.home_revision()

    async def home_revision(self) -> int:
        return await self._service.home_revision()


class MapOperationOwner(Protocol):
    async def export_bundle(
        self, map_ref: MapRef, destination: Path, *, operation_id: str | None = None
    ) -> "BundleManifest": ...
    async def import_bundle(
        self, path: Path, robot_id: str, *, operation_id: str | None = None
    ) -> OperationResult: ...
    async def clear_map(
        self, expected: MapRef, *, operation_id: str | None = None
    ) -> OperationResult: ...


class StoreMapPort:
    """Map export, import, and clear through ``MapOperations``, which owns its own journal."""

    def __init__(self, operations: MapOperationOwner, *, robot_id: str) -> None:
        self._operations = operations
        self._robot_id = robot_id

    async def export(self, operation_id: str, map_ref: MapReference, destination: Path) -> None:
        await self._operations.export_bundle(
            MapRef(map_ref.map_id, map_ref.reference_revision),
            destination,
            operation_id=operation_id,
        )

    async def import_(self, operation_id: str, path: Path) -> None:
        await self._operations.import_bundle(path, self._robot_id, operation_id=operation_id)

    async def clear(self, operation_id: str, expected: MapReference) -> None:
        await self._operations.clear_map(
            MapRef(expected.map_id, expected.reference_revision), operation_id=operation_id
        )


class _TaskRouteReceiver(Generic[ResultT]):
    def __init__(
        self,
        executor: TaskExecutor,
        fingerprint: str,
        state: StatePort,
        *,
        values: RequestValues[ResultT],
    ) -> None:
        self._values = values
        self.executor, self.fingerprint, self.state = executor, fingerprint, state

    async def start_poses(
        self,
        execution_id: str,
        map_ref: MapReference,
        map_generation: str,
        poses: tuple[PoseReading, ...],
    ) -> None:
        live = await self.state.read()
        self.executor.context = live.for_tasks(self.executor.context.connected)
        await self.executor.submit_route(
            execution_id, self.fingerprint, map_ref, map_generation, poses
        )

    async def cancel_current(self) -> None:
        raise self._values.error(ErrorCode.VALIDATION, "use lifecycle cancellation")


class LifecycleNavigationOperations(Generic[ResultT]):
    """Direct target validation plus atomic task acceptance; no outer journal.begin."""

    def __init__(
        self,
        executor: "TaskExecutor",
        state: StatePort,
        workspace: WorkspaceReader,
        waypoints: WaypointStore[Waypoint, StoredWaypoint, Pose2D, MapRef],
        *,
        values: RequestValues[ResultT],
    ) -> None:
        self._values = values
        self.executor, self.state, self.workspace, self.waypoints = (
            executor,
            state,
            workspace,
            waypoints,
        )

    async def query(self, operation_id: str, *, acceptance: bool = False) -> ResultT | None:
        service = self.executor.lifecycle
        assert service is not None
        await service.start()
        receipt = await service.store.query(operation_id)
        if receipt is None:
            return None
        if not receipt.accepted:
            raise self._values.error(ErrorCode.UNAVAILABLE, receipt.reason)
        state = await service.store.load(receipt.task_id)
        status = self._values.status.ACCEPTED
        if not acceptance:
            status = {
                "starting": self._values.status.DISPATCHING,
                "running": self._values.status.RUNNING,
                "succeeded": self._values.status.SUCCEEDED,
                "failed": self._values.status.FAILED,
            }.get(state.phase, status)
        if state.phase == "empty":
            raise self._values.error(ErrorCode.UNAVAILABLE, "task execution is empty")
        return self._values.task_result(
            operation_id,
            status,
            TaskNavigationState(
                execution_id=receipt.task_id,
                phase=state.phase,
                epoch=state.epoch,
                completed=list(state.completed),
                remaining=list(state.remaining),
            ),
        )

    async def execution_view(self, execution_id: str) -> TaskExecutionView:
        """T6 projection only; T2/T5 own the enclosing vehicle frame and authority."""
        service = self.executor.lifecycle
        assert service is not None
        await service.start()
        state = await service.store.load(execution_id)
        actions: list[str] = []
        if state.phase == "paused":
            if (
                self.executor.current_context().motion_allowed
                and await service.store.tasks.execution_route(execution_id) is not None
            ):
                actions.append("resume")
            actions.extend(("cancel", "takeover"))
        elif state.phase in {"starting", "running", "revoking"}:
            actions.extend(("pause", "cancel", "takeover"))
        return TaskExecutionView(
            task_id=execution_id,
            version=state.version,
            phase=state.phase,
            completed=len(state.completed),
            total=len(state.actions),
            stopped_for=state.stopped_for,
            allowed_actions=actions,
        )

    async def execution_command(self, envelope: TaskExecutionEnvelope) -> ResultT:
        from vehicle_manager.tasks.lifecycle import Command
        from vehicle_manager.tasks.lifecycle_store import RequestConflict, VersionConflict

        service = self.executor.lifecycle
        assert service is not None
        await service.start()
        payload = envelope.payload
        previous = await service.store.query(payload.request_id)
        if previous is None and payload.action == "resume":
            live = await self.state.read()
            self.executor.context = live.for_tasks(self.executor.context.connected)
            if await service.store.tasks.execution_route(payload.task_id) is None:
                raise self._values.error(ErrorCode.UNAVAILABLE, "accepted task targets need review")
        # The durable request identity is nested, so a transport retry may change
        # its outer session/epoch/id without changing the accepted task command.
        fingerprint = hashlib.sha256(
            json.dumps(payload.model_dump(), sort_keys=True, separators=(",", ":")).encode()
        ).hexdigest()
        try:
            result = await service.command(
                Command(payload.request_id, payload.action, payload.task_id),
                expected_version=payload.expected_version,
                operation_fingerprint=fingerprint,
            )
        except (VersionConflict, RequestConflict) as exc:
            raise self._values.error(
                ErrorCode.CONFLICT, "task version or request conflicts"
            ) from exc
        except KeyError as exc:
            raise self._values.error(ErrorCode.VALIDATION, "unknown task execution") from exc
        assert result.receipt is not None
        # Commit/receipt means accepted, not completion of the external boundary.
        # The regular runtime also reconciles if this request is interrupted here.
        await service.reconcile(payload.task_id)
        return self._values.task_result(
            payload.request_id,
            self._values.status.ACCEPTED,
            TaskCommandReceiptPayload(
                request_id=result.receipt.request_id,
                task_id=result.receipt.task_id,
                accepted=result.receipt.accepted,
                reason=result.receipt.reason,
                version=result.receipt.version,
            ),
        )

    async def accept(
        self, envelope: NavigationGoalRequest | NavigationReturnHomeRequest, fingerprint: str
    ) -> ResultT:
        operation_id = envelope.payload.operation_id
        previous = await self.query(operation_id, acceptance=True)
        if previous is not None:
            return previous
        receiver = _TaskRouteReceiver(self.executor, fingerprint, self.state, values=self._values)
        validate = self._values.direct_navigation(
            self.state, self.workspace, self.waypoints, receiver
        )
        await asyncio.wait_for(validate(envelope), 3.0)
        result = await self.query(operation_id, acceptance=True)
        assert result is not None
        return result

    async def __call__(self, request: NavigationGoalRequest | NavigationReturnHomeRequest) -> None:
        raise self._values.error(
            ErrorCode.VALIDATION, "navigation submission requires its operation envelope"
        )
