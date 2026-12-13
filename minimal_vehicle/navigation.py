"""Process-local task owner, independent of websocket sessions and raster revisions."""

import asyncio
import logging
from math import cos, isfinite, sin
from uuid import uuid4

from senior_contracts.errors import ErrorCode
from senior_contracts.snapshot import RobotPosePayload, TaskExecutionView
from vehicle_manager.tasks import lifecycle as tasks

LOGGER = logging.getLogger(__name__)


class Navigation:
    def __init__(self, mapping, drive, action):
        self.mapping, self.drive, self.action = mapping, drive, action
        self.state = tasks.Lifecycle()
        self.receipts = {}
        self.history = {}
        self.commands = {}
        self.worker = None
        self.target = None
        self.selection = None
        self.stopping = False
        self.closed = False
        self.blocked = False
        mapping.navigation = self

    @property
    def block_reason(self):
        if self.closed:
            return "navigation_closed"
        if self.blocked:
            return "navigation_cleanup_unconfirmed"
        reason = getattr(self.mapping, "localization_block_reason", None)
        if reason:
            return reason
        reason = getattr(self.action, "block_reason", None)
        if reason:
            return reason
        if self.drive.estop_latched:
            return "software_latched"
        if self.mapping.raster is None or self.mapping.observation is None:
            return "current_map_localization_unavailable"
        return None

    @property
    def ready(self):
        return self.block_reason is None

    def context(self):
        observation = self.mapping.observation
        return tasks.Context(
            True,
            self.ready,
            observation.source_id if observation else None,
            self.mapping.generation,
        )

    def _ack(self):
        if self.blocked:
            return
        while self.state.pending is not None:
            effect = self.state.pending
            self.state = tasks.acknowledge(
                self.state, effect.effect_id, effect.epoch, ok=True, context=self.context()
            ).state
            if self.state.pending == effect:
                break

    def stop(self, reason="takeover"):
        # Output revocation precedes manual authorization and asynchronous cleanup.
        self.drive.revoke_navigation()
        if self.state.task_id is None or self.state.phase in tasks.TERMINAL:
            return
        self.stopping = True
        if reason in ("cancel", "takeover", "pause"):
            transition = tasks.command(
                self.state, tasks.Command(uuid4().hex, reason, self.state.task_id), self.context()
            )
        else:
            transition = tasks.event(self.state, tasks.Event(reason), self.context())
        self.state = transition.state
        if self.worker is None or self.worker.done():
            self._ack()

    def map_changed(self):
        if getattr(self.mapping, "localization_block_reason", None) or (
            self.selection is not None and self.selection != self.mapping.generation
        ):
            self.stop("cancel")

    def submit(self, request, manual=False):
        operation = request.payload.operation_id
        fingerprint = (request.type, request.payload.model_dump_json())
        if operation in self.receipts:
            previous, error = self.receipts[operation]
            return error if previous == fingerprint else ErrorCode.CONFLICT
        error = None
        body = request.payload.body
        ref, raster = self.mapping.ref, self.mapping.raster
        target = (
            self.mapping.home[0]
            if request.type == "navigation.return_home"
            else RobotPosePayload(x=body.x, y=body.y, yaw=body.yaw)
        )
        if (
            ref is None
            or raster is None
            or body.map_id != ref.map_id
            or body.reference_revision != ref.reference_revision
            or body.grid_id != raster.grid_id
        ):
            error = ErrorCode.CONFLICT
        elif not self.ready or manual or target is None:
            error = ErrorCode.UNAVAILABLE
        elif (
            self.state.task_id is not None
            and self.state.phase not in tasks.TERMINAL
            or self.worker is not None
            and not self.worker.done()
        ):
            error = ErrorCode.CONFLICT
        else:
            g = raster.geometry
            dx, dy = target.x - g.x, target.y - g.y
            x, y = cos(g.yaw) * dx + sin(g.yaw) * dy, -sin(g.yaw) * dx + cos(g.yaw) * dy
            if not all(isfinite(v) for v in (target.x, target.y, target.yaw)) or not (
                0 <= x < g.width * g.resolution and 0 <= y < g.height * g.resolution
            ):
                error = ErrorCode.CONFLICT
            else:
                if self.state.task_id is not None:
                    self.history[self.state.task_id] = self.state
                state = tasks.Lifecycle(version=self.state.version)
                transition = tasks.command(
                    state,
                    tasks.Command(operation, "submit", operation, actions=("goal",)),
                    self.context(),
                )
                self.state = transition.state
                self.target, self.selection = target, self.mapping.generation
                self._start()
        self.receipts[operation] = (fingerprint, error)
        return error

    def command(self, payload, manual=False):
        cached = self.commands.get(payload.request_id)
        if cached is not None:
            return cached[1] if cached[0] == payload else None
        if self.blocked:
            return None
        if payload.expected_version != self.state.version or (
            payload.action == "resume" and manual
        ):
            return None
        transition = tasks.command(
            self.state,
            tasks.Command(payload.request_id, payload.action, payload.task_id),
            self.context(),
        )
        self.state = transition.state
        receipt = transition.receipt
        self.commands[payload.request_id] = (payload, receipt)
        if receipt.accepted:
            if payload.action == "resume":
                self._start()
            else:
                self.drive.revoke_navigation()
                self.stopping = True
                if self.worker is None or self.worker.done():
                    self._ack()
        return receipt

    def _start(self):
        self.stopping = False
        self.worker = asyncio.create_task(self._execute())

    async def _execute(self):
        def accepted():
            if not self.stopping:
                self._ack()

        try:
            ok = await self.action.execute(self.target, lambda: self.stopping, accepted)
        except Exception as exc:
            from minimal_vehicle.nav2 import Nav2CleanupError

            if isinstance(exc, Nav2CleanupError):
                self.blocked = True
                self.drive.revoke_navigation()
                self.stop("fault")
                LOGGER.exception("Nav2 cleanup unresolved; further runs blocked")
                return
            LOGGER.exception("Nav2 run failed")
            ok = False
        self.drive.revoke_navigation()
        if self.stopping:
            self._ack()
        elif ok:
            self.state = tasks.event(
                self.state,
                tasks.Event("action_completed", self.state.epoch, "goal"),
                self.context(),
            ).state
            self.state = tasks.event(
                self.state, tasks.Event("completed", self.state.epoch), self.context()
            ).state
            self._ack()
        else:
            self.state = tasks.event(
                self.state, tasks.Event("failed", self.state.epoch), self.context()
            ).state
            self._ack()

    def query(self, operation):
        state = self.state if self.state.task_id == operation else self.history.get(operation)
        if state is None:
            return None
        return dict(
            execution_id=state.task_id,
            phase=state.phase,
            epoch=state.epoch,
            completed=list(state.completed),
            remaining=list(state.remaining),
        )

    def status(self, operation):
        data = self.query(operation)
        if data is None:
            return "failed"
        if data["phase"] == "succeeded":
            return "succeeded"
        if data["phase"] in tasks.TERMINAL:
            return "failed"
        return "running"

    def view(self):
        state = self.state
        if state.task_id is None:
            return None
        return TaskExecutionView(
            task_id=state.task_id,
            version=state.version,
            phase=state.phase,
            completed=len(state.completed),
            total=len(state.actions),
            stopped_for=state.stopped_for,
            allowed_actions=[]
            if self.blocked or state.phase in tasks.TERMINAL
            else (["resume", "cancel"] if state.phase == "paused" else ["pause", "cancel"]),
        )

    async def close(self):
        self.closed = True
        self.stop("cancel")
        check = getattr(self.action, "check_task", None)
        if check is not None:
            await check
        if self.worker is not None:
            await self.worker
        if self.blocked:
            raise RuntimeError("Nav2 process exit remains unresolved")
