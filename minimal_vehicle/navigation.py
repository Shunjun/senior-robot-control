"""Process-local task owner, independent of websocket sessions and raster revisions."""

import asyncio
import logging
from math import ceil, cos, floor, hypot, isfinite, sin
from threading import Event
from uuid import uuid4

import numpy as np
from senior_contracts.errors import ErrorCode
from senior_contracts.snapshot import RobotPosePayload, TaskExecutionView
from vehicle_manager.tasks import lifecycle as tasks

from minimal_vehicle.frontier import Frontier, contains, distance, half_extents, local
from minimal_vehicle.nav2 import Nav2Canceled, Nav2CleanupError

LOGGER = logging.getLogger(__name__)
# Match the local hardware recovery cadence between bounded cleanup attempts.
_CLEANUP_RETRY_SECONDS = 1.0


def _opening(raster, pose, radius):
    """Local obstruction signature centred on a world position, stable across tile shifts."""
    g = raster.geometry
    x, y = local(g, pose)
    x, y = floor(x), floor(y)
    n = ceil(radius / g.resolution)
    # A measured/inferred transition or a candidate becoming a stable wall
    # changes no traversability. Treat map growth as open until walls appear.
    window = raster.navigation_view(np.s_[max(0, y - n) : y + n + 1, max(0, x - n) : x + n + 1])
    rows, cols = np.nonzero(window >= 3)
    # Store occupied offsets rather than pixels from a particular grid revision.
    return (g.resolution, (rows - min(y, n)).tobytes(), (cols - min(x, n)).tobytes())


class _FrontierSelection:
    """One motion segment. Proposal failures persist across segments of this task."""

    def __init__(self, owner, stopped):
        self.owner = owner
        self.stopped = stopped
        self.dimensions = owner.action.dimensions
        self.half_length, self.half_width = half_extents(self.dimensions)
        self.radius = hypot(self.half_length, self.half_width)
        self.chosen = None
        self.raster = None

    def _tried(self, raster, point):
        for old, signature in self.owner.attempts:
            dx, dy = point.x - old.x, point.y - old.y
            c, s = cos(old.yaw), sin(old.yaw)
            # Test against the old footprint in map coordinates. A new grid
            # origin, a slight heading change or another tile cannot erase it.
            if (
                abs(dx * c + dy * s) < self.half_length
                and abs(dy * c - dx * s) < self.half_width
                and signature == _opening(raster, old, self.radius)
            ):
                return True
        return False

    def _candidates(self, raster, start):
        front = Frontier(raster, self.dimensions)
        points = front.candidates(start, self.owner.target)
        return front, [p for p in points if not self._tried(raster, p)]

    async def prepare(self):
        mapping = self.owner.mapping
        self.raster = mapping.raster
        self.front, self.points = await asyncio.to_thread(
            self._candidates, self.raster, mapping.observation.pose
        )
        return bool(self.points)

    async def select(self, plan, tolerance, arrival):
        # Reuse preparation across process startup unless a new image arrived.
        mapping = self.owner.mapping
        while not self.stopped():
            if mapping.raster is not self.raster:
                await self.prepare()
            if self.stopped():
                return None
            result = await self._rank(plan, tolerance, arrival)
            if self.stopped():
                return None
            latest = mapping.raster
            if result is None:
                # Consult growth or locally reopened exits before declaring exhaustion.
                # Failed proposals are filtered even if unrelated cells changed.
                if latest is not self.raster and await self.prepare():
                    if self.stopped():
                        return None
                    if any(distance(mapping.observation.pose, p) > arrival for p in self.points):
                        continue
                return None
            point, path = result
            checked = self.raster
            while latest is not checked:
                viable = await asyncio.to_thread(self._viable, latest, point, path, tolerance)
                if self.stopped():
                    return None
                if not viable:
                    # Replan on the new dual map. This opening may still have a detour.
                    if latest.version != 3:
                        self.owner.attempts.append((point, _opening(latest, point, self.radius)))
                    break
                checked, latest = latest, mapping.raster
            else:
                self.chosen = point, _opening(latest, point, self.radius)
                return point
        return None

    def _viable(self, raster, point, path, tolerance):
        front = Frontier(raster, self.dimensions)
        return (
            front.usable(point)
            and front.score(path, point, self.owner.target, tolerance) is not None
        )

    async def _rank(self, plan, tolerance, arrival):
        start = self.owner.mapping.observation.pose
        final = self.owner.target
        best = None
        winner = None
        for point in self.points:
            if self.stopped():
                return None
            # Candidates are sorted by remaining distance. Even a zero-length
            # path cannot end closer to final than this bound (triangle inequality).
            if best and distance(point, final) - tolerance > best.remaining_and_travel:
                break
            # Only exclude positions already satisfied by this launch's XY
            # checker. No minimum progress towards the final target is required.
            if distance(start, point) <= arrival:
                continue
            path = await plan(point)
            if self.stopped():
                return None
            score = None
            if path and distance(path[0], path[-1]) > arrival:
                score = await asyncio.to_thread(self.front.score, path, point, final, tolerance)
                if self.stopped():
                    return None
            if score is None:
                self.owner.attempts.append((point, _opening(self.raster, point, self.radius)))
            elif best is None or score < best:
                best = score
                winner = point, path
        return winner


class Navigation:
    def __init__(self, mapping, drive, action):
        self.mapping, self.drive, self.action = mapping, drive, action
        self.state = tasks.Lifecycle()
        self.receipts = {}
        self.history = {}
        self.commands = {}
        self.worker = None
        self.attempts = []
        self.target = None
        self.selection = None
        self.stopping = False
        self.closed = False
        self.blocked = False
        self._cleanup_task = None
        self._chassis_paused = False
        mapping.navigation = self

    @property
    def block_reason(self):
        if self.closed:
            return "navigation_closed"
        if self.blocked:
            return "navigation_cleanup_unconfirmed"
        if not self.drive.chassis_available and not self.drive.estop_latched:
            return "chassis_serial_disconnected"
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
        selection_changed = self.selection is not None and self.selection != self.mapping.generation
        localization_lost = getattr(self.mapping, "localization_block_reason", None)
        if selection_changed or (localization_lost and not self.chassis_paused):
            self.stop("cancel")

    def chassis_interrupted(self):
        """Keep the goal while retiring the current execution grant."""
        if self.state.phase in {"starting", "running"}:
            self._chassis_paused = True
            self.stop("pause")

    @property
    def chassis_paused(self) -> bool:
        return self._chassis_paused and self.state.phase in {"revoking", "paused"}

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
            or body.map_generation != self.mapping.generation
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
        elif not all(isfinite(v) for v in (target.x, target.y, target.yaw)):
            error = ErrorCode.CONFLICT
        else:
            # Nav2 plans against the live costmap. The browser image may lag or grow.
            if self.state.task_id is not None:
                self.history[self.state.task_id] = self.state
            state = tasks.Lifecycle(version=self.state.version)
            transition = tasks.command(
                state,
                tasks.Command(operation, "submit", operation, actions=("goal",)),
                self.context(),
            )
            self.state = transition.state
            self.attempts.clear()
            self.target, self.selection = target, self.mapping.generation
            self._start()
        self.receipts[operation] = (fingerprint, error)
        return error

    def command(self, payload, manual=False):
        cached = self.commands.get(payload.request_id)
        if cached is not None:
            return cached[1] if cached[0] == payload else None
        if self.closed or (self.blocked and payload.action == "resume"):
            return None
        if payload.expected_version != self.state.version:
            return None
        changed_map = self.chassis_paused and self.selection != self.mapping.generation
        if payload.action == "resume" and (manual or changed_map):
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
        self._chassis_paused = False
        self.stopping = False
        self.worker = asyncio.create_task(self._execute(self.state.pending))

    def _stopped(self, run):
        if self.stopping or self.state.task_id != run.task_id or self.state.epoch != run.epoch:
            return True
        observation = self.mapping.observation
        if (
            not self.ready
            or self.mapping.generation != run.map_ref
            or observation is None
            or observation.source_id != run.pose_ref
        ):
            self.stop("estop" if self.drive.estop_latched else "cancel")
            return True
        return False

    def _arrival_clear(self):
        return Frontier(self.mapping.raster, self.action.dimensions).fits(
            self.mapping.observation.pose
        )

    async def _segments(self, run):
        def accepted():
            if not self._stopped(run) and self.state.pending == run:
                self._ack()

        def stopped():
            return self._stopped(run)

        def final_visible():
            return contains(self.mapping.raster.geometry, self.target)

        while not stopped():
            if final_visible():
                ok = await self.action.execute(self.target, stopped, accepted)
                if not ok or stopped():
                    return False
                # Nav2 may succeed within tolerance on a prior static revision.
                # Check the actual arrival footprint, including unknown goal centres.
                return self.mapping.raster.version != 3 or self._arrival_clear()

            switching = False

            def retire():
                nonlocal switching
                if stopped():
                    return True
                switching = switching or final_visible()
                return switching

            segment = _FrontierSelection(self, retire)
            available = await segment.prepare()
            if retire():
                continue
            if not available:
                return False
            try:
                await self.action.execute(self.target, retire, accepted, select=segment.select)
            except Nav2CleanupError as exc:
                # An intermediate opening does not complete the requested goal.
                exc.goal_succeeded = False
                raise
            self.drive.revoke_navigation()
            if stopped():
                return False
            if switching or final_visible():
                continue
            if segment.chosen is None:
                return False
            # Both a visited and an aborted opening require a different proposal.
            self.attempts.append(segment.chosen)
        return False

    async def _execute(self, run):
        try:
            ok = await self._segments(run)
        except Nav2CleanupError as exc:
            self.blocked = True
            self.drive.revoke_navigation()
            LOGGER.exception("Nav2 cleanup unresolved; further runs blocked")
            if exc.retry is None:
                if not self.stopping:
                    self.stop("pause")
            elif not self.closed:
                self._cleanup_task = asyncio.create_task(
                    self._retry_cleanup(run, exc.goal_succeeded, exc.retry)
                )
            return
        except Nav2Canceled:
            if not self.stopping:
                self.stop("cancel")
            ok = False
        except Exception:
            LOGGER.exception("Nav2 run failed")
            ok = False
        self._settle(run, ok)

    async def _retry_cleanup(self, run, ok, retry):
        halt = Event()
        attempt = None
        try:
            while not self.closed:
                await asyncio.sleep(_CLEANUP_RETRY_SECONDS)
                attempt = asyncio.create_task(asyncio.to_thread(retry, halt))
                try:
                    await asyncio.shield(attempt)
                except Nav2CleanupError as exc:
                    if exc.retry is not None:
                        retry = exc.retry
                    continue
                self.blocked = False
                self._settle(run, ok)
                return
        except asyncio.CancelledError:
            halt.set()
            if attempt is not None:
                await asyncio.gather(attempt, return_exceptions=True)
            raise
        finally:
            self._cleanup_task = None

    def _settle(self, run, ok):
        if self.state.task_id != run.task_id or self.state.epoch != run.epoch:
            return
        self.drive.revoke_navigation()
        if self._stopped(run):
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
        cleanup = self._cleanup_task
        if cleanup is not None:
            cleanup.cancel()
            await asyncio.gather(cleanup, return_exceptions=True)
            self._cleanup_task = None
        check = getattr(self.action, "check_task", None)
        if check is not None:
            await check
        if self.worker is not None:
            await self.worker
        if self.blocked:
            LOGGER.warning("Nav2 process exit remains unresolved at shutdown")
