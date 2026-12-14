"""ROS-side end of the agent IPC.

The agent process owns the cloud link and the robot database. It owns no rclpy executor and
publishes no ``/cmd_vel``. This process takes its requests over a local Unix socket and
hands native manual requests to ``CommandNode.manual_request`` and emergency stops to
``submit``. Disconnect and exit retire the original connection's authority; accepted tasks
keep their local execution lifetime. This adapter never writes an actuator velocity.
``rclpy`` is imported inside
``main`` so the request handling below can be tested without ROS.
"""

import asyncio
import fcntl
import importlib
import json
import os
import re
import stat
import time
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import AsyncExitStack, asynccontextmanager
from pathlib import Path
from typing import Any, Protocol, get_args

from pydantic import TypeAdapter, ValidationError
from senior_contracts.json_types import JsonObject
from senior_contracts.learning import LearningStatus
from senior_contracts.snapshot import LocalObservations
from senior_contracts.wire import SimpleEnvelope, validate_envelope
from senior_mapping.backend_messages import (
    BackendCaptureRequest,
    BackendGateRequest,
    BackendGridRequest,
    BackendInstallRequest,
    BackendNextRequest,
    BackendReferenceRequest,
    BackendReply,
    BackendRequest,
    BackendStartRequest,
    BackendStatusRequest,
    BackendStopRequest,
)
from senior_mapping.catalog_api import CatalogEndpoint
from senior_mapping.workspace import WorkspaceMap
from senior_motion_control.arbiter import CommandResult
from senior_motion_control.manual_control import LearningAdmission
from senior_navigation.navigation_adapter import RouteService

from vehicle_core.control_messages import (
    DisableMotionRequest,
    ExitRequest,
    IdentityReply,
    IdentityRequest,
    LearningCapabilityReply,
    LearningCapabilityRequest,
    LearningReply,
    LearningRequest,
    ManualIntentRequest,
    ManualReply,
    ManualRequest,
    PingRequest,
    RosCallReply,
    RosCallRequest,
    SafetyRequest,
)
from vehicle_core.ipc import MAX_FRAME, VersionedReply
from vehicle_core.ipc_models import IpcFailure, IpcRequest, IpcSuccess
from vehicle_core.map_messages import (
    ActiveMapRequest,
    CatalogRequest,
    ManifestRequest,
    MapCalibrationRequest,
    MapClearRequest,
    MapCreateRequest,
    MapExportRequest,
    MapHomeRequest,
    MapImportRequest,
    MapStatusRequest,
    MapTargetRequest,
    MapWriteRequest,
    TileRequest,
    VersionedManifestReply,
)
from vehicle_core.navigation_messages import (
    NavigationCurrentRequest,
    NavigationEffectRequest,
    NavigationFailure,
    NavigationReply,
    NavigationStartRequest,
)
from vehicle_core.route_plan import RoutePlan
from vehicle_core.state_messages import PoseReply, PoseRequest, StateReply, StateRequest
from vehicle_core.values import MapRef

SOCKET_ENV = "SENIOR_AGENT_SOCKET"

_ENVELOPE_KINDS = {
    "stop": "drive.stop",
    "estop": "safety.estop",
}


def _spin_ready_callbacks(executor: Any, *, clock: Callable[[], float] = time.monotonic) -> None:
    """Drain a bounded callback batch before yielding to the IPC event loop."""
    deadline = clock() + 0.004
    for _ in range(16):
        executor.spin_once(timeout_sec=0.0)
        if clock() >= deadline:
            break


def _encoded_state_size(state: StateReply) -> int:
    return len(
        json.dumps(
            state.model_dump(mode="json"),
            separators=(",", ":"),
            allow_nan=False,
            ensure_ascii=True,
        ).encode()
    )


class MappingRequests(Protocol):
    async def backend(self, request: BackendRequest) -> BackendReply: ...


LocalRequest = (
    DisableMotionRequest
    | ExitRequest
    | IdentityRequest
    | LearningCapabilityRequest
    | LearningRequest
    | ManualIntentRequest
    | ManualRequest
    | PingRequest
    | RosCallRequest
    | SafetyRequest
    | ActiveMapRequest
    | CatalogRequest
    | ManifestRequest
    | MapStatusRequest
    | MapWriteRequest
    | TileRequest
    | NavigationCurrentRequest
    | NavigationStartRequest
    | NavigationEffectRequest
    | PoseRequest
    | StateRequest
    | BackendRequest
)
_LOCAL_REQUEST = TypeAdapter(LocalRequest)
_JSON_OBJECT = TypeAdapter(JsonObject)


def _request_models() -> dict[str, type[IpcRequest]]:
    models: dict[str, type[IpcRequest]] = {}
    for model in get_args(LocalRequest):
        if not isinstance(model, type) or not issubclass(model, IpcRequest):
            raise TypeError("local request union must contain canonical request models")
        for kind in get_args(model.model_fields["type"].annotation):
            if isinstance(kind, str):
                models[kind] = model
    return models


_LOCAL_MODELS = _request_models()


class AdapterCore:
    """Maps IPC requests to the arbiter. After ``disable_motion`` nothing drives."""

    def __init__(
        self,
        *,
        robot_id: str,
        submit: Callable[[SimpleEnvelope, float | None], CommandResult],
        disconnect: Callable[[int], None],
        request_exit: Callable[[], None],
        workspace_map: WorkspaceMap | None = None,
        mapping: MappingRequests | CatalogEndpoint | None = None,
        state_provider: Callable[[], StateReply | IpcFailure] | None = None,
        pose_provider: Callable[[], PoseReply | IpcFailure] | None = None,
        state_preview: Callable[[StateReply, int], None] | None = None,
        local_observations: Callable[[], LocalObservations | None] | None = None,
        routes: "RouteService | None" = None,
        navigation_ready: Callable[[], bool] | None = None,
        ros_domain: int | None = None,
        service_probe: Callable[[str], Awaitable[bool | None]] | None = None,
        manual: Callable[
            [ManualRequest | ManualIntentRequest | LearningRequest],
            ManualReply | LearningAdmission | IpcFailure,
        ]
        | None = None,
    ) -> None:
        self._mapping = mapping
        self._robot_id = robot_id
        self._manual = manual
        self._ros_domain = ros_domain
        self._service_probe = service_probe
        self._submit = submit
        self._disconnect = disconnect
        self._request_exit = request_exit
        self._workspace_map = workspace_map
        self._state_provider = state_provider
        self._pose_provider = pose_provider
        self._state_preview = state_preview
        self._local_observations = local_observations
        self._routes = routes
        self._settled_sequence = 0
        self._task_effect_sequences: dict[str, int] = {}
        self._task_effects: dict[str, tuple[str, str, int] | tuple[str, str, int, str]] = {}
        self._task_plans: dict[str, RoutePlan] = {}
        self._navigation_ready = navigation_ready
        self._connection_epoch: int | None = None
        self._disabled_through_epoch = -1
        self._exiting = False

    def release(self) -> None:
        """End the active epoch only. Safe to repeat."""
        epoch, self._connection_epoch = self._connection_epoch, None
        if epoch is not None:
            self._disconnect(epoch)

    def _fit_state_previews(self, state: StateReply) -> None:
        resize_map = self._state_preview if state.scan_layer is not None else None
        local = state.local_observations
        if local is None:
            # //Compatible: preserve the legacy map-preview selection.
            if resize_map is not None:
                for budget in range(96, -1, -1):
                    resize_map(state, budget)
                    if _encoded_state_size(state) <= MAX_FRAME:
                        break
            return

        lidar = local.lidar
        if resize_map is None and lidar is None:
            return
        size = _encoded_state_size(state)
        if size <= MAX_FRAME:
            return
        # The estimate only selects a preview size. Actual encoding still
        # checks the frame cap, and the last attempt keeps both lanes present.
        budget = max(1, 96 * MAX_FRAME // size)
        for kept in dict.fromkeys((budget, max(1, budget // 2), 1)):
            if resize_map is not None:
                resize_map(state, kept)
            if lidar is not None and len(lidar.points) > 2 * kept:
                count = len(lidar.points) // 2
                points = []
                for i in range(kept):
                    index = 2 * (i * count // kept)
                    points.extend(lidar.points[index : index + 2])
                state.local_observations = local.model_copy(
                    update={"lidar": lidar.model_copy(update={"points": points})}
                )
            if _encoded_state_size(state) <= MAX_FRAME:
                return

    async def handle(self, message: object) -> VersionedReply:
        """Decode unknown IPC JSON once, then construct every reply at its owner."""
        try:
            raw = _JSON_OBJECT.validate_python(message)
        except ValidationError:
            return IpcFailure(v=1, error="bad_request")
        kind = raw.get("type")
        if not isinstance(kind, str):
            return IpcFailure(v=1, error="bad_request")
        model = _LOCAL_MODELS.get(kind)
        if model is None:
            return IpcFailure(v=1, error="unknown_type")
        # //Compatible: ignored top-level extensions stay ignored; strict nested plans stay strict.
        fields = {key: value for key, value in raw.items() if key in model.model_fields}
        if model is CatalogRequest or model in get_args(MapWriteRequest):
            fields = raw
        if model is SafetyRequest:
            received = fields.get("received_at")
            if isinstance(received, bool) or not isinstance(received, (int, float)):
                fields["received_at"] = None
        try:
            request = _LOCAL_REQUEST.validate_python(fields)
        except ValidationError:
            if kind.startswith("map."):
                if kind in {"map.manifest", "map.tile"}:
                    ref = raw.get("reference_revision")
                    identity = raw.get("map_id")
                    if (
                        type(ref) is not int
                        or ref < 0
                        or not isinstance(identity, str)
                        or not 1 <= len(identity) <= 128
                    ):
                        return IpcFailure(v=1, error="conflict")
                    grid = raw.get("grid_id")
                    if kind == "map.tile" and (
                        not isinstance(grid, str) or not 1 <= len(grid) <= 128
                    ):
                        return IpcFailure(v=1, error="conflict")
                return IpcFailure(v=1, error="validation")
            return IpcFailure(v=1, error="bad_request")
        if isinstance(
            request, (NavigationCurrentRequest, NavigationStartRequest, NavigationEffectRequest)
        ):
            return await self._route_request(request)
        if isinstance(
            request,
            (
                CatalogRequest,
                MapStatusRequest,
                MapCreateRequest,
                MapTargetRequest,
                MapCalibrationRequest,
                MapHomeRequest,
                MapExportRequest,
                MapImportRequest,
                MapClearRequest,
            ),
        ):
            if not isinstance(self._mapping, CatalogEndpoint) or self._exiting:
                return IpcFailure(v=1, error="unavailable")
            if isinstance(request, CatalogRequest):
                return await self._mapping.read_catalog(request)
            if isinstance(request, MapStatusRequest):
                return await self._mapping.map_status(request)
            return await self._mapping.map_write(request)
        if isinstance(
            request,
            (
                BackendStatusRequest,
                BackendStartRequest,
                BackendStopRequest,
                BackendGateRequest,
                BackendGridRequest,
                BackendReferenceRequest,
                BackendInstallRequest,
                BackendNextRequest,
                BackendCaptureRequest,
            ),
        ):
            if self._mapping is None or isinstance(self._mapping, CatalogEndpoint) or self._exiting:
                return IpcFailure(v=1, error="unavailable")
            return await self._mapping.backend(request)
        if isinstance(request, LearningCapabilityRequest):
            return LearningCapabilityReply(
                v=1,
                learning_protocol_version=1
                if self._manual is not None and os.environ.get("SENIOR_STARTUP_LEARNING_CLAIM")
                else 0,
            )
        if isinstance(request, LearningRequest):
            return await self._learning(request)
        if isinstance(request, (ManualRequest, ManualIntentRequest)):
            if self._manual is None or self._exiting:
                return IpcFailure(v=1, error="unsupported")
            try:
                envelope = validate_envelope(request.envelope.encode(), self._robot_id)
            except ValueError:
                return IpcFailure(v=1, error="bad_request")
            if (isinstance(request, ManualIntentRequest)) != (envelope.type == "drive.intent"):
                return IpcFailure(v=1, error="bad_request")
            if envelope.connection_epoch <= self._disabled_through_epoch:
                return IpcFailure(v=1, error="offline")
            manual_reply = self._manual(request)
            if manual_reply.ok:
                self._connection_epoch = max(self._connection_epoch or 0, envelope.connection_epoch)
            return manual_reply
        if isinstance(request, IdentityRequest):
            if request.robot_id != self._robot_id:
                return IpcFailure(v=1)
            # //Compatible: old adapters omit their runtime ROS domain.
            return (
                IdentityReply(v=1)
                if self._ros_domain is None
                else IdentityReply(v=1, ros_domain=self._ros_domain)
            )
        if isinstance(request, StateRequest):
            if self._state_provider is None or self._exiting:
                return IpcFailure(v=1, error="unavailable")
            state = self._state_provider()
            if isinstance(state, IpcFailure):
                return state
            state.manual_protocol_version = 1 if self._manual is not None else 0
            state.task_lifecycle_version = 2 if self._routes is not None else 0
            # //Compatible: only opted-in agents get the additional fields.
            state.local_observations = (
                self._local_observations()
                if request.local_observations and self._local_observations is not None
                else None
            )
            self._fit_state_previews(state)
            return state
        if isinstance(request, PoseRequest):
            if self._pose_provider is None or self._exiting:
                return IpcFailure(v=1, error="unavailable")
            return self._pose_provider()
        if isinstance(request, (ActiveMapRequest, ManifestRequest, TileRequest)):
            if self._workspace_map is None or self._exiting:
                return IpcFailure(v=1, error="unavailable")
            if isinstance(request, ActiveMapRequest):
                return self._workspace_map.active(request)
            if isinstance(request, TileRequest):
                return self._workspace_map.tile(request)
            manifest = self._workspace_map.manifest(request)
            if (
                isinstance(manifest, VersionedManifestReply)
                and self._navigation_ready is not None
                and self._navigation_ready()
            ):
                manifest.navigation_ready = True
            return manifest
        if isinstance(request, PingRequest):
            return IpcSuccess(v=1)
        if isinstance(request, DisableMotionRequest):
            epoch = request.connection_epoch
            if epoch < max(self._disabled_through_epoch, self._connection_epoch or 0):
                return IpcSuccess(v=1)
            self._disabled_through_epoch = epoch
            self._connection_epoch = None
            if self._workspace_map is not None:
                self._workspace_map.retire_epoch(epoch)
            self._disconnect(epoch)
            return IpcSuccess(v=1)
        if isinstance(request, ExitRequest):
            self._exiting = True
            self.release()
            self._request_exit()
            return IpcSuccess(v=1)
        if isinstance(request, SafetyRequest):
            return self._send(request)
        if isinstance(request, RosCallRequest):
            if self._service_probe is None:
                return IpcFailure(v=1, error="unsupported")
            try:
                result = await asyncio.wait_for(self._service_probe(request.name), 0.6)
            except asyncio.TimeoutError:
                result = False
            return RosCallReply(v=1, result=result)
        return IpcFailure(v=1, error="unknown_type")

    async def _learning(self, request: LearningRequest) -> LearningReply | IpcFailure:
        import hashlib

        from senior_contracts.wire import LearningStartEnvelope, LearningStatusEnvelope
        from senior_perception.learning_client import request_once
        from senior_perception.learning_wire import BeginAttempt, QueryAttempt

        if self._manual is None or self._exiting:
            return IpcFailure(v=1, error="unavailable")
        try:
            envelope = validate_envelope(request.envelope.encode(), self._robot_id)
            if not isinstance(envelope, (LearningStartEnvelope, LearningStatusEnvelope)):
                raise ValueError("learning_envelope")
            if envelope.connection_epoch <= self._disabled_through_epoch:
                return IpcFailure(v=1, accepted=False, error="offline")
            claim = os.environ.get("SENIOR_STARTUP_LEARNING_CLAIM")
            if not claim:
                return IpcFailure(v=1, error="unavailable")
            admission = self._manual(request)
            if isinstance(admission, IpcFailure):
                return admission
            if not isinstance(admission, LearningAdmission):
                return IpcFailure(v=1, error="unavailable")
            local = (
                QueryAttempt(payload=envelope.payload)
                if isinstance(envelope, LearningStatusEnvelope)
                else BeginAttempt(
                    start_request_id=envelope.request_id,
                    payload=envelope.payload,
                    fingerprint=hashlib.sha256(
                        json.dumps(
                            [
                                envelope.robot_id,
                                envelope.session_id,
                                envelope.connection_epoch,
                                envelope.controller_generation,
                                envelope.payload.model_dump(mode="json"),
                            ],
                            sort_keys=True,
                            separators=(",", ":"),
                        ).encode()
                    ).hexdigest(),
                    owner_boot_id=admission.owner_boot_id,
                    output_boot_id=admission.output_boot_id,
                    generation=admission.generation,
                    admitted=admission.can_start,
                    deadline_steady=admission.deadline_steady,
                )
            )
            reply = await asyncio.to_thread(
                request_once, Path(claim).name.removeprefix(".startup-learning-"), local
            )
            if not reply.ok or reply.data is None:
                return IpcFailure(v=1, accepted=False, error="conflict")
            data = reply.data
            if isinstance(envelope, LearningStatusEnvelope):
                if not isinstance(data, LearningStatus):
                    return IpcFailure(v=1, error="unavailable")
                data.can_start = data.can_start and admission.can_start
                if not admission.can_start:
                    data.cannot_start_reason = "control_source_conflict"
            return LearningReply(v=1, data=data)
        except (KeyError, TypeError, ValueError, OSError):
            return IpcFailure(v=1, error="unavailable")

    def _compact_task_effects(self, frontier: int) -> None:
        self._settled_sequence = max(self._settled_sequence, frontier)
        for key, issued in list(self._task_effect_sequences.items()):
            if issued <= self._settled_sequence:
                self._task_effect_sequences.pop(key)
                self._task_effects.pop(key, None)
                self._task_plans.pop(key, None)

    async def _route_request(
        self, request: NavigationCurrentRequest | NavigationStartRequest | NavigationEffectRequest
    ) -> NavigationReply | IpcFailure:
        kind = request.type
        routes = self._routes
        if routes is None:
            return IpcFailure(v=1, error="unavailable")
        if isinstance(request, NavigationCurrentRequest):
            current = routes.current
            return NavigationReply(v=1, progress=current)
        execution_id = request.execution_id
        if not isinstance(execution_id, str) or not 1 <= len(execution_id) <= 128:
            return IpcFailure(v=1, error="bad_request")
        sequence = request.effect_sequence
        if type(sequence) is not int or sequence < 0:
            return IpcFailure(v=1, error="bad_request")
        if isinstance(request, NavigationEffectRequest) and kind == "navigation.task_settled":
            epoch, effect_id = request.task_epoch, request.effect_id
            frontier = request.settled_through
            if (
                type(epoch) is not int
                or epoch < 1
                or not isinstance(effect_id, str)
                or not 1 <= len(effect_id) <= 128
                or sequence < 1
                or type(frontier) is not int
                or frontier < 0
            ):
                return IpcFailure(v=1, error="bad_request")
            if sequence <= self._settled_sequence:
                # An old cleanup retry is only an ACK. Never apply its frontier
                # or scope to newer in-flight records, even with altered payload.
                return NavigationReply(
                    v=1,
                    lifecycle_version=2,
                    execution_id=execution_id,
                    effect_id=effect_id,
                    task_epoch=epoch,
                    accepted=True,
                    collected=True,
                )
            if frontier >= sequence:
                return IpcFailure(v=1, error="bad_request")
            self._compact_task_effects(frontier)
            identity: tuple[str, str, int] | tuple[str, str, int, str] = (
                "terminal_settled",
                execution_id,
                epoch,
            )
            known = self._task_effects.get(effect_id)
            if known is not None and (
                known != identity or self._task_effect_sequences.get(effect_id) != sequence
            ):
                return IpcFailure(v=1, error="conflict")
            covered = [
                key
                for key, old in self._task_effects.items()
                if old[1] == execution_id and old[2] <= epoch
            ]
            if known is None and len(self._task_effects) >= 256 and not covered:
                # //Compatible: R2 could issue GC without reserving it here.
                # At capacity only query an existing downstream obligation;
                # never create a new scope or discard another tombstone.
                found, collected = routes.query_terminal_collection(
                    execution_id, epoch, effect_id, sequence, frontier
                )
                if not found:
                    return IpcFailure(v=1, error="unavailable")
            else:
                # The business identity is durably settled. Replace its old live
                # records with one immutable GC reservation BEFORE issuing I/O.
                for key in covered:
                    self._task_effects.pop(key, None)
                    self._task_effect_sequences.pop(key, None)
                    self._task_plans.pop(key, None)
                self._task_effects[effect_id] = identity
                self._task_effect_sequences[effect_id] = sequence
                collected = routes.collect_terminal(
                    execution_id, epoch, effect_id, sequence, frontier
                )
            return NavigationReply(
                v=1,
                lifecycle_version=2,
                execution_id=execution_id,
                effect_id=effect_id,
                task_epoch=epoch,
                accepted=collected,
                collected=collected is True,
            )
        has_effect = (
            request.plan.effect_id is not None
            if isinstance(request, NavigationStartRequest)
            else request.effect_id is not None
        )
        if has_effect:
            if self._settled_sequence > 0 and sequence <= self._settled_sequence:
                return IpcFailure(v=1, error="retired_scope", execution_id=execution_id)
            frontier = request.settled_through
            if type(frontier) is not int or frontier < 0 or (sequence > 0 and frontier >= sequence):
                return IpcFailure(v=1, error="bad_request")
            self._compact_task_effects(frontier)
        requested_epoch = (
            request.plan.task_epoch
            if isinstance(request, NavigationStartRequest)
            else request.task_epoch
        )
        if type(requested_epoch) is int and any(
            old[0] == "terminal_settled" and old[1] == execution_id and requested_epoch <= old[2]
            for old in self._task_effects.values()
        ):
            return IpcFailure(v=1, error="retired_scope", execution_id=execution_id)
        if isinstance(request, NavigationStartRequest):
            if self._exiting:
                return IpcFailure(v=1, error="unavailable")
            plan = request.plan
            if sequence < 1:
                return IpcFailure(v=1, error="bad_request")
            if plan.execution_id != execution_id:
                return IpcFailure(v=1, error="bad_request")
            retained = sum(
                not (old[1] == execution_id and old[2] < plan.task_epoch)
                for old in self._task_effects.values()
            )
            if plan.effect_id not in self._task_effects and retained >= 256:
                return IpcFailure(v=1, error="unavailable")
            if plan.effect_id in self._task_effects:
                matched = (
                    self._task_effect_sequences.get(plan.effect_id) == sequence
                    and self._task_plans.get(plan.effect_id) == plan
                    and self._task_effects[plan.effect_id]
                    == (
                        "plan",
                        execution_id,
                        plan.task_epoch,
                    )
                )
                return (
                    NavigationReply(
                        v=1,
                        execution_id=execution_id,
                        task_epoch=plan.task_epoch,
                        effect_id=plan.effect_id,
                        lifecycle_version=2,
                        accepted=matched,
                        map_generation=plan.map_generation,
                    )
                    if matched
                    else NavigationFailure(
                        v=1,
                        execution_id=execution_id,
                        task_epoch=plan.task_epoch,
                        effect_id=plan.effect_id,
                        lifecycle_version=2,
                        accepted=False,
                        map_generation=plan.map_generation,
                    )
                )
            if not await routes.start(plan, wait_for_goal=False):
                return IpcFailure(v=1, error="rejected", execution_id=execution_id)
            for key, old in list(self._task_effects.items()):
                if old[1] == execution_id and old[2] < plan.task_epoch:
                    self._task_effects.pop(key)
                    self._task_effect_sequences.pop(key, None)
                    self._task_plans.pop(key, None)
            self._task_effects[plan.effect_id] = ("plan", execution_id, plan.task_epoch)
            self._task_plans[plan.effect_id] = plan
            self._task_effect_sequences[plan.effect_id] = sequence
            return NavigationReply(
                v=1,
                accepted=True,
                lifecycle_version=2,
                effect_id=plan.effect_id,
                task_epoch=plan.task_epoch,
                execution_id=execution_id,
                map_generation=plan.map_generation,
            )
        effect_id, epoch = request.effect_id, request.task_epoch
        if effect_id is not None:
            if (
                sequence < 1
                or len(self._task_effects) >= 256
                and effect_id not in self._task_effects
            ):
                return IpcFailure(v=1, error="unavailable")
            if (
                not isinstance(effect_id, str)
                or not 1 <= len(effect_id) <= 128
                or type(epoch) is not int
                or epoch < 1
            ):
                return IpcFailure(v=1, error="bad_request")
            effect_kind = (
                "revoke"
                if kind == "navigation.task_cancel"
                else "terminal_release"
                if kind == "navigation.task_terminal"
                else request.effect_kind
            )
            outcome = request.terminal_outcome
            if effect_kind == "terminal_release" and (
                not isinstance(outcome, str) or outcome not in {"succeeded", "canceled", "failed"}
            ):
                return IpcFailure(v=1, error="bad_request")
            if effect_kind is None:
                return IpcFailure(v=1, error="bad_request")
            if effect_kind == "terminal_release" and outcome is None:
                return IpcFailure(v=1, error="bad_request")
            if effect_kind == "terminal_release":
                assert outcome is not None
                identity = (effect_kind, execution_id, epoch, outcome)
            else:
                identity = (effect_kind, execution_id, epoch)
            known = self._task_effects.get(effect_id)
            if known is not None and self._task_effect_sequences.get(effect_id, 0) != sequence:
                return IpcFailure(v=1, error="conflict")
            if known is not None and known != identity:
                return IpcFailure(v=1, error="conflict")
            if effect_kind == "terminal_release":
                if kind == "navigation.task_terminal":
                    self._task_effects[effect_id] = identity
                    self._task_effect_sequences[effect_id] = sequence
                released = None
                if effect_id in self._task_effects:
                    assert outcome is not None
                    released = await routes.release_terminal(
                        execution_id, epoch, effect_id, outcome, dispatch_sequence=sequence
                    )
                return NavigationReply(
                    v=1,
                    lifecycle_version=2,
                    execution_id=execution_id,
                    effect_id=effect_id,
                    task_epoch=epoch,
                    terminal_outcome=outcome,
                    identity_released=released is True,
                    accepted=released,
                )
            if kind == "navigation.task_cancel":
                self._task_effects[effect_id] = identity
                self._task_effect_sequences[effect_id] = sequence
                await routes.cancel(execution_id, task_epoch=epoch)
            retired = (
                routes.output_retired(execution_id, epoch) if effect_kind == "revoke" else False
            )
            return NavigationReply(
                v=1,
                lifecycle_version=2,
                execution_id=execution_id,
                effect_id=effect_id,
                task_epoch=epoch,
                accepted=(retired if effect_kind == "revoke" else True)
                if effect_id in self._task_effects
                else None,
                sources_fenced_through_epoch=epoch if retired else None,
                controller_output_exited=retired,
            )
        if kind in {"navigation.task_terminal", "navigation.task_cancel"}:
            return IpcFailure(v=1, error="bad_request")
        progress = routes.status(execution_id)
        return NavigationReply(v=1, execution_id=execution_id, progress=progress)

    def _send(self, request: SafetyRequest) -> ManualReply | IpcFailure:
        try:
            envelope = validate_envelope(request.envelope.encode(), self._robot_id)
        except ValueError:
            return IpcFailure(v=1, error="bad_request")
        if envelope.type != _ENVELOPE_KINDS[request.type] or not isinstance(
            envelope, SimpleEnvelope
        ):
            return IpcFailure(v=1, error="bad_request")
        result = self._submit(envelope, request.received_at)
        if not result.accepted:
            assert result.error is not None
            return IpcFailure(v=1, accepted=False, error=result.error.value)
        return ManualReply(v=1, accepted=True)


@asynccontextmanager
async def _launch_endpoint(path: Path) -> AsyncIterator[str | None]:
    """Only this launch/run may reclaim its own definitely refused stale socket.

    The existing helper's direct real adapter never sets this context and keeps
    its PID/peer credential ownership unchanged. Hold the endpoint lock through
    bind, recording and server close, including during recovered startup.
    """
    owner = os.environ.get("SENIOR_LAUNCH_SOCKET_OWNER")
    if owner is None:
        yield None
        return
    if re.fullmatch(r"[0-9a-f]{32}", owner) is None:
        raise ValueError("invalid launch endpoint ownership context")
    from vehicle_core.ipc import _prepare_socket

    descriptor = os.open(
        path.with_suffix(".launch.lock"),
        os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
        0o600,
    )
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o077:
            raise ValueError("foreign launch endpoint lock")
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if os.environ.get("SENIOR_LAUNCH_RECOVERED") == "1":
            await _prepare_socket(path, expected_run_id=owner)
        yield owner
    finally:
        os.close(descriptor)


def main() -> None:
    import rclpy
    from senior_mapping.ros_runtime import RosMappingBackend
    from senior_motion_control.command_node import CommandNode
    from senior_sensor_ingress.ros_lifecycle import MotionExecutor, run

    from vehicle_core.ipc import IpcServer

    def spin(node: CommandNode, executor: MotionExecutor, should_stop: Callable[[], bool]) -> None:
        mapping_backend: RosMappingBackend
        robot_id = str(node.get_parameter("robot_id").value)
        path = Path(os.environ[SOCKET_ENV])
        node.declare_parameter("ipc_replace_existing_socket", True)
        node.declare_parameter("hardware_navigation_reference", "")
        hardware_reference = str(node.get_parameter("hardware_navigation_reference").value)
        fallback_reference = None
        if hardware_reference:
            from senior_localization.hardware_reference import HardwareReference

            fallback_reference = HardwareReference(node, Path(hardware_reference))
        from senior_localization.live_mapping_reference import LiveMappingReference

        reference = LiveMappingReference(node, fallback_reference)
        node.declare_parameter("hardware_motion_profile", "")
        motion_profile = str(node.get_parameter("hardware_motion_profile").value)
        observations = None
        if motion_profile and node.get_parameter("native_writer_receipts").value:
            from senior_motion_control.hardware_profile import load_hardware_profile

            from senior_robot.local_observations import bind_local_observations

            hardware = load_hardware_profile(Path(motion_profile))
            observations = bind_local_observations(
                node,
                wheel_topic=hardware.wheel_topic,
                wheel_writer=hardware.wheel_publisher,
                wheel_namespace=hardware.source_namespace,
            )
        exiting = False

        def state() -> StateReply:
            current = routes.current if routes is not None else None
            manual = node.manual_view()
            manual_active = manual is not None and manual.state == "active"
            result = reference.state(
                "manual" if manual_active else "idle",
                current.status if current is not None else "idle",
                navigation_ready=navigation_ready is not None and navigation_ready(),
            )
            result.task_evidence_ready = node.task_motion_allowed(continuing=True)
            result.runtime_observation = node.runtime_observation()
            result.motion_runtime = node.motion_runtime()
            result.motion_runtime_version = 1
            result.manual_authority = manual
            result.manual_driving = manual_active
            result.navigation_block_reason = (
                None if result.navigation_ready else previous_failure or "navigation unavailable"
            )
            if current is not None and current.map_generation == result.map_generation:
                result.route_progress = current
            return result

        def request_exit() -> None:
            nonlocal exiting
            node.shutdown_motion()
            exiting = True

        routes: RouteService | None = None
        controller = None
        navigation_ready: Callable[[], bool] | None = None
        previous_failure: str | None = None
        previous_route_failure = None
        node.declare_parameter("navigation_controller_params", "")
        nav_params = str(node.get_parameter("navigation_controller_params").value)
        from senior_navigation.parameters import read_navigation_contract, request_live_handoff

        contract = (
            read_navigation_contract(Path(nav_params))
            if nav_params and Path(nav_params).is_file()
            else None
        )
        node.declare_parameter("navigation_odometry_topic", "/wheel/odom")
        if reference is not None and nav_params and Path(nav_params).is_file():
            from senior_navigation.dedicated_controller import DedicatedController
            from senior_navigation.navigation_adapter import (
                create_nav2_adapter,
            )

            controller = DedicatedController(
                node,
                Path(nav_params),
                odometry_topic=str(node.get_parameter("navigation_odometry_topic").value),
                permit_changed=lambda permit: mapping_backend._navigation.rotate_local_permit(
                    permit
                ),
            )

            def qualified(ref: MapRef, generation: str | None, *, continuing: bool = True) -> bool:
                nonlocal previous_failure, previous_route_failure
                failure = None
                if exiting:
                    failure = "adapter exiting"
                elif (
                    reference is None
                    or generation is None
                    or not reference.qualified(ref, generation)
                ):
                    failure = "map or localization generation changed"
                elif not controller.available():
                    failure = "planner state unavailable"
                elif not node.task_motion_allowed(continuing=continuing):
                    failure = (
                        f"safety status unavailable ({reference.safety_reason} "
                        f"{reference.safety_ages})"
                    )
                elif not node.navigation_qualified():
                    failure = "local motion authority unavailable"
                if continuing:
                    if failure != previous_route_failure:
                        current = routes.current if routes is not None else None
                        if (
                            failure is not None
                            and current is not None
                            and current.status == "running"
                        ):
                            node.get_logger().warning(f"Route qualification lost: {failure}")
                        previous_route_failure = failure
                else:
                    previous_failure = failure
                return failure is None

            def can_navigate() -> bool:
                nonlocal previous_failure
                grid = reference.grid() if reference is not None else None
                if grid is None:
                    previous_failure = "map or localization unavailable"
                    return False
                return qualified(grid.map_ref, reference.map_generation, continuing=False)

            navigation_ready = can_navigate

            def bind_navigation(execution_id: str, topic: str, guard: Callable[[], bool]) -> bool:
                assert routes is not None
                current = routes.current
                epoch = 0 if current is None else current.task_epoch
                assert epoch is not None
                return node.bind_navigation_source(
                    execution_id,
                    topic,
                    qualified=guard,
                    task_epoch=epoch,
                )

            routes = RouteService(
                create_nav2_adapter(node),
                qualified=qualified,
                prepare=controller.open,
                bind_source=bind_navigation,
                clear_source=node.clear_navigation_source,
                complete_source=node.complete_navigation_source,
                source_active=node.navigation_source_matches,
                source_retired=node.navigation_source_retired,
                retire_source=node.retire_navigation_source,
                release_identity=node.request_terminal_release,
                collect_identity=node.collect_terminal,
                query_collection=node.query_terminal_collection,
            )

        def mapping_stopped() -> bool:
            current = node.motion_runtime()
            route = routes.current if routes is not None else None
            return (
                current is not None
                and current.stationary is True
                and current.mode not in {"task", "braking"}
                and (route is None or route.status in {"succeeded", "failed", "canceled"})
            )

        preparing_live = False

        async def prepare_live() -> None:
            nonlocal preparing_live
            if contract is None:
                raise RuntimeError("live navigation handoff incomplete: no startup contract")
            if contract["mode"] == "live":
                return
            if not contract.get("handoff_socket"):
                raise RuntimeError(
                    "live navigation handoff incomplete: "
                    "external static localization owner has no control handle"
                )
            preparing_live = True
            try:
                if controller is not None:
                    await controller.close()
                await request_live_handoff(contract)
                assert mapping_backend._navigation.contract is not None
                mapping_backend._navigation.contract.update(contract)
            finally:
                preparing_live = False

        mapping_backend = RosMappingBackend(
            node,
            stopped=mapping_stopped,
            reference=reference,
            contract=contract,
            prepare_live=prepare_live,
        )

        async def service_probe(module: str) -> bool | None:
            targets = {
                "motion_stack": "/safety_gate",
                "chassis_driver": "/wheeltec_robot",
                "lidar_driver": "/x10/lslidar_driver_node",
                "camera_capture": "/camera/camera",
                "camera_jpeg": "/republish_color_compressed",
                "camera_depth_compressed": "/republish_depth_compressed",
            }
            target = targets.get(module)
            if target is None:
                return None
            # Missing or ambiguous discovery is not evidence of an unresponsive SDK.
            names = [
                ns.rstrip("/") + "/" + name for name, ns in node.get_node_names_and_namespaces()
            ]
            if names.count(target) != 1:
                return None
            if module == "motion_stack":
                service_type = importlib.import_module("std_srvs.srv").Trigger
                service_name = target + "/liveness"
                request = service_type.Request()
            else:
                service_type = importlib.import_module("rcl_interfaces.srv").GetParameters
                service_name = target + "/get_parameters"
                request = service_type.Request(names=[])
            client = node.create_client(service_type, service_name)
            future = None
            try:
                if not client.service_is_ready():
                    return None
                future = client.call_async(request)
                while not future.done():
                    await asyncio.sleep(0.005)
                reply = future.result()
                return reply is not None and (module != "motion_stack" or reply.success is True)
            finally:
                if future is not None and not future.done():
                    future.cancel()
                node.destroy_client(client)

        core = AdapterCore(
            robot_id=robot_id,
            mapping=mapping_backend,
            submit=node.submit,
            disconnect=node.disconnect,
            request_exit=request_exit,
            workspace_map=WorkspaceMap(reference.grid, lambda: reference.map_generation),
            state_provider=state,
            state_preview=reference.resize_preview,
            local_observations=observations.current if observations is not None else None,
            pose_provider=reference.pose_reply if reference is not None else None,
            routes=routes,
            navigation_ready=navigation_ready,
            manual=node.manual,
            service_probe=service_probe,
            ros_domain=node.context.get_domain_id(),
        )

        async def serve() -> None:
            server = IpcServer(
                path,
                typed_handler=core.handle,
                replace_existing=node.get_parameter("ipc_replace_existing_socket").value,
            )
            started = False
            warmer = None
            ownership = AsyncExitStack()

            async def warm_controller() -> None:
                assert controller is not None

                def diagnose(phase: str, pose_available: bool | None) -> None:
                    try:
                        diagnostic = dict(
                            phase=phase,
                            steady_ns=time.monotonic_ns(),
                            reference_mode=(
                                "live" if getattr(reference, "enabled", False) else "static"
                            ),
                            preparing_live=preparing_live,
                            pose_available_at_entry=pose_available,
                            controller_available=controller.available(),
                            controller_owned=len(controller._owned),
                            controller_closing=controller._closing,
                        )
                        node.get_logger().info("warmer_diagnostic " + json.dumps(diagnostic))
                    except Exception:
                        # Only new observations are optional; never skip warm or
                        # retry a failing diagnostic through the same logger.
                        pass

                while not exiting:
                    try:
                        pose_available = (
                            reference.pose() is not None
                            if not preparing_live and reference is not None
                            else None
                        )
                        diagnose("pose_check", pose_available)
                        if pose_available:
                            diagnose("warm_begin", pose_available)
                            await controller.warm()
                            diagnose("warm_return", pose_available)
                    except (RuntimeError, OSError) as exc:
                        node.get_logger().warning(f"Scoped Nav2 warm-up failed: {exc}")
                    await asyncio.sleep(2)

            try:
                owner = await ownership.enter_async_context(_launch_endpoint(path))
                if owner is not None and node.get_parameter("ipc_replace_existing_socket").value:
                    raise ValueError("launch endpoint requires replace_existing=false")
                await server.start()
                started = True
                if owner is not None:
                    from vehicle_core.ipc import _record

                    _record(path, run_id=owner)
                executor.add_node(node)
                if controller is not None:
                    warmer = asyncio.create_task(warm_controller())
                from vehicle_core.recovery_transport import SERVICE_RUN, RecoveryProviderClient

                progress = (
                    RecoveryProviderClient("adapter") if os.environ.get(SERVICE_RUN) else None
                )
                if progress is not None:
                    progress.epoch = int(os.environ["SENIOR_RECOVERY_GROUP_EPOCH"])
                    ownership.callback(progress.close)
                progress_sequence = 0
                reported_at = float("-inf")
                yielded_at = time.monotonic()
                last_stall_log = float("-inf")
                while rclpy.ok() and not exiting and not should_stop():
                    resumed_at = time.monotonic()
                    cpu_at = time.thread_time()
                    _spin_ready_callbacks(executor)
                    finished_at = time.monotonic()
                    callback_wall = finished_at - resumed_at
                    callback_cpu = time.thread_time() - cpu_at
                    resume_delay = resumed_at - yielded_at
                    if (
                        max(callback_wall, resume_delay) > 0.05
                        and finished_at - last_stall_log >= 1.0
                    ):
                        last_stall_log = finished_at
                        node.get_logger().warning(
                            "adapter_loop_stall "
                            f"callback_wall={callback_wall:.6f} "
                            f"callback_cpu={callback_cpu:.6f} "
                            f"resume_delay={resume_delay:.6f}"
                        )
                    if progress is not None and finished_at - reported_at >= 0.2:
                        progress_sequence += 1
                        progress.submit(
                            "progress", reported_at=finished_at, sequence=progress_sequence
                        )
                        reported_at = finished_at
                    yielded_at = finished_at
                    await asyncio.sleep(0.005)
                if routes is not None and routes.current is not None:
                    cancellation = asyncio.create_task(routes.cancel(routes.current.execution_id))
                    deadline = asyncio.get_running_loop().time() + 3.0
                    while not cancellation.done() and asyncio.get_running_loop().time() < deadline:
                        if rclpy.ok():
                            _spin_ready_callbacks(executor)
                        await asyncio.sleep(0.01)
                    cancellation.cancel()
                    await asyncio.gather(cancellation, return_exceptions=True)
            finally:
                if warmer is not None:
                    warmer.cancel()
                    await asyncio.gather(warmer, return_exceptions=True)
                try:
                    try:
                        await mapping_backend.close()
                    finally:
                        if controller is not None:
                            await controller.close()
                except BaseException as exc:
                    # A zero process exit is the launch owner's settlement proof.
                    # Do not let the ROS CLI wrapper swallow an interrupted cleanup.
                    raise RuntimeError("navigation consumer cleanup incomplete") from exc
                try:
                    if started:
                        await server.close()
                finally:
                    try:
                        await ownership.aclose()
                    finally:
                        # End any active lease before node destruction.
                        core.release()

        asyncio.run(serve())

    # //Compatible: use the same Humble signal lifecycle as the synchronous CLIs.
    run(
        lambda: CommandNode(),
        cli=True,
        spin=spin,
        executor_factory=MotionExecutor,
    )
