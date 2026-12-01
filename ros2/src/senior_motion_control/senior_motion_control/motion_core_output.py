"""Production motion composition and control tick scheduling."""

from __future__ import annotations

import os
import time
from contextlib import ExitStack
from typing import TYPE_CHECKING

from senior_contracts.json_types import JsonObject
from senior_perception.learning_client import LearningClient
from senior_perception.learning_record import LearningGeometry, LearningRecord, Phase
from senior_perception.learning_wire import BeginAttempt
from senior_perception.raw_safety_observation import RawSafetyObservation
from senior_perception.self_filter import FilteredObservation
from senior_perception.self_learning import SelfReturnModel
from senior_perception.startup_learning import StartupLearning

from senior_motion_control.contracts import MotionEventKind as K
from senior_motion_control.contracts import MotionTarget
from senior_motion_control.final_command_frame import CommandFrame, FramePayload
from senior_motion_control.hardware_profile import HardwareMotionProfile
from senior_motion_control.state_machine import MotionStateMachine
from vehicle_core.diagnostics import RuntimeDiagnostics
from vehicle_core.sensor_policy import Age

if TYPE_CHECKING:
    from senior_motion_control.diagnostic_pump import DiagnosticPump
    from senior_motion_control.runtime_reports import RuntimeReports
    from senior_motion_control.safety_node import SafetyGate
from uuid import uuid4

from senior_motion_estimation.motion_sensor_runtime import MotionSensorRuntime
from senior_perception.collision import CollisionPrediction
from senior_perception.learning_runtime import (
    LearningControlInput,
    LearningMotionRequest,
    LearningPorts,
    LearningRuntime,
)
from senior_perception.scan_access import (
    ScanCacheEntry,
    ScanIdentity,
    SensorAccess,
    SensorAccessPorts,
)

from senior_motion_control.report_projection import StatusReport
from senior_motion_control.vehicle_arbitration import ArbitrationPorts, CommandArbitration
from senior_motion_control.vehicle_capabilities import VehicleCapabilities
from senior_motion_control.vehicle_diagnostics import (
    ClearanceFact,
    CoreDiagnostics,
    TickBounds,
    TickFacts,
)
from senior_motion_control.vehicle_speed import SpeedCalculation
from vehicle_core.diagnostics import configure_diagnostics
from vehicle_core.motion_state import MotionMode
from vehicle_core.values import Velocity

_OUTPUT_BUDGET_S = 0.25


class MotionCoreOutput:
    diagnostics: RuntimeDiagnostics
    _last_tick: float | None

    def __init__(self, node: SafetyGate, profile: HardwareMotionProfile) -> None:
        self.capabilities = VehicleCapabilities()
        self.collision = CollisionPrediction(profile)
        self.speed = SpeedCalculation(profile)
        self.sensor_access = SensorAccess(
            SensorAccessPorts(
                get_body_frame=lambda: self.node._body,
                get_dimensions=lambda: (self.profile.length, self.profile.width),
            )
        )
        self.diagnostics_owner = CoreDiagnostics(self)
        self._resources = ExitStack()
        try:
            self.node, self.profile = node, profile
            self.diagnostics = configure_diagnostics(profile.diagnostics)
            self.sensors = MotionSensorRuntime(profile, self.diagnostics)
            self.boot = uuid4().hex
            self.sequence = 0
            self.arbitration = CommandArbitration(
                ArbitrationPorts(
                    boot=self.boot,
                    closed=lambda: self._closed,
                    recovery_pending=lambda: self._recovery_pending,
                    finish_recovery=self._finish_recovery,
                    trace_target=self._trace_target,
                    interrupt_learning=self._interrupt_learning,
                    learning_started=lambda: self.learning.startup.motion_started,
                    stop_output=self._stop_output,
                )
            )
            self.arbitration.event_sequence = self.arbitration.output_generation = 0
            self.arbitration.initialize()
            self._closed = False
            self._launch_recovered = os.environ.get("SENIOR_LAUNCH_RECOVERED") == "1"
            self._recovery_pending = self._launch_recovered
            self._last_tick = None
            self._output = Velocity(0, 0)
            self.learning = LearningRuntime(
                LearningPorts(
                    get_profile=lambda: self.profile,
                    get_body_frame=lambda: self.node._body,
                    scans=lambda: tuple(self.node._scans),
                    scan_generation=lambda: getattr(self.node, "_scan_generation", None),
                    wheel_linear=lambda now: self.sensors.wheel_linear(now),
                    stationary=lambda now: self.sensors.stationary(now),
                    command_topology_ready=lambda: self.node._command_topology_ready(),
                    trace=lambda mark: self._trace_mark(mark),
                    register_close=self._resources.callback,
                    scan_access=self.sensor_access,
                )
            )
            self.diagnostics_owner.initialize()
            self.learning.initialize(self._learning_control_input())
        except BaseException:
            self._resources.close()
            raise

    def _finish_recovery(self) -> None:
        self._recovery_pending = False

    def _stop_output(self) -> None:
        self._output = Velocity(0, 0)

    def _event(self, kind: K, now: float, source: str = "", revision: int = 0) -> None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.arbitration._event(kind, now, source, revision)

    def command(self, msg: CommandFrame) -> bool:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.arbitration.command(msg)

    def _apply_close(self, msg: CommandFrame, reason: str, now: float) -> bool:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.arbitration._apply_close(msg, reason, now)

    @staticmethod
    def _task_retirement_key(msg: CommandFrame) -> tuple[str, str, int, str]:
        return CommandArbitration._task_retirement_key(msg)

    def _remember_task_retirement(self, msg: CommandFrame) -> None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.arbitration._remember_task_retirement(msg)

    def retirement_epoch(self, msg: CommandFrame) -> int | None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.arbitration.retirement_epoch(msg)

    def collect_terminal(self, msg: CommandFrame) -> bool:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.arbitration.collect_terminal(msg)

    def release_terminal(self, msg: CommandFrame) -> bool:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.arbitration.release_terminal(msg)

    def _learning_control_input(self) -> LearningControlInput:
        return LearningControlInput(
            output_boot_id=self.boot,
            input_boot_id=self.arbitration._input_boot,
            generation=self.arbitration.output_generation,
            mode=self.arbitration.machine.state.mode,
            task_id=self.arbitration.machine.state.task_id,
            target_source=self.arbitration.target.source,
            target_velocity=self.arbitration.target.velocity,
            launch_recovered=self._launch_recovered,
            recovery_pending=self._recovery_pending,
            sequence=self.sequence,
        )

    def _apply_learning_request(self, request: LearningMotionRequest | None, now: float) -> None:
        if self.arbitration.apply_learning_request(request, now) and request is not None:
            self.learning.applied(request)

    def _interrupt_learning(self, reason: str, now: float) -> None:
        request = self.learning._interrupt_learning(reason, now, self._learning_control_input())
        self._apply_learning_request(request, now)

    def _learning_observation(self, now: float) -> FilteredObservation | None:
        return self.learning._learning_observation(now, self._learning_control_input())

    def _remember_learning_failure(self, now: float, error: Exception | None = None) -> None:
        return self.learning._remember_learning_failure(now, self._learning_control_input(), error)

    def _scan_key(self, raw: RawSafetyObservation) -> ScanIdentity | None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.sensor_access._scan_key(raw)

    def _filtered_scan(
        self, raw: RawSafetyObservation, *, avoidance: bool = False
    ) -> FilteredObservation:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.learning._filtered_scan(raw, avoidance=avoidance)

    def _startup_target(self, now: float, observation: FilteredObservation | None) -> None:
        request = self.learning._startup_target(now, observation, self._learning_control_input())
        self._apply_learning_request(request, now)

    def revoke(self, reason: str, *, now: float | None = None) -> None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.arbitration.revoke(reason, now=now)

    def _trace_mark(self, stage: str) -> None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.diagnostics_owner._trace_mark(stage)

    def _trace_target(self, event: str, msg: CommandFrame, now: float) -> None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.diagnostics_owner._trace_target(event, msg, now)

    def _trace_tick(
        self,
        now: float,
        bounds: TickBounds,
        candidate: Velocity,
        output: Velocity,
        reason: str,
        facts: TickFacts,
    ) -> None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        return self.diagnostics_owner._trace_tick(now, bounds, candidate, output, reason, facts)

    def tick(self) -> None:
        now = time.monotonic()
        self.sequence += 1
        self._trace_mark("tick_entry")
        trace = getattr(self.node, "_output_transport", None)
        tracing = trace is not None and trace.trace_active()
        facts = (
            TickFacts(
                previous=(self._output.vx, self._output.wz),
                state=self.arbitration.machine.state.mode.value,
                target_expired=False,
            )
            if tracing
            else None
        )
        dt = 0.0 if self._last_tick is None else max(0.0, min(now - self._last_tick, 0.1))
        self._last_tick = now
        deadline = self.arbitration.target.deadline_steady
        if deadline is not None and now >= deadline:
            if facts is not None:
                facts["target_expired"] = True
                facts["expired_source"] = self.arbitration.target.source_id
                facts["expired_deadline"] = deadline
            self.revoke("expiry", now=now)
        try:
            filtered = self._learning_observation(now)
        except (ValueError, TypeError, KeyError) as exc:
            # Learning cannot withdraw manual/navigation or suppress raw scan handling.
            self._remember_learning_failure(now, exc)
            self.learning.startup.hold_motion("learning_scan_unavailable")
            filtered = None
        self._trace_mark("learning_end")
        self._startup_target(now, filtered)
        state = self.arbitration.machine.state
        output, reason, scan_deadline = Velocity(0, 0), state.reason, None
        if facts is not None:
            facts["state"] = state.mode.value
            facts["zero_stage"] = (
                "state" if state.mode in {MotionMode.ESTOP, MotionMode.EXECUTION_FAULT} else None
            )
        if state.mode not in {MotionMode.ESTOP, MotionMode.EXECUTION_FAULT}:
            requested = self.arbitration.target.velocity
            if requested != Velocity(0, 0):
                control_filtered = filtered
                if self.node._scans and self.node._scans[-1].predictions:
                    control_filtered = self._filtered_scan(self.node._scans[-1], avoidance=True)
                self._trace_mark("clearance_begin")
                clearance = self.collision.clearance(
                    self.node._scans, now, filtered=control_filtered
                )
                self._trace_mark("clearance_end")
                if facts is not None:
                    facts["clearance"] = (
                        None
                        if clearance is None
                        else ClearanceFact(
                            front=clearance.front, rear=clearance.rear, deadline=clearance.deadline
                        )
                    )
                if clearance is None:
                    if facts is not None:
                        facts["zero_stage"] = "clearance"
                    reason = "scan_temporarily_unavailable"
                else:
                    current = self.sensors.wheel_linear(now)
                    self._trace_mark("limit_begin")
                    output = self.speed.calculate(requested, self._output, current, clearance, dt)
                    self._trace_mark("limit_end")
                    if facts is not None:
                        facts["zero_stage"] = "limit" if output == Velocity(0, 0) else None
                        facts["requested"] = (requested.vx, requested.wz)
                        facts["measured"] = current
                        facts["dt"] = dt
                        facts["limited"] = (output.vx, output.wz)
                    scan_deadline = clearance.deadline
                    reason = "directional_limit" if output != requested else "target"
            else:
                if facts is not None:
                    facts["zero_stage"] = "target_zero"
                reason = (
                    self.learning.startup.reason
                    if self.arbitration.target.source == "startup_learning"
                    else (
                        "standby" if self.arbitration.target.source == "idle" else "stick_stopped"
                    )
                )
        learning_output = self.arbitration.target.source == "startup_learning"
        if facts is not None:
            facts["learning_output"] = learning_output
        if learning_output and output != Velocity(0, 0):
            self._trace_mark("prepare_action_begin")
            permitted = self.learning.startup.prepare_action()
            self._trace_mark("prepare_action_end")
            if facts is not None:
                facts["action_permitted"] = permitted
            if not permitted:
                if facts is not None:
                    facts["zero_stage"] = "prepare_action"
                output, reason = Velocity(0, 0), "learning_action_reservation_pending"
        if (
            learning_output
            and self.learning.startup.deadline is not None
            and time.monotonic() >= self.learning.startup.deadline
        ):
            if facts is not None:
                facts["zero_stage"] = "startup_deadline"
            output, reason = Velocity(0, 0), "learning_action_window_finished"
        self._output = output
        candidate = output
        bounds = (
            TickBounds(
                budget=now + _OUTPUT_BUDGET_S,
                target=self.arbitration.target.deadline_steady,
                scan=scan_deadline,
                startup=self.learning.startup.deadline,
            )
            if tracing
            else None
        )
        # A control-process stall stops the native owner even if a source TTL is longer.
        output_deadline = min(
            now + _OUTPUT_BUDGET_S,
            self.arbitration.target.deadline_steady or now + _OUTPUT_BUDGET_S,
            scan_deadline or now + _OUTPUT_BUDGET_S,
            self.learning.startup.deadline
            if learning_output and self.learning.startup.deadline is not None
            else now + _OUTPUT_BUDGET_S,
        )
        if learning_output and output != Velocity(0, 0) and time.monotonic() >= output_deadline:
            output = self._output = Velocity(0, 0)
            if facts is not None:
                facts["zero_stage"] = "pre_submit_deadline"
            reason = "learning_output_expired"
            # Discard this candidate only. The same live owner keeps its grant
            # and original window; the next tick must compute a fresh output.
        self._trace_mark("emit_begin")
        submitted = self.node._emit_motion_core(
            output, reason, output_deadline, computed_steady=now
        )
        self._trace_mark("emit_end")
        if learning_output and output != Velocity(0, 0):
            self.learning.startup.motion_emitted(submitted, deadline=output_deadline)
        else:
            self.learning.startup.output_stopped(submitted)
        learning_summary = self.learning.summary()
        summary: JsonObject = {
            "state": learning_summary["state"],
            "reason": learning_summary["reason"],
            "action_elapsed_s": learning_summary["action_elapsed_s"],
            "action_consumed": learning_summary["action_consumed"],
            "classification": learning_summary["classification"],
            "learned_local_returns": learning_summary["learned_local_returns"],
        }
        self.diagnostics.summary("startup_learning", summary)
        self._trace_mark("runtime_begin")
        self._publish_runtime(now, reason)
        self._trace_mark("runtime_end")
        if facts is not None and bounds is not None:
            self._trace_tick(now, bounds, candidate, output, reason, facts)
        self.diagnostics.duration("control_compute", time.monotonic() - now)

    def _publish_runtime(self, now: float, reason: str) -> None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        self.diagnostics_owner._publish_runtime(now, reason)

    def report_status(self, value: StatusReport) -> None:
        # //Compatible: legacy ROS entry points delegate to the business owner.
        self.diagnostics_owner.report_status(value)

    def close(self) -> None:
        self._closed = True
        self._interrupt_learning("shutdown", time.monotonic())
        self._resources.close()

    @property
    def machine(self) -> MotionStateMachine:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration.machine

    @machine.setter
    def machine(self, value: MotionStateMachine) -> None:
        # //Compatible: historical caller delegates to the single arbitration owner.
        self.arbitration.machine = value

    @property
    def target(self) -> MotionTarget:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration.target

    @target.setter
    def target(self, value: MotionTarget) -> None:
        # //Compatible: historical caller delegates to the single arbitration owner.
        self.arbitration.target = value

    @property
    def event_sequence(self) -> int:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration.event_sequence

    @event_sequence.setter
    def event_sequence(self, value: int) -> None:
        # //Compatible: historical caller delegates to the single arbitration owner.
        self.arbitration.event_sequence = value

    @property
    def output_generation(self) -> int:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration.output_generation

    @output_generation.setter
    def output_generation(self, value: int) -> None:
        # //Compatible: historical caller delegates to the single arbitration owner.
        self.arbitration.output_generation = value

    @property
    def _task_identity(self) -> tuple[str, int] | None:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration._task_identity

    @property
    def _task_retirements(self) -> dict[tuple[str, str, int, str], tuple[int, float, int]]:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration._task_retirements

    @property
    def _terminal_released(self) -> set[tuple[str, str, int, str]]:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration._terminal_released

    @property
    def _input_boot(self) -> str:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration._input_boot

    @_input_boot.setter
    def _input_boot(self, value: str) -> None:
        # //Compatible: historical caller delegates to the single arbitration owner.
        self.arbitration._input_boot = value

    @property
    def _input_floor(self) -> int:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration._input_floor

    @property
    def _barrier_key(self) -> tuple[str, int, int] | None:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration._barrier_key

    @property
    def _barrier_payload(self) -> FramePayload | None:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration._barrier_payload

    @property
    def _barrier_complete(self) -> bool:
        # //Compatible: legacy view; state is owned only by arbitration.
        return self.arbitration._barrier_complete

    @property
    def startup(self) -> StartupLearning:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning.startup

    @property
    def self_returns(self) -> SelfReturnModel | None:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning.self_returns

    @property
    def _learning_client(self) -> LearningClient | None:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._learning_client

    @property
    def _learning_geometry(self) -> LearningGeometry | None:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._learning_geometry

    @property
    def _retired_learning_owner(self) -> bool:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._retired_learning_owner

    @property
    def _old_learning_owner(self) -> LearningRecord | None:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._old_learning_owner

    @property
    def _learning_stage(self) -> str:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._learning_stage

    @property
    def _learning_age(self) -> Age | None:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._learning_age

    @property
    def _learning_record_phase(self) -> Phase | None:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._learning_record_phase

    @property
    def _learning_failure(self) -> str | None:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._learning_failure

    @property
    def _learning_attempt(self) -> str:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._learning_attempt

    @property
    def _manual_learning_request(self) -> BeginAttempt:
        # //Compatible: legacy view; state is owned only by learning.
        return self.learning._manual_learning_request

    @property
    def _scan_result_key(self) -> ScanIdentity | None:
        # //Compatible: legacy view; state is owned only by sensor_access.
        return self.sensor_access._scan_result_key

    @property
    def _scan_results(self) -> list[ScanCacheEntry | None]:
        # //Compatible: legacy view; state is owned only by sensor_access.
        return self.sensor_access._scan_results

    @property
    def _runtime(self) -> RuntimeReports:
        # //Compatible: legacy view; state is owned only by diagnostics_owner.
        return self.diagnostics_owner._runtime

    @property
    def _diagnostic_pump(self) -> DiagnosticPump:
        # //Compatible: legacy view; state is owned only by diagnostics_owner.
        return self.diagnostics_owner._diagnostic_pump
