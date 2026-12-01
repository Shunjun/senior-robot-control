"""Structured control diagnostics and runtime report publication."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, TypedDict

from senior_contracts.json_types import JsonObject
from senior_motion_estimation.reference_messages import ReferenceBrief
from senior_perception.learning_runtime import _capture_fact
from typing_extensions import NotRequired

from senior_motion_control.final_command_frame import CommandFrame
from senior_motion_control.motion_output import TraceCommand
from vehicle_core.runtime_state import BodyAverageState, BodyReferenceState
from vehicle_core.values import Velocity

if TYPE_CHECKING:
    from senior_motion_control.motion_core_output import MotionCoreOutput

from senior_perception.vision.raw_capture import capture_from_message

from senior_motion_control.report_projection import StatusReport, runtime_report
from vehicle_core.sensor_policy import default_policy

_OUTPUT_BUDGET_S = 0.25


class ClearanceFact(TypedDict):
    front: float
    rear: float
    deadline: float


class TickFacts(TypedDict):
    previous: tuple[float, float]
    state: str
    target_expired: bool
    expired_source: NotRequired[str]
    expired_deadline: NotRequired[float]
    zero_stage: NotRequired[str | None]
    clearance: NotRequired[ClearanceFact | None]
    requested: NotRequired[tuple[float, float]]
    measured: NotRequired[float | None]
    dt: NotRequired[float]
    limited: NotRequired[tuple[float, float]]
    learning_output: NotRequired[bool]
    action_permitted: NotRequired[bool]


class TickBounds(TypedDict):
    budget: float
    target: float | None
    scan: float | None
    startup: float | None


def _reference_body(
    reference: ReferenceBrief | None, *, computed_steady: float, valid_until_steady: float
) -> BodyReferenceState | None:
    if reference is None:
        return None
    average = reference["average"]
    vy = average["vy"]
    if vy is None or not all(math.isfinite(value) for value in (average["vx"], vy, average["wz"])):
        return None
    return BodyReferenceState(
        average=BodyAverageState(vx=average["vx"], vy=vy, wz=average["wz"]),
        source=reference["mode"],
        computed_steady=computed_steady,
        valid_until_steady=valid_until_steady,
    )


class CoreDiagnostics:
    """Owns diagnostics state; context supplies runtime ports."""

    def __init__(self, context: MotionCoreOutput) -> None:
        self.context = context

    def _trace_mark(self, stage: str) -> None:
        trace = getattr(self.context.node, "_output_transport", None)
        if trace is not None:
            trace.mark(stage)

    def _trace_target(self, event: str, msg: CommandFrame, now: float) -> None:
        trace = getattr(self.context.node, "_output_transport", None)
        if trace is None or not trace.trace_active():
            return
        try:
            trace.target_fact(
                event,
                boot=self.context.boot,
                core_sequence=self.context.sequence,
                now=now,
                command=TraceCommand(
                    owner_boot_id=msg.owner_boot_id,
                    session_id=msg.session_id,
                    request_id=msg.request_id,
                    generation=msg.generation,
                    connection_epoch=msg.connection_epoch,
                    sequence=msg.sequence,
                    gesture=msg.gesture,
                    source_kind=msg.source_kind,
                    source_id=msg.source_id,
                    source_epoch=msg.source_epoch,
                    received_steady=msg.received_steady,
                    steady_deadline=msg.steady_deadline,
                    close_reason=msg.close_reason,
                    vx=msg.vx,
                    wz=msg.wz,
                ),
            )
        except Exception:
            pass  # Diagnostics never change target admission.

    def _trace_tick(
        self,
        now: float,
        bounds: TickBounds,
        candidate: Velocity,
        output: Velocity,
        reason: str,
        facts: TickFacts,
    ) -> None:
        trace = getattr(self.context.node, "_output_transport", None)
        if trace is None or not trace.trace_active():
            return
        try:
            budget = now + _OUTPUT_BUDGET_S
            effective = dict(
                budget=budget,
                target=bounds["target"] or budget,
                scan=bounds["scan"] or budget,
                startup=bounds["startup"]
                if facts["learning_output"] and bounds["startup"] is not None
                else budget,
            )
            deadline = min(effective.values())
            sampled = trace.trace_clock()
            raw = self.context.node._scans[-1] if self.context.node._scans else None
            selected = None
            if raw is not None:
                try:
                    age = default_policy().age(
                        measured_steady=raw.measurement_steady,
                        received_steady=raw.received,
                        now_steady=now,
                    )
                    age_fact: JsonObject = dict(band=age.band, seconds=age.seconds)
                except ValueError as exc:
                    age_fact = dict(error=type(exc).__name__, message=str(exc)[:128])
                m = raw.message
                selected = dict(
                    capture=_capture_fact(capture_from_message(m.raw_capture)),
                    source=m.source_epoch,
                    sequence=m.sequence,
                    measurement=raw.measurement_steady,
                    receipt=raw.received,
                    age=age_fact,
                    scan_deadline=raw.measurement_steady + default_policy().hard_age_s,
                )
            decision: dict[str, object] = dict(facts)
            clearance = facts.get("clearance")
            if clearance is not None:
                clearance_values: dict[str, float] = {
                    "front": clearance["front"],
                    "rear": clearance["rear"],
                    "deadline": clearance["deadline"],
                }
                # Unobstructed distances may be infinite; encode only their diagnostic copy.
                decision = {
                    **facts,
                    "clearance": {
                        name: value
                        if math.isfinite(value)
                        else ("NaN" if math.isnan(value) else "Inf" if value > 0 else "-Inf")
                        for name, value in clearance_values.items()
                    },
                }
            trace.trace_record(
                "core_tick",
                boot=self.context.boot,
                core_sequence=self.context.sequence,
                computed=now,
                computed_ns=round(now * 1e9),
                transport_sequence=trace.sequence,
                target=dict(
                    source=self.context.arbitration.target.source,
                    id=self.context.arbitration.target.source_id,
                    deadline=self.context.arbitration.target.deadline_steady,
                    vx=self.context.arbitration.target.velocity.vx,
                    wz=self.context.arbitration.target.velocity.wz,
                ),
                last_installed_command=trace._trace_last_target,
                bounds=bounds,
                effective=effective,
                deadline=deadline,
                argmin=[name for name, value in effective.items() if value == deadline],
                report_clock=sampled,
                remaining_ms_at_report={
                    name: value * 1000 - sampled[0] / 1e6 for name, value in effective.items()
                },
                remaining_ms_at_send=None
                if trace._trace_sent_clock is None
                else {
                    name: value * 1000 - trace._trace_sent_clock[0] / 1e6
                    for name, value in effective.items()
                },
                candidate=(candidate.vx, candidate.wz),
                submitted=(output.vx, output.wz),
                reason=reason,
                decision=decision,
                selected=selected,
            )
            trace.trace_record(
                "core_stages",
                boot=self.context.boot,
                core_sequence=self.context.sequence,
                computed_ns=round(now * 1e9),
                marks=tuple(trace._trace_marks),
            )
            if trace._trace_gc:
                trace.trace_record(
                    "gc",
                    boot=self.context.boot,
                    core_sequence=self.context.sequence,
                    events=tuple(trace._trace_gc),
                )
        except Exception as exc:
            trace.trace_record(
                "core_trace_error",
                boot=self.context.boot,
                core_sequence=self.context.sequence,
                error=type(exc).__name__ + ":" + str(exc)[:128],
            )
        finally:
            trace._trace_marks.clear()
            trace._trace_gc.clear()

    def _publish_runtime(self, now: float, reason: str) -> None:
        state = self.context.arbitration.machine.state
        independent = self.context.sensors.independent
        packet = (
            self.context.sensors.input_reference
            if hasattr(self.context.sensors, "input_reference")
            else None
        )
        reference = None if packet is None else packet[0]
        body = (
            None
            if independent is None
            else _reference_body(
                reference,
                computed_steady=independent.stamp_steady,
                valid_until_steady=independent.deadline_steady,
            )
        )
        runtime = runtime_report(
            robot_id=str(self.context.node.get_parameter("robot_id").value),
            boot_id=self.context.boot,
            sequence=self.context.sequence,
            now=now,
            state=state,
            reason=reason,
            stationary=bool(self.context.sensors.stationary(now)),
            healthy=bool(
                self.context.sensors.latest is not None and self.context.sensors.latest.healthy
            ),
            output_generation=self.context.arbitration.output_generation,
            body=body,
            wheel_linear_mps=self.context.sensors.wheel_linear(now),
        )
        self._runtime.publish(runtime)

    def report_status(self, value: StatusReport) -> None:
        if self.context.learning.failure_report is not None:
            value = StatusReport(body=value.body, reason=value.reason, values=dict(value.values))
            value.values["learning_failure"] = self.context.learning.failure_report
        self._runtime.status(value)

    def initialize(self) -> None:
        from senior_motion_control.diagnostic_pump import DiagnosticPump
        from senior_motion_control.runtime_reports import RuntimeReports

        self._runtime: RuntimeReports = RuntimeReports(self.context.node)
        self.context._resources.callback(self._runtime.close)
        diagnostics = self.context.diagnostics
        assert diagnostics is not None  # MotionCoreOutput configures it before initialize.
        self._diagnostic_pump = DiagnosticPump(diagnostics)
        self.context._resources.callback(self._diagnostic_pump.close)
