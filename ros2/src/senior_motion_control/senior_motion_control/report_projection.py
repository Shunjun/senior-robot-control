"""Pure projections used by the real motion report producers."""

import math
from typing import Literal

from pydantic import TypeAdapter
from senior_contracts.base import StrictModel
from senior_contracts.json_types import JsonObject

from vehicle_core.motion_state import MotionMode, MotionState
from vehicle_core.runtime_state import BodyAverageState, BodyReferenceState, MotionRuntimeState

RuntimeMode = Literal[
    "idle",
    "manual",
    "task",
    "braking",
    "obstacle_hold",
    "feedback_stop",
    "execution_fault",
    "estop",
]
RuntimeAction = Literal["acquire", "estop_reset", "fault_recover", "replan_task", "resume_task"]
_JSON_OBJECT = TypeAdapter(JsonObject)
_TEXT = TypeAdapter(str)
_RUNTIME_ACTIONS = TypeAdapter(list[RuntimeAction])

_MODES: dict[MotionMode, RuntimeMode] = {
    MotionMode.IDLE: "idle",
    MotionMode.MANUAL: "manual",
    MotionMode.TASK: "task",
    MotionMode.BRAKING: "braking",
    MotionMode.OBSTACLE_HOLD: "obstacle_hold",
    MotionMode.FEEDBACK_STOP: "feedback_stop",
    MotionMode.EXECUTION_FAULT: "execution_fault",
    MotionMode.ESTOP: "estop",
}


class StatusReport(StrictModel):
    body: str
    reason: str
    # Counters, trace fields and timing names are the existing dynamic diagnostic extension.
    values: JsonObject


def reference_body(
    value: object, *, computed_steady: float, valid_until_steady: float
) -> BodyReferenceState | None:
    """Decode the existing input-reference JSON at the report adapter boundary."""
    if value is None:
        return None
    reference = _JSON_OBJECT.validate_python(value)
    average = reference.get("average")
    if average is None or average == {}:
        return None
    if isinstance(average, dict) and any(
        component is None or isinstance(component, (int, float)) and not math.isfinite(component)
        for component in average.values()
    ):
        return None
    return BodyReferenceState(
        average=BodyAverageState.model_validate(average),
        source=_TEXT.validate_python(reference["mode"]),
        computed_steady=computed_steady,
        valid_until_steady=valid_until_steady,
    )


def runtime_report(
    *,
    robot_id: str,
    boot_id: str,
    sequence: int,
    now: float,
    state: MotionState,
    reason: str,
    stationary: bool,
    healthy: bool,
    output_generation: int,
    body: BodyReferenceState | None,
    wheel_linear_mps: float | None,
) -> MotionRuntimeState:
    # The original state owner exposes action strings; parse this enum at its display adapter.
    actions = _RUNTIME_ACTIONS.validate_python(list(state.allowed_actions))
    if (
        state.task_id == boot_id
        and state.mode not in {MotionMode.ESTOP, MotionMode.EXECUTION_FAULT}
        and "acquire" not in actions
    ):
        actions.append("acquire")
    return MotionRuntimeState(
        schema_version=1,
        robot_id=robot_id,
        boot_id=boot_id,
        sequence=sequence,
        sampled_steady=now,
        mode=_MODES[state.mode],
        reason=reason,
        stationary=stationary,
        healthy=healthy,
        evidence_stamp_steady=None,
        evidence_deadline_steady=None,
        estop_revision=state.estop_revision,
        fault_revision=state.fault_revision,
        confirmed_estop_status="software_latched" if state.mode is MotionMode.ESTOP else "clear",
        allowed_actions=actions,
        task_id=state.task_id,
        output_generation=output_generation,
        body_reference=body,
        wheel_linear_mps=wheel_linear_mps,
    )
