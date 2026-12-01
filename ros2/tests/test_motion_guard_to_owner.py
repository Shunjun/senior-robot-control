"""Native C++ sender -> actual gate decoder/fence -> actual local braking owner.

ROS I/O is replaced, not the command handler. Linux RMW/guard build is separate.
"""

import ast
import importlib.util
import socket
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace as N

from control_process_test_support import capture_inputs, read_inputs
from senior_motion_control.arbiter import FinalCommandFence
from senior_motion_control.final_command_frame import CommandFrame
from senior_motion_estimation.motion_observation_adapter import (
    NativeObservations,
    strict_reference_json,
)
from test_motion_core_chain import feed
from test_motion_core_handoff import Publisher, core  # noqa: F401

from vehicle_core.values import Velocity

ROOT = Path(__file__).resolve().parents[2]


def test_real_native_frame_crosses_gate_fence_before_retirement_ack(core, monkeypatch):  # noqa: F811
    spec = importlib.util.spec_from_file_location(
        "native_test", ROOT / "ros2/src/senior_motion_control/test/test_final_command_frame.py"
    )
    native = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(native)
    native.NativeRoundtrip.setUpClass()
    tree = ast.parse(
        (ROOT / "ros2/src/senior_motion_control/senior_motion_control/safety_node.py").read_text()
    )
    source = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "SafetyGate")
    methods = [
        n
        for n in source.body
        if isinstance(n, ast.FunctionDef)
        and n.name in {"_poll_command_guard", "_on_command", "_replace_drive_feedback"}
    ]
    module = ast.Module(
        body=[ast.ClassDef(name="Gate", bases=[], keywords=[], body=methods, decorator_list=[])],
        type_ignores=[],
    )
    scope = {
        "time": time,
        "CommandFrame": CommandFrame,
        "Velocity": Velocity,
        "DriveFeedbackMessage": lambda: N(),
    }
    exec(compile(ast.fix_missing_locations(module), "<actual safety gate handlers>", "exec"), scope)
    g = scope["Gate"]()
    g._final_fence = FinalCommandFence()
    g._motion_core = core
    g.get_parameter = core.node.get_parameter
    g._drive_feedback_publisher = Publisher()
    g._guard_process = None
    parent, child = socket.socketpair(
        socket.AF_UNIX, socket.SOCK_SEQPACKET if sys.platform == "linux" else socket.SOCK_DGRAM
    )
    parent.setblocking(False)
    g._guard_socket = parent
    monkeypatch.setattr("senior_motion_control.motion_core_output.time.monotonic", lambda: 10.3)
    core._output = Velocity(0.4, 0)
    try:
        event_counts = []
        for _ in range(2):
            subprocess.run(
                [str(native.NativeRoundtrip.binary), str(child.fileno()), "navrelease"],
                pass_fds=(child.fileno(),),
                timeout=3,
                check=True,
            )
            g._poll_command_guard()
            event_counts.append(core.event_sequence)
        assert len(g._drive_feedback_publisher.messages) == 2  # idempotent re-ACK
        ack = g._drive_feedback_publisher.messages[-1]
        assert (ack.session_id, ack.request_id, ack.sequence, ack.status) == (
            "execution",
            "token",
            5,
            "retired",
        )
        assert core._output == Velocity(0, 0) and core.node.emitted == []
        assert core.target.source == "idle"
        assert core.target.source_id == core.boot
        assert event_counts[0] == event_counts[1]  # source close applied only once
        # The same production handler also consumes a real encoded intent. This
        # follows a new generation's neutral manual barrier, not navigation
        # resuming by itself.
        from senior_motion_control.state_machine import RecoveryObservation

        for i in range(5):
            core.machine.observe(
                RecoveryObservation("body", i, 9.5 + i * 0.125, 10.6, True, True), 10.3
            )
        # Recovery observations alone are not current body feedback. The newer
        # handoff admission also consumes the real T3 reference path.
        observations = NativeObservations(
            core.profile.admission(), core.profile.temporal(), core.profile.fusion()
        )
        for i in range(33):
            feed(observations, 9.5 + i * 0.025)
        core.node.get_publishers_info_by_topic = lambda _: [
            N(node_name="motion_fusion", node_namespace="/", endpoint_gid=b"fusion")
        ]
        capture_inputs(core, N(data=strict_reference_json(observations.snapshot(10.3, 10.3))))
        assert read_inputs(core, 10.3)[1] is not None
        for mode in ("manual_release", "manual_intent"):
            subprocess.run(
                [str(native.NativeRoundtrip.binary), str(child.fileno()), mode],
                pass_fds=(child.fileno(),),
                timeout=3,
                check=True,
            )
            g._poll_command_guard()
        assert core.target.source == "manual"
        assert core.target.source_id == "authority:42"
        assert core.target.deadline_steady == 10.55
        assert core.target.velocity == Velocity(0.4, 0.2)
        revisions = []
        for mode in ("press1", "press1", "press2", "echo", "echo"):
            subprocess.run(
                [str(native.NativeRoundtrip.binary), str(child.fileno()), mode],
                pass_fds=(child.fileno(),),
                timeout=3,
                check=True,
            )
            g._poll_command_guard()
            revisions.append(core.machine.state.estop_revision)
        assert revisions == [1, 1, 2, 2, 2]

    finally:
        parent.close()
        child.close()
        native.NativeRoundtrip.tearDownClass()
