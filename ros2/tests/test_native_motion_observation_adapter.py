"""Native adapter tests: no ROS process or motion stimulus."""

from types import SimpleNamespace as N

from control_process_test_support import generic_motion_profile
from senior_motion_estimation.motion_observation_adapter import (
    NativeObservations,
    strict_reference_json,
)
from senior_motion_estimation.observations import Source
from sensor_time_test_support import sample_time


def adapter():
    p = generic_motion_profile()
    return NativeObservations(p.admission(), p.temporal(), p.fusion())


def test_actual_runtime_report_producer_emits_named_runtime_and_diagnostic_values():
    from senior_motion_control.report_projection import StatusReport
    from senior_motion_control.vehicle_diagnostics import CoreDiagnostics

    from vehicle_core.motion_state import MotionMode, MotionState
    from vehicle_core.runtime_state import MotionRuntimeState

    reports = []
    statuses = []
    state = MotionState(MotionMode.IDLE, "clear", "owner-boot", 2, 3, True, ())
    context = N(
        boot="owner-boot",
        sequence=7,
        arbitration=N(machine=N(state=state), output_generation=4),
        sensors=N(
            independent=None,
            latest=N(healthy=True),
            stationary=lambda _: True,
            wheel_linear=lambda _: 0.0,
        ),
        node=N(get_parameter=lambda _: N(value="robot")),
        learning=N(failure_report="original-learning-reason"),
    )
    producer = CoreDiagnostics(context)
    producer._runtime = N(
        publish=reports.append,
        status=statuses.append,
    )
    producer._publish_runtime(10.0, "clear")
    assert len(reports) == 1 and isinstance(reports[0], MotionRuntimeState)
    assert reports[0].model_dump(mode="json") == {
        "schema": 1,
        "robot_id": "robot",
        "boot_id": "owner-boot",
        "sequence": 7,
        "sampled_steady": 10.0,
        "mode": "idle",
        "reason": "clear",
        "stationary": True,
        "healthy": True,
        "evidence_stamp_steady": None,
        "evidence_deadline_steady": None,
        "estop_revision": 2,
        "fault_revision": 3,
        "confirmed_estop_status": "clear",
        "allowed_actions": ["acquire"],
        "task_id": "owner-boot",
        "output_generation": 4,
        "body_reference": None,
        "wheel_linear_mps": 0.0,
    }
    # Exercise the actual internal consumer and its bounded snapshot, without a ROS child.
    import multiprocessing as mp

    from senior_motion_control.runtime_reports import RuntimeReports

    from vehicle_core.process_resources import LatestSnapshot

    receiver = object.__new__(RuntimeReports)
    receiver.slot = LatestSnapshot(mp.get_context("spawn"), 128 * 1024)
    receiver.publish(reports[0])
    stored = receiver.slot.take(0)
    assert stored is not None
    assert isinstance(stored[1], MotionRuntimeState)
    assert stored[1] == reports[0]

    diagnostic = StatusReport(body="base_link", reason="clear", values={"count.clear": "1"})
    producer.report_status(diagnostic)
    assert statuses[0].values == {
        "count.clear": "1",
        "learning_failure": "original-learning-reason",
    }
    assert diagnostic.values == {"count.clear": "1"}


def test_real_context_cannot_select_candidate_and_unknown_covariance_not_invented():
    a = adapter()
    wheel = N(
        child_frame_id="base_link",
        header=N(stamp=N(sec=1, nanosec=0), frame_id="odom"),
        twist=N(twist=N(linear=N(x=0.2, y=0), angular=N(z=0))),
    )
    assert a.wheel(
        wheel,
        b"wheel",
        1.0,
        10.0,
        timing=sample_time(
            stamp_ns=round((1.0) * 1e9),
            received_ros_ns=round((1.0) * 1e9),
            received_steady_ns=round((10.0) * 1e9),
            clock_generation=1,
        ),
        generation=1,
        sequence=25,
    )
    s = a.snapshot(1.0, 10.0)
    assert s.sources[0].sample.covariance is None
    assert "NaN" not in strict_reference_json(s)


def test_source_identity_tracks_producer_lifetime_and_replays_cannot_refresh():
    a = adapter()
    e1, _ = a.identity(Source.LASER, b"gid", "producer1", 1.0)
    e2, _ = a.identity(Source.LASER, b"gid", "producer2", 1.1)
    assert e1 != e2 and "producer1" in e1
    assert a.identity(Source.LASER, b"other", "producer1", 1.0)[0] == e1
    wheel = N(
        child_frame_id="base_link",
        header=N(stamp=N(sec=1, nanosec=0), frame_id="odom"),
        twist=N(twist=N(linear=N(x=0.2, y=0), angular=N(z=0))),
    )
    assert a.wheel(
        wheel,
        b"wheel",
        1.0,
        10.0,
        timing=sample_time(
            stamp_ns=round((1.0) * 1e9),
            received_ros_ns=round((1.0) * 1e9),
            received_steady_ns=round((10.0) * 1e9),
            clock_generation=1,
        ),
        generation=1,
        sequence=41,
    )
    assert not a.wheel(
        wheel,
        b"wheel",
        1.1,
        10.1,
        timing=sample_time(
            stamp_ns=round((1.0) * 1e9),
            received_ros_ns=round((1.0) * 1e9),
            received_steady_ns=round((10.0) * 1e9),
            clock_generation=1,
        ),
        generation=1,
        sequence=42,
    )
    assert a.snapshot(2.0, 11.0).sources == []


def test_gid_is_diagnostic_and_configured_unique_writer_is_required():
    from senior_motion_estimation.motion_observation_adapter import observation_origin

    endpoints = [N(node_name="drive", node_namespace="/", endpoint_gid=b"wheel")]
    assert observation_origin({}, endpoints, "drive").sample_gid is None
    assert (
        observation_origin({"publisher_gid": b"other"}, endpoints, "drive").sample_gid == b"other"
    )
    identity = observation_origin({"publisher_gid": b"wheel"}, endpoints, "drive")
    assert identity.sample_gid == identity.topology_gid == b"wheel"
    endpoints.append(N(node_name="drive", node_namespace="/", endpoint_gid=b"other"))
    assert observation_origin({"publisher_gid": b"wheel"}, endpoints, "drive") is None


def test_native_configured_receipt_does_not_query_graph_again(monkeypatch):
    import sys

    from senior_motion_estimation.motion_observation_adapter import NativeObservationRosBridge

    from vehicle_core.ros_wiring import TOPICS

    # Only the unused SDK exception type is substituted; execute the real callback.
    monkeypatch.setitem(sys.modules, "tf2_ros", N(TransformException=RuntimeError))

    def unexpected_graph_query(_):
        raise AssertionError("NativeReceipt already checked this subscription's publisher")

    bridge = NativeObservationRosBridge.__new__(NativeObservationRosBridge)
    bridge.profile = generic_motion_profile()
    bridge.node = N(
        resolve_topic_name=lambda topic: topic,
        get_publishers_info_by_topic=unexpected_graph_query,
        get_clock=lambda: N(now=lambda: N(nanoseconds=10_000_000_000)),
    )
    delivered = []

    def handler(message, origin, ros, steady):
        delivered.append((message, origin.basis, ros, steady))
        return False

    callback = bridge._callback(handler, TOPICS.motion_scan, TOPICS.motion_scan)
    callback(
        "original message",
        {
            "native_receipt_authenticated": True,
            "receipt_boot_id": "receiver",
            "native_received_steady": 10.0,
        },
    )
    assert delivered == [("original message", "native_configured_writer", 10.0, 10.0)]
