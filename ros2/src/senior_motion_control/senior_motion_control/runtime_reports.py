"""Independent report publisher; reports never acknowledge individual intentions."""

import multiprocessing as mp
import os
from multiprocessing.synchronize import Event
from typing import TYPE_CHECKING

from senior_motion_control.report_projection import StatusReport
from vehicle_core.runtime_state import MotionRuntimeState

if TYPE_CHECKING:
    from rclpy.node import Node

from vehicle_core.process_resources import LatestSnapshot, child_lifetime, stop_process
from vehicle_core.ros_wiring import TOPICS
from vehicle_core.ros_wiring import publisher as configured_publisher


def _publish(
    parameters: list[tuple[str, bool]],
    slot: LatestSnapshot[MotionRuntimeState],
    status_slot: LatestSnapshot[StatusReport],
    stop: Event,
    parent_pid: int,
) -> None:
    child_lifetime(parent_pid)
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = Node(
        configured_publisher("motion_reporter").name,
        namespace=configured_publisher("motion_reporter").namespace,
        parameter_overrides=[Parameter(n, value=v) for n, v in parameters],
    )
    publisher = node.create_publisher(String, TOPICS.motion_runtime, 1)
    status_publisher = node.create_publisher(DiagnosticArray, TOPICS.safety_status, 1)
    version, status_version, latest = 0, 0, None
    try:
        while rclpy.ok() and not stop.is_set() and os.getppid() == parent_pid:
            row = slot.take(version)
            if row is not None:
                version, latest = row
            if latest is not None:
                message = String()
                message.data = latest.model_dump_json()
                publisher.publish(message)
            status_row = status_slot.take(status_version)
            if status_row is not None:
                status_version, data = status_row
                status = DiagnosticStatus()
                status.name, status.hardware_id = "safety_gate", data.body
                status.message = data.reason
                status.level = (
                    DiagnosticStatus.OK
                    if data.reason in {"hard_sweep_clear", "warning_overlap"}
                    else DiagnosticStatus.WARN
                )
                status.values = [
                    KeyValue(key=key, value=str(value)) for key, value in data.values.items()
                ]
                message = DiagnosticArray()
                message.header.stamp = node.get_clock().now().to_msg()
                message.status = [status]
                status_publisher.publish(message)
            stop.wait(0.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class RuntimeReports:
    def __init__(self, node: "Node") -> None:
        context = mp.get_context("spawn")
        self.slot: LatestSnapshot[MotionRuntimeState] = LatestSnapshot(context, 128 * 1024)
        self.status_slot: LatestSnapshot[StatusReport] = LatestSnapshot(context, 32 * 1024)
        self.stop = context.Event()
        parameters = [("use_sim_time", bool(node.get_parameter("use_sim_time").value))]
        self.process = context.Process(
            target=_publish,
            args=(parameters, self.slot, self.status_slot, self.stop, os.getpid()),
            name="motion-reporting",
        )
        self.process.start()
        self._closed = False

    def publish(self, runtime: MotionRuntimeState) -> None:
        self.slot.put(runtime)

    def status(self, value: StatusReport) -> None:
        self.status_slot.put(value)

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        stop_process(self.process, self.stop)
