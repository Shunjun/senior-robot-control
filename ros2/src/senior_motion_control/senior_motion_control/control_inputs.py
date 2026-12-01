"""Dedicated ROS reception/estimation process with one bounded snapshot slot."""

from __future__ import annotations

import multiprocessing as mp
import os
import sys
import threading
import time
from multiprocessing.process import BaseProcess
from multiprocessing.synchronize import Event
from typing import TYPE_CHECKING

from senior_motion_estimation.motion_sensor_runtime import (
    MotionDecisionSnapshot,
    MotionSensorRuntime,
)
from senior_motion_estimation.reference_messages import InputReference
from senior_perception.raw_safety_observation import RawSafetyObservation

if TYPE_CHECKING:
    from senior_motion_control.safety_node import SafetyGate

from vehicle_core.owned_processes import OwnedProcesses, identity
from vehicle_core.process_resources import LatestSnapshot, child_lifetime, stop_process
from vehicle_core.recovery_transport import SERVICE_RUN, RecoveryProviderClient
from vehicle_core.ros_wiring import TOPICS

ControlSnapshot = tuple[
    MotionDecisionSnapshot, tuple[RawSafetyObservation, ...], bool, int, InputReference | None
]


def _receive(
    parameters: list[tuple[str, object]],
    remaps: list[tuple[str, str]],
    snapshots: LatestSnapshot[ControlSnapshot],
    stop: Event,
    parent_pid: int,
) -> None:
    child_lifetime(parent_pid)
    os.environ["SENIOR_RECOVERY_INPUT_CHILD"] = "1"
    import rclpy
    from rclpy.parameter import Parameter
    from senior_sensor_ingress.ros_lifecycle import MotionExecutor

    from senior_motion_control.safety_node import SafetyGate

    args = ["--ros-args"]
    for source, target in remaps:
        args.extend(["-r", f"{source}:={target}"])
    rclpy.init(args=args)
    node = executor = None
    try:
        node = SafetyGate(
            parameter_overrides=[Parameter(name, value=value) for name, value in parameters],
            input_channel=snapshots,
        )
        executor = MotionExecutor()
        executor.add_node(node)
        while rclpy.ok() and not stop.is_set() and os.getppid() == parent_pid:
            executor.spin_once(timeout_sec=0.01)
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


class ControlInputs:
    def __init__(self, node: SafetyGate) -> None:
        context = mp.get_context("spawn")
        self.slot: LatestSnapshot[ControlSnapshot] = LatestSnapshot(context)
        self.stop = context.Event()
        self.version = 0
        # //Compatible: Humble exposes declared parameters through this prefix API.
        parameters = [
            (name, parameter.value)
            for name, parameter in node.get_parameters_by_prefix("").items()
            if parameter.type_.value != 0
        ]
        remaps = [
            (topic, node.resolve_topic_name(topic))
            for topic in (
                str(node._motion_core.profile.wheel_topic),
                str(node._motion_core.profile.imu_topic),
                TOPICS.motion_scan,
                "/tf",
                "/tf_static",
            )
        ]
        self._context, self._parameters, self._remaps = context, parameters, remaps
        self.process: BaseProcess | None = None
        self._closed = False
        self._closing = threading.Event()
        # //Compatible: standalone ROS retains one initial input process, without retries.
        self._recovery = (
            RecoveryProviderClient("sensor_receiver") if os.environ.get(SERVICE_RUN) else None
        )
        self._health_sequence = 0
        self._last_snapshot_at = time.monotonic()
        self._owner = threading.Thread(target=self._run, name="sensor-recovery", daemon=True)
        self._owner.start()

    def _run(self) -> None:
        while not self._closing.is_set():
            if self._recovery is not None:
                permission = self._recovery.submit("attempt")
                if permission is None:
                    self._closing.wait(0.2)
                    continue
                reply = permission.result()
                if not reply.ok or reply.permit is None or not reply.permit.allowed:
                    self._closing.wait(0.2)
                    continue
            if self._closing.is_set():
                return
            # A new slot and stop event revoke the old child's pending snapshot.
            self.slot = LatestSnapshot(self._context)
            self.stop = self._context.Event()
            self.version = 0
            child = self._context.Process(
                target=_receive,
                args=(self._parameters, self._remaps, self.slot, self.stop, os.getpid()),
                name="motion-reception",
            )
            self.process = child
            reason = "input process exited"
            cleanup = False
            owned = None
            try:
                if self._closing.is_set():
                    return
                child.start()
                self._last_snapshot_at = time.monotonic()
                if sys.platform == "linux":
                    pid = child.pid
                    if pid is None:
                        raise OSError("started input process has no PID")
                    owned = OwnedProcesses(
                        identity(pid),
                        run_id=self._recovery.run_id
                        if self._recovery is not None
                        else "standalone",
                        lease="sensor_receiver",
                    )
                while child.is_alive() and not self._closing.wait(0.05):
                    if owned is not None:
                        owned.discover()
                    if time.monotonic() - self._last_snapshot_at >= 5:
                        reason = "input snapshot timeout"
                        break
            except (OSError, ValueError) as exc:
                reason = str(exc)
            finally:
                if child.pid is not None:
                    try:
                        if owned is not None:
                            owned.stop_blocking()
                        stop_process(child, self.stop)
                        cleanup = True
                    except (OSError, RuntimeError):
                        cleanup = False
                else:
                    cleanup = True
                self.process = None
            if self._recovery is None:
                return
            if not self._closing.is_set():
                if not self._recovery.failure(reason, cleanup_proven=cleanup).ok:
                    return

    def update(self, node: SafetyGate, sensors: MotionSensorRuntime) -> None:
        if self.process is None or self._closed:
            node._scans.clear()
            node._input_scan_ready = False
            return
        row = self.slot.take(self.version)
        if row is None:
            return
        self._last_snapshot_at = time.monotonic()
        self.version, snapshot = row
        state, scans, scan_ready, scan_generation, reference = snapshot
        sensors.apply_decision_snapshot(state, reference)
        now = time.monotonic()
        self._health_sequence += 1
        wheel = state.raw_wheel
        scan = scans[-1] if scans else None
        if self._recovery is not None and (
            self._health_sequence % 2 == 0
            and scan is not None
            and scan_ready
            and 0 <= now - scan.measurement_steady <= 0.1
        ):
            self._recovery.submit(
                "observed",
                observed_module="lidar_driver",
                sampled_at=scan.measurement_steady,
                sequence=self._health_sequence,
            )
        elif (
            self._recovery is not None
            and wheel is not None
            and 0 <= now - wheel.measured_steady <= 0.1
        ):
            self._recovery.submit(
                "observed",
                observed_module="chassis_driver",
                sampled_at=wheel.measured_steady,
                sequence=self._health_sequence,
            )
        node._scans.clear()
        node._scans.extend(scans)
        node._input_scan_ready = scan_ready
        node._scan_generation = scan_generation

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._closing.set()
        if self._recovery is not None:
            self._recovery.close()
        self._owner.join(timeout=5)
        if self._owner.is_alive():
            raise RuntimeError("sensor recovery owner did not exit")
