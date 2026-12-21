"""One Nav2 process group per motion segment, never a chassis publisher."""

from __future__ import annotations

import asyncio
import json
import logging
import os
import secrets
import signal
import subprocess
import time
from collections.abc import Callable, Iterator
from contextlib import ExitStack, contextmanager, nullcontext
from functools import partial
from math import atan2, cos, isfinite, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from typing import TYPE_CHECKING

from senior_contracts.snapshot import RobotPosePayload

from minimal_vehicle.frontier import half_extents
from minimal_vehicle.nav2_map import MAP_TOPIC

# action_msgs/GoalStatus terminal values; ROS imports stay inside the adapter.
_SUCCEEDED, _CANCELED, _ABORTED = 4, 5, 6
# Existing discovery/acceptance budget per request. No deadline on the route.
_ACTION_TIMEOUT = 30.0

if TYPE_CHECKING:
    from minimal_vehicle.slam_io import SlamConfig


def _footprint(dimensions) -> str:
    x, y = half_extents(dimensions)
    return json.dumps([[-x, -y], [x, -y], [x, y], [-x, y]])


@contextmanager
def navigation_session(
    config: SlamConfig, *, scan_topic: str, odom_topic: str, dimensions
) -> Iterator[tuple[subprocess.Popen, str, tuple[float, float]]]:
    """Enter after selecting the map, exit before replacing its publisher.

    Yields process, private Twist topic and the two independent tolerances. Process creation does
    not imply action readiness. Wait for the navigator before sending goals.
    """
    from senior_navigation.parameters import prepare_vehicle_parameters, vehicle_velocity_topic

    if config.odom_frame != "odom_combined" or odom_topic != "/odom_combined":
        raise ValueError("navigation requires fused /odom_combined and frame odom_combined")
    if (config.tf_topic, config.tf_static_topic) != ("/tf", "/tf_static"):
        raise ValueError("navigation requires the TF topics used by NavigationMap")
    if not all(topic and topic.startswith("/") for topic in (scan_topic, odom_topic)):
        raise ValueError("absolute scan and odometry topics required")
    from minimal_vehicle.drive import COMMAND_TIMEOUT_SECONDS

    run = secrets.token_hex(16)
    directory = TemporaryDirectory(prefix="vehicle-nav2-")
    try:
        params = prepare_vehicle_parameters(
            Path(directory.name) / "params.yaml",
            map_topic=MAP_TOPIC,
            scan_topic=scan_topic,
            odom_topic=odom_topic,
            map_frame=config.map_frame,
            odom_frame=config.odom_frame,
            base_frame=config.base_frame,
            footprint=_footprint(dimensions),
            velocity_topic=vehicle_velocity_topic(run),
            command_timeout=COMMAND_TIMEOUT_SECONDS,
        )
        # Read exactly the file passed to this launch, including overlay changes.
        import yaml

        data = yaml.safe_load(params.read_text())
        planning = data["planner_server"]["ros__parameters"]["GridBased"]["tolerance"]
        arrival = data["controller_server"]["ros__parameters"]["general_goal_checker"][
            "xy_goal_tolerance"
        ]
        if not all(isfinite(value) and value >= 0 for value in (planning, arrival)):
            raise ValueError("invalid Nav2 tolerances")
        process = subprocess.Popen(
            [
                "ros2",
                "launch",
                "senior_navigation",
                "navigation.launch.py",
                f"vehicle_run:={run}",
                f"parameters:={params}",
            ],
            start_new_session=True,
        )
        try:
            yield process, vehicle_velocity_topic(run), (planning, arrival)
        finally:
            _close_group(process)
    finally:
        try:
            directory.cleanup()
        except OSError:
            # Filesystem cleanup cannot mask an outstanding process obligation.
            logging.getLogger(__name__).exception("Nav2 temporary directory cleanup failed")


def navigation_preflight(config, dimensions, overlay):
    """Inspect installed resources without creating ROS nodes or starting services."""
    if dimensions is None:
        return "vehicle_dimensions_missing"
    if config.odom_frame != "odom_combined":
        return "navigation_requires_odom_combined_frame"
    if (config.tf_topic, config.tf_static_topic) != ("/tf", "/tf_static"):
        return "navigation_requires_shared_tf"
    if overlay is None:
        return "navigation_overlay_missing"
    try:
        _installed_navigation(Path(overlay).resolve())
    except Exception as exc:
        return ("navigation_dependencies_unavailable: " + str(exc))[:256]
    return None


def _installed_navigation(overlay):
    import ctypes
    import xml.etree.ElementTree as ET
    from importlib import import_module

    import yaml
    from ament_index_python.packages import get_package_prefix
    from senior_navigation import parameters

    def prefix(name):
        return Path(get_package_prefix(name)).resolve()

    selected = prefix("senior_navigation")
    if not selected.is_relative_to(overlay):
        raise ValueError("senior_navigation outside selected overlay")
    if not Path(parameters.__file__).resolve().is_relative_to(selected):
        raise ValueError("senior_navigation Python outside selected prefix")
    share = selected / "share/senior_navigation"
    for resource in (
        "launch/navigation.launch.py",
        "config/nav2.yaml",
        "config/lattice_diff.json",
        "behavior_trees/navigate.xml",
        "behavior_trees/navigate_through_poses.xml",
    ):
        if not (share / resource).is_file():
            raise ValueError("missing senior_navigation resource: " + resource)
    for name, executable in (
        ("nav2_controller", "controller_server"),
        ("nav2_planner", "planner_server"),
        ("nav2_bt_navigator", "bt_navigator"),
        ("nav2_lifecycle_manager", "lifecycle_manager"),
    ):
        if not os.access(prefix(name) / "lib" / name / executable, os.X_OK):
            raise ValueError("missing Nav2 executable: " + name)
    for module in ("nav2_msgs.action", "nav2_common.launch", "rclpy.action"):
        import_module(module)
    expected = {
        "nav2_controller": {
            "nav2_controller::SimpleProgressChecker",
            "nav2_controller::SimpleGoalChecker",
        },
        "nav2_mppi_controller": {"nav2_mppi_controller::MPPIController"},
        "nav2_smac_planner": {"nav2_smac_planner/SmacPlannerLattice"},
        "nav2_costmap_2d": {
            "nav2_costmap_2d::StaticLayer",
            "nav2_costmap_2d::InflationLayer",
        },
        "senior_navigation": {"senior_navigation::BodyScanLayer"},
    }
    if os.environ.get("SENIOR_TERRAIN_SWEEP"):
        if not prefix("lslidar_msgs").is_relative_to(overlay):
            raise ValueError("lslidar_msgs outside selected overlay")
        messages = import_module("lslidar_msgs.msg")
        for msg in ("TerrainFrame", "TerrainRisk", "TerrainCommand"):
            if not hasattr(messages, msg):
                raise ValueError("missing lslidar_msgs/" + msg)
        expected["senior_navigation"].update(
            {"senior_navigation::TerrainLayer", "senior_navigation::TerrainController"}
        )
    for name, required in expected.items():
        root = prefix(name)
        classes = set()
        for index in (root / "share/ament_index/resource_index").glob(
            "*__pluginlib__plugin/" + name
        ):
            for resource in index.read_text().splitlines():
                xml = (root / resource).resolve()
                if not xml.is_relative_to(root):
                    raise ValueError("plugin XML outside prefix: " + name)
                tree = ET.parse(xml)
                libraries = list(tree.getroot().iter("library"))
                for library in libraries:
                    identifiers = {
                        entry.get("name", entry.get("type")) for entry in library.iter("class")
                    }
                    if not required.intersection(identifiers):
                        continue
                    binary = root / "lib" / ("lib" + library.attrib["path"] + ".so")
                    binary = binary.resolve(strict=True)
                    if not binary.is_relative_to(root):
                        raise ValueError("plugin binary outside prefix: " + name)
                    ctypes.CDLL(str(binary))
                    classes.update(identifiers)
        if not required <= classes:
            raise ValueError("missing plugin exports: " + name)
    data = yaml.safe_load((share / "config/nav2.yaml").read_text())
    bt = prefix("nav2_behavior_tree")
    for library in data["bt_navigator"]["ros__parameters"]["plugin_lib_names"]:
        ctypes.CDLL(str((bt / "lib" / ("lib" + library + ".so")).resolve(strict=True)))


class Nav2CleanupError(RuntimeError):
    """Unconfirmed cleanup, with a continuation for the same owned process."""

    def __init__(self, message: str, *, retry: Callable[[Event], None] | None = None):
        super().__init__(message)
        self.retry = retry
        self.goal_succeeded = False


def _leader_exited(process):
    # Do not reap the leader before group cleanup: its reserved PID prevents
    # another session from acquiring this process-group identity.
    from vehicle_core.owned_processes import identity

    try:
        return identity(process.pid).zombie
    except (OSError, ValueError, IndexError) as exc:
        raise RuntimeError("Nav2 leader identity unavailable") from exc


def _close_group(process, halt: Event | None = None, *, birth: int | None = None):
    from vehicle_core.owned_processes import collect_process_table

    def live_members() -> set[int]:
        nonlocal birth
        # The unreaped Popen child reserves the PGID. Never signal a reaped PID,
        # and keep the original observed birth across cleanup attempts.
        if process.returncode is not None:
            raise Nav2CleanupError("Nav2 leader was reaped before group exit was confirmed")
        rows = collect_process_table(strict=True)
        leader = rows.get(process.pid)
        if (
            leader is None
            or leader.group != process.pid
            or leader.parent != os.getpid()
            or (birth is not None and leader.birth != birth)
        ):
            raise Nav2CleanupError("Nav2 leader ownership unavailable")
        birth = leader.birth
        return {pid for pid, row in rows.items() if row.group == process.pid and not row.zombie}

    try:
        # Launch forwards SIGINT and has 2.5 + 0.5 s to escalate and reap its nodes.
        for send, sig, grace in (
            (os.kill, signal.SIGINT, 4.0),
            (os.killpg, signal.SIGTERM, 1.0),
            (os.killpg, signal.SIGKILL, 2.0),
        ):
            if halt is not None and halt.is_set():
                return
            live = live_members()
            if not live:
                break
            if sig == signal.SIGINT and process.pid not in live:
                continue
            if halt is not None and halt.is_set():
                return
            try:
                send(process.pid, sig)
            except ProcessLookupError:
                pass
            deadline = time.monotonic() + grace
            while live_members() and time.monotonic() < deadline:
                if halt is None:
                    time.sleep(0.02)
                elif halt.wait(0.02):
                    return
        else:
            if live_members():
                raise Nav2CleanupError("Nav2 group did not exit before cleanup deadline")
    except (Nav2CleanupError, OSError, ValueError, IndexError) as exc:
        raise Nav2CleanupError(
            "Nav2 group exit unproven", retry=partial(_close_group, process, birth=birth)
        ) from exc
    _reap_leader(process, halt)


def _reap_leader(process, halt: Event | None = None):
    # Group exit was already proven while its leader was still reserved.
    # A retry here must only reap the child and never recheck/signal the group.
    if halt is not None and halt.is_set():
        return
    try:
        process.wait(timeout=0.5)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise Nav2CleanupError(
            "Nav2 leader could not be reaped", retry=partial(_reap_leader, process)
        ) from exc


class Nav2Canceled(RuntimeError):
    """The server canceled an action without a local stop request."""


def _path_poses(path, frame):
    if path.header.frame_id != frame or not path.poses:
        raise ValueError("Nav2 returned an empty path or invalid map frame")
    poses = []
    for point in path.poses:
        p, q = point.pose.position, point.pose.orientation
        if point.header.frame_id not in ("", frame) or not all(
            isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        ):
            raise ValueError("invalid Nav2 path pose")
        norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if not norm or not isfinite(norm):
            raise ValueError("invalid Nav2 path orientation")
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), norm - 2 * (q.y * q.y + q.z * q.z))
        poses.append(RobotPosePayload(x=p.x, y=p.y, yaw=yaw))
    return poses


class Nav2Action:
    """One private group for candidate plans and at most one motion goal."""

    def __init__(self, ros, drive, config, *, dimensions, overlay, defer_preflight=False):
        self.ros, self.drive, self.config = ros, drive, config
        self.options = dict(
            scan_topic="/lidar/body_scan", odom_topic="/odom_combined", dimensions=dimensions
        )

        self.dimensions = dimensions
        self.overlay = overlay
        self.block_reason = "navigation_preflight_pending"

        self.check_task = None
        # //Compatible: standalone callers retain the immediate resource check.
        if not defer_preflight:
            self.initial_matching_complete()

    def initial_matching_complete(self):
        """Release the one-time resource check after initial recovery/matching.

        Stage C may call this when its first matching attempt releases compute,
        including manual-required. Repeated notifications are harmless.
        """
        if self.check_task is None:
            self.check_task = asyncio.create_task(self._check())

    async def _check(self):
        self.block_reason = await asyncio.to_thread(
            navigation_preflight, self.config, self.options["dimensions"], self.overlay
        )

    async def _active(self, process, stopped, deadline):
        # Action discovery can precede activation. This launch activates the
        # navigator last, after the controller and GridBased planner.
        from lifecycle_msgs.msg import State
        from lifecycle_msgs.srv import GetState

        node = self.ros._node
        state = node.create_client(GetState, "/bt_navigator/get_state")
        try:
            pending = None
            while not stopped():
                if _leader_exited(process) or asyncio.get_running_loop().time() >= deadline:
                    raise RuntimeError("Nav2 did not activate")
                if pending is None and state.service_is_ready():
                    pending = state.call_async(GetState.Request())
                if pending is not None and pending.done():
                    if pending.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                        return True
                    pending = None
                await asyncio.sleep(0.05)
            return False
        finally:
            node.destroy_client(state)

    def _stamp(self, pose, target):
        pose.header.frame_id = self.config.map_frame
        pose.header.stamp = self.ros._node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = target.x, target.y
        pose.pose.orientation.z = sin(target.yaw / 2)
        pose.pose.orientation.w = cos(target.yaw / 2)

    async def execute(self, target, stopped, accepted, *, select=None):
        """Share a planner across proposals, never a Twist publisher across moves."""
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient

        context = navigation_session(self.config, **self.options)
        process, topic, tolerances = await asyncio.to_thread(context.__enter__)
        goal_succeeded = False
        try:
            deadline = asyncio.get_running_loop().time() + _ACTION_TIMEOUT
            with ExitStack() as stack:
                stack.callback(self.drive.revoke_navigation)
                if not await self._active(process, stopped, deadline) or stopped():
                    return False
                if select is not None:
                    from nav2_msgs.action import ComputePathToPose

                    planner = ActionClient(
                        self.ros._node, ComputePathToPose, "/compute_path_to_pose"
                    )
                    stack.callback(planner.destroy)

                    async def plan(proposal):
                        return await self._plan(process, planner, proposal, stopped)

                    target = await select(plan, *tolerances)
                    if stopped() or target is None:
                        return False
                    deadline = asyncio.get_running_loop().time() + _ACTION_TIMEOUT

                client = ActionClient(self.ros._node, NavigateToPose, "/navigate_to_pose")
                stack.callback(client.destroy)
                goal = NavigateToPose.Goal()
                response = await self._request(
                    process, client, goal, target, stopped, deadline, topic, accepted
                )
                goal_succeeded = response is not None and response.status == _SUCCEEDED
                return goal_succeeded
        finally:
            try:
                await asyncio.to_thread(context.__exit__, None, None, None)
            except Nav2CleanupError as exc:
                exc.goal_succeeded = goal_succeeded
                raise

    async def _plan(self, process, client, target, stopped):
        from nav2_msgs.action import ComputePathToPose

        goal = ComputePathToPose.Goal()
        goal.planner_id = "GridBased"
        goal.use_start = False
        deadline = asyncio.get_running_loop().time() + _ACTION_TIMEOUT
        response = await self._request(process, client, goal, target, stopped, deadline)
        if response is None or response.status == _ABORTED:
            return None
        try:
            return await asyncio.to_thread(_path_poses, response.result.path, self.config.map_frame)
        except ValueError:
            logging.getLogger(__name__).exception("Discarded invalid Nav2 candidate path")
            return None

    async def _request(
        self, process, client, goal, target, stopped, deadline, topic=None, accepted=None
    ):
        clock = asyncio.get_running_loop().time
        while not client.server_is_ready():
            if stopped():
                return None
            if _leader_exited(process) or clock() >= deadline:
                raise RuntimeError("Nav2 action server unavailable")
            await asyncio.sleep(0.05)
        if stopped():
            return None
        if _leader_exited(process):
            raise RuntimeError("Nav2 process exited")
        self._stamp(goal.pose if topic else goal.goal, target)
        sending = client.send_goal_async(goal)
        stop_deadline = None
        while not sending.done():
            now = clock()
            if stopped() and stop_deadline is None:
                self.drive.revoke_navigation()
                stop_deadline = now + 1.0
            if stop_deadline is not None and now >= stop_deadline:
                return None
            if _leader_exited(process) or now >= deadline:
                raise RuntimeError("Nav2 goal acceptance unavailable")
            await asyncio.sleep(0.02)
        handle = sending.result()
        if not handle.accepted:
            if stopped():
                return None
            raise RuntimeError("Nav2 action rejected")
        result = handle.get_result_async()
        if not stopped() and not _leader_exited(process):
            # No await between the ownership check and acquisition. Planning
            # never creates a subscription, even after server acceptance.
            output = self.ros.navigation_output(self.drive, topic) if topic else nullcontext()
            with output:
                if accepted is not None:
                    accepted()
                while not result.done() and not stopped():
                    if _leader_exited(process):
                        raise RuntimeError("Nav2 exited during action")
                    await asyncio.sleep(0.02)
        # Drop the grant and subscription before asynchronous cancellation.
        if stopped():
            if not result.done():
                await self._cancel(handle, result)
            return None
        if _leader_exited(process):
            raise RuntimeError("Nav2 exited before settlement")
        response = result.result()
        if response.status == _CANCELED:
            raise Nav2Canceled("Nav2 canceled action")
        if response.status not in (_SUCCEEDED, _ABORTED):
            raise RuntimeError(f"unexpected Nav2 status {response.status}")
        return response

    async def _cancel(self, handle, result):
        self.drive.revoke_navigation()
        cancel = handle.cancel_goal_async()
        deadline = asyncio.get_running_loop().time() + 1.0
        while not (cancel.done() and result.done()):
            if asyncio.get_running_loop().time() >= deadline:
                return  # No ack inferred: verified process-group exit is still required.
            await asyncio.sleep(0.02)
