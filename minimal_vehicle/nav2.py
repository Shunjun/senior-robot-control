"""One Nav2 process group per selected SLAM map, never a chassis publisher."""

from __future__ import annotations

import json
import os
import secrets
import signal
import subprocess
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import TYPE_CHECKING

from minimal_vehicle.nav2_map import MAP_TOPIC

if TYPE_CHECKING:
    from minimal_vehicle.slam_io import SlamConfig


def _footprint(dimensions) -> str:
    if dimensions is None:
        raise ValueError("vehicle_dimensions_missing")
    length, width = dimensions.length_m, dimensions.width_m
    x, y = length * 1.10 / 2, width * 1.10 / 2
    return json.dumps([[-x, -y], [x, -y], [x, y], [-x, y]])


@contextmanager
def navigation_session(
    config: SlamConfig, *, scan_topic: str, odom_topic: str, dimensions
) -> Iterator[tuple[subprocess.Popen, str]]:
    """Enter after selecting the map, exit before replacing its publisher.

    Yields the launch process and private Twist topic. Process creation does
    not imply action readiness. Wait for the navigator before sending goals.
    """
    from senior_navigation.parameters import prepare_vehicle_parameters, vehicle_velocity_topic

    if config.odom_frame != "odom_combined" or odom_topic != "/odom_combined":
        raise ValueError("navigation requires fused /odom_combined and frame odom_combined")
    if (config.tf_topic, config.tf_static_topic) != ("/tf", "/tf_static"):
        raise ValueError("navigation requires the TF topics used by NavigationMap")
    if not all(topic and topic.startswith("/") for topic in (scan_topic, odom_topic)):
        raise ValueError("absolute scan and odometry topics required")
    run = secrets.token_hex(16)
    with TemporaryDirectory(prefix="vehicle-nav2-") as directory:
        params = prepare_vehicle_parameters(
            Path(directory) / "params.yaml",
            map_topic=MAP_TOPIC,
            scan_topic=scan_topic,
            odom_topic=odom_topic,
            map_frame=config.map_frame,
            odom_frame=config.odom_frame,
            base_frame=config.base_frame,
            footprint=_footprint(dimensions),
        )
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
            yield process, vehicle_velocity_topic(run)
        finally:
            _close_group(process)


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
    """The previous process could not be proven to have exited."""


def _leader_exited(process):
    # Do not reap the leader before group cleanup: its reserved PID prevents
    # another session from acquiring this process-group identity.
    from vehicle_core.owned_processes import identity

    try:
        return identity(process.pid).zombie
    except (OSError, ValueError, IndexError) as exc:
        raise Nav2CleanupError("Nav2 leader identity unavailable") from exc


def _close_group(process):
    from vehicle_core.owned_processes import collect_process_table

    def live_members() -> set[int]:
        try:
            rows = collect_process_table(strict=True)
            leader = rows.get(process.pid)
            if leader is None or leader.group != process.pid:
                raise Nav2CleanupError("Nav2 leader ownership unavailable")
            return {pid for pid, row in rows.items() if row.group == process.pid and not row.zombie}
        except (OSError, ValueError, IndexError) as exc:
            raise Nav2CleanupError("Nav2 group exit unproven") from exc

    # Launch forwards SIGINT to its nodes. Give it the configured 2.5 + 0.5 s
    # escalation window and time to reap them before intervening as group owner.
    for send, sig, grace in (
        (os.kill, signal.SIGINT, 4.0),
        (os.killpg, signal.SIGTERM, 1.0),
        (os.killpg, signal.SIGKILL, 2.0),
    ):
        live = live_members()
        if not live:
            break
        if sig == signal.SIGINT and process.pid not in live:
            continue
        try:
            send(process.pid, sig)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + grace
        while live_members() and time.monotonic() < deadline:
            time.sleep(0.02)
    if live_members():
        raise Nav2CleanupError("Nav2 group did not exit before cleanup deadline")
    try:
        process.wait(timeout=0.5)
    except subprocess.TimeoutExpired as exc:
        raise Nav2CleanupError("Nav2 leader could not be reaped") from exc


class Nav2Action:
    """One private process and action goal; exit fences every Twist from this run."""

    def __init__(self, ros, drive, config, *, dimensions, overlay, defer_preflight=False):
        self.ros, self.drive, self.config = ros, drive, config
        self.options = dict(
            scan_topic="/lidar/body_scan", odom_topic="/odom_combined", dimensions=dimensions
        )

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
        import asyncio

        if self.check_task is None:
            self.check_task = asyncio.create_task(self._check())

    async def _check(self):
        import asyncio

        self.block_reason = await asyncio.to_thread(
            navigation_preflight, self.config, self.options["dimensions"], self.overlay
        )

    async def execute(self, target, stopped, accepted):
        import asyncio
        from math import cos, sin

        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient

        context = navigation_session(self.config, **self.options)
        process, topic = await asyncio.to_thread(context.__enter__)
        client = None
        try:
            client = ActionClient(self.ros._node, NavigateToPose, "/navigate_to_pose")
            deadline = asyncio.get_running_loop().time() + 30
            while not client.server_is_ready():
                if stopped() or _leader_exited(process):
                    return False
                if asyncio.get_running_loop().time() >= deadline:
                    raise TimeoutError("Nav2 action server unavailable")
                await asyncio.sleep(0.05)
            if stopped():
                return False
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = self.config.map_frame
            goal.pose.header.stamp = self.ros._node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = target.x, target.y
            goal.pose.pose.orientation.z = sin(target.yaw / 2)
            goal.pose.pose.orientation.w = cos(target.yaw / 2)
            sending = client.send_goal_async(goal)
            # A stopped send is retained briefly to cancel a late acceptance.
            # Its run never receives a velocity grant; group teardown is the
            # definitive retirement boundary if action replies do not arrive.
            stop_deadline = None
            while not sending.done():
                now = asyncio.get_running_loop().time()
                if stopped() and stop_deadline is None:
                    self.drive.revoke_navigation()
                    stop_deadline = now + 1.0
                if _leader_exited(process):
                    return False
                if stop_deadline is not None and now >= stop_deadline:
                    return False
                if now >= deadline:
                    raise TimeoutError("Nav2 goal acceptance timed out")
                await asyncio.sleep(0.02)
            handle = sending.result()
            if not handle.accepted:
                return False
            result = handle.get_result_async()
            if stopped():
                await self._cancel(handle, result)
                return False
            # The event loop cannot interleave stop between this check and
            # acquisition. Every later stop synchronously revokes this grant.
            with self.ros.navigation_output(self.drive, topic):
                accepted()
                while not result.done():
                    if stopped():
                        self.drive.revoke_navigation()
                        await self._cancel(handle, result)
                        return False
                    if _leader_exited(process):
                        return False
                    await asyncio.sleep(0.02)
                return result.result().status == 4 and not stopped()

        finally:
            try:
                if client is not None:
                    client.destroy()
            finally:
                try:
                    await asyncio.to_thread(context.__exit__, None, None, None)
                except Exception as exc:
                    raise Nav2CleanupError("Nav2 process cleanup failed") from exc

    async def _cancel(self, handle, result):
        import asyncio

        self.drive.revoke_navigation()
        cancel = handle.cancel_goal_async()
        deadline = asyncio.get_running_loop().time() + 1.0
        while not (cancel.done() and result.done()):
            if asyncio.get_running_loop().time() >= deadline:
                return  # No ack inferred: verified process-group exit is still required.
            await asyncio.sleep(0.02)
