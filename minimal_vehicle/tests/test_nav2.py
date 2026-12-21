"""Installed Humble only. No robot, simulator process, or chassis output."""

import math
import os
import re
import time
from types import SimpleNamespace

import pytest

installed_only = pytest.mark.skipif(
    os.getenv("NAV2_TEST_INSTALLED_LAUNCH") != "1", reason="requires isolated installed Nav2"
)


def _assert_clean_shutdown(returncode, log):
    # Launch can exit successfully even when a child aborts during teardown.
    assert returncode == 0, log
    assert "process has died" not in log, log
    for member in ("controller_server", "planner_server", "bt_navigator", "lifecycle_manager"):
        assert re.search(rf"\[{member}-\d+\].*process has finished cleanly", log), log


def test_child_abort_fails_even_after_successful_launch_exit():
    log = (
        "[INFO] [controller_server-1]: process has finished cleanly [pid 101]\n"
        "[INFO] [planner_server-2]: process has finished cleanly [pid 102]\n"
        "[INFO] [bt_navigator-3]: process has finished cleanly [pid 103]\n"
        "[INFO] [lifecycle_manager-4]: process has finished cleanly [pid 104]\n"
    )
    _assert_clean_shutdown(0, log)
    with pytest.raises(AssertionError, match="exit code -6"):
        _assert_clean_shutdown(
            0, log.replace("finished cleanly [pid 103]", "died [pid 103, exit code -6]")
        )


@installed_only
@pytest.mark.parametrize("barrier", ["map_detour", "scan_block", "frontier"])
def test_navigate_unknown_channel(barrier, capfd):
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    assert int(os.environ["ROS_DOMAIN_ID"]) > 0

    import asyncio

    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import TransformStamped, Twist
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.action import ComputePathToPose, NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav_msgs.msg import Path as Plan
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from senior_contracts.snapshot import RobotPosePayload, VehicleDimensions
    from senior_motion_estimation.kinematics import compose, exponential
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from tf2_ros import TransformBroadcaster

    from minimal_vehicle.frontier import Frontier, distance
    from minimal_vehicle.nav2 import Nav2Action, _leader_exited, navigation_session
    from minimal_vehicle.nav2_map import MAP_TOPIC, NavigationMap
    from minimal_vehicle.raster import CellDisplay, Geometry, cell_raster
    from minimal_vehicle.slam_io import SlamConfig
    from vehicle_core.values import Pose2D

    rclpy.init()
    node = rclpy.create_node("vehicle_nav2_probe")
    config = SlamConfig("map", "odom_combined", "base_link")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    source = NavigationMap(
        SimpleNamespace(
            config=config,
            node=node,
            grid_type=OccupancyGrid,
            grid_qos=qos,
            tf_message_type=TFMessage,
            _transform_type=TransformStamped,
        )
    )
    geometry = Geometry(120, 100, 0.05, -1.0, -2.5, 0.0)
    narrow = barrier == "scan_block"
    cells = bytearray(
        4 if abs(row - 50) >= (14 if narrow else 40) or col < 3 or col >= 117 else int(col < 30)
        for row in range(100)
        for col in range(120)
    )
    if barrier == "frontier":
        for row in range(11, 90):
            cells[row * 120 + 30 : row * 120 + 90] = bytes([2]) * 60
        for row in range(39, 62):
            cells[row * 120 + 58 : row * 120 + 62] = bytes([4]) * 4
    # The only initial full grid precedes both StaticLayer subscriptions.
    source.publish_cells(CellDisplay(1, 1, geometry, bytes(cells)))
    pose = Pose2D(0, 0, 0)
    origin = RobotPosePayload(x=0.0, y=0.0, yaw=0.0)
    tf = TransformBroadcaster(node)
    odometry = node.create_publisher(Odometry, "/odom_combined", 10)
    lidar = node.create_publisher(LaserScan, "/lidar/body_scan", qos_profile_sensor_data)
    blocked = False
    commands, plans, trajectory = [], [], []
    maps = {}
    previous = time.monotonic()

    def tick():
        nonlocal pose, previous
        now = time.monotonic()
        vx = wz = 0.0
        if commands and now - commands[-1][0] < 0.3:
            _, vx, wz = commands[-1]
        pose = compose(pose, exponential(vx, 0, wz, min(now - previous, 0.1)))
        previous = now
        trajectory.append(pose)
        body = TransformStamped()
        body.header.stamp = node.get_clock().now().to_msg()
        body.header.frame_id, body.child_frame_id = "odom_combined", "base_link"
        body.transform.translation.x, body.transform.translation.y = pose.x, pose.y
        body.transform.rotation.z = math.sin(pose.yaw / 2)
        body.transform.rotation.w = math.cos(pose.yaw / 2)
        source.publish_anchor(body.header.stamp, origin)
        tf.sendTransform(body)
        odom = Odometry()
        odom.header, odom.child_frame_id = body.header, body.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = pose.x, pose.y
        odom.pose.pose.orientation = body.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = vx, wz
        odometry.publish(odom)
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = "base_link", body.header.stamp
        scan.angle_min, scan.angle_max, scan.angle_increment = -1.4, 1.4, 0.005
        scan.range_min, scan.range_max = 0.02, 8.0
        for i in range(561):
            angle = pose.yaw + scan.angle_min + i * scan.angle_increment
            distance = (1.1 - pose.x) / max(math.cos(angle), 1e-6)
            hit = blocked and abs(pose.y + distance * math.sin(angle)) < 0.75
            scan.ranges.append(distance if hit else float("inf"))
        lidar.publish(scan)

    def until(check, seconds=10):
        deadline = time.monotonic() + seconds
        while not check():
            assert not _leader_exited(process)
            assert not node.count_publishers("/cmd_vel")
            assert time.monotonic() < deadline, (pose, commands[-3:], len(plans))
            rclpy.spin_once(node, timeout_sec=0.03)

    def complete(future, seconds=10):
        until(future.done, seconds)
        return future.result()

    def cost(role, x, y):
        grid = maps[role]
        info = grid.info
        col = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)
        assert 0 <= col < info.width and 0 <= row < info.height
        return grid.data[row * info.width + col]

    node.create_timer(0.05, tick)
    node.create_subscription(Plan, "/plan", plans.append, 10)
    for role in ("global", "local"):
        node.create_subscription(
            OccupancyGrid,
            f"/{role}_costmap/costmap",
            lambda grid, key=role: maps.update({key: grid}),
            qos,
        )
    client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    state = node.create_client(GetState, "/bt_navigator/get_state")
    try:
        with navigation_session(
            config,
            scan_topic="/lidar/body_scan",
            odom_topic="/odom_combined",
            dimensions=VehicleDimensions(length_m=0.55, width_m=0.55),
        ) as (process, topic, tolerances):
            node.create_subscription(
                Twist,
                topic,
                lambda msg: commands.append((time.monotonic(), msg.linear.x, msg.angular.z)),
                10,
            )
            until(lambda: len(maps) == 2 and state.service_is_ready(), 40)
            until(
                lambda: (
                    complete(state.call_async(GetState.Request())).current_state.id
                    == State.PRIMARY_STATE_ACTIVE
                ),
                30,
            )
            until(client.server_is_ready)
            until(lambda: node.count_subscribers(MAP_TOPIC) == 2)
            for endpoint in node.get_subscriptions_info_by_topic(MAP_TOPIC):
                assert endpoint.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                assert endpoint.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
            until(
                lambda: (
                    cost("global", 3.8, 0) == -1
                    and cost("local", -0.95, 0) == 100
                    and cost("global", -0.95, 0) == 100
                )
            )
            if barrier == "frontier":
                dims = VehicleDimensions(length_m=0.55, width_m=0.55)
                front = Frontier(cell_raster(CellDisplay(1, 1, geometry, bytes(cells))), dims)
                final = RobotPosePayload(x=7.0, y=0.0, yaw=0.0)
                proposal = front.candidates(origin, final)[0]
                planner = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
                adapter = Nav2Action(
                    SimpleNamespace(_node=node),
                    None,
                    config,
                    dimensions=dims,
                    overlay=None,
                    defer_preflight=True,
                )

                async def probe():
                    task = asyncio.create_task(
                        adapter._plan(process, planner, proposal, lambda: False)
                    )
                    while not task.done():
                        rclpy.spin_once(node, timeout_sec=0.01)
                        await asyncio.sleep(0)
                    return await task

                try:
                    path = asyncio.run(asyncio.wait_for(probe(), 40))
                    assert path and distance(path[-1], proposal) <= tolerances[0]
                    assert front.score(path, proposal, final, tolerances[0]) is not None
                    assert any(abs(p.y) > 0.8 for p in path)
                    assert not any(v or w for _, v, w in commands)
                finally:
                    planner.destroy()
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            if barrier == "frontier":
                adapter._stamp(goal.pose, proposal)
                plans.clear()
            else:
                goal.pose.pose.position.x = 3.8
                goal.pose.pose.orientation.w = 1.0
            handle = complete(client.send_goal_async(goal))
            assert handle.accepted
            result = handle.get_result_async()
            until(lambda: plans and any(v > 0.01 for _, v, _ in commands))
            if barrier == "frontier":
                assert complete(result, 60).status == GoalStatus.STATUS_SUCCEEDED
                end = plans[-1].poses[-1].pose.position
                assert math.hypot(pose.x - end.x, pose.y - end.y) <= tolerances[1]
            else:
                assert plans[-1].poses[-1].pose.position.x > 3.5
                assert all(abs(p.pose.position.y) < 0.4 for p in plans[-1].poses)
            plans.clear()
            if narrow:
                blocked = True
                until(lambda: any(cost("local", x, 0) == 100 for x in (1.07, 1.12)))
                assert complete(result, 35).status == GoalStatus.STATUS_ABORTED
                until(lambda: commands[-1][1:] == (0.0, 0.0))
                assert max(p.x for p in trajectory) + 0.3025 < 1.1
            elif barrier == "map_detour":
                for row in range(39, 62):
                    cells[row * 120 + 58 : row * 120 + 62] = bytes([4]) * 4
                source.publish_cells(CellDisplay(2, 2, geometry, bytes(cells)))
                until(lambda: cost("global", 2.0, 0) == 100)
                until(
                    lambda: any(
                        1.9 < p.pose.position.x < 2.1 and abs(p.pose.position.y) > 0.8
                        for plan in plans
                        for p in plan.poses
                    )
                )
                assert complete(result, 60).status == GoalStatus.STATUS_SUCCEEDED
                assert math.hypot(pose.x - 3.8, pose.y) < 0.3
                assert all(abs(p.y) > 0.8 for p in trajectory if 1.9 < p.x < 2.1)

        out, err = capfd.readouterr()
        _assert_clean_shutdown(process.returncode, out + "\n" + err)
    finally:
        client.destroy()
        source.close()
        node.destroy_node()
        rclpy.shutdown()


async def test_planning_has_no_grant_and_motion_sessions_fence_late_twist(monkeypatch):
    import asyncio
    import sys
    from contextlib import contextmanager
    from unittest.mock import Mock

    from senior_contracts.snapshot import RobotPosePayload

    from minimal_vehicle.drive import Drive, DriveConfig
    from minimal_vehicle.nav2 import Nav2Action
    from minimal_vehicle.ros_io import RosIO

    ns = SimpleNamespace
    ros = RosIO.__new__(RosIO)
    ros._node = Mock()
    ros._twist_type = object
    drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
    action = Nav2Action(
        ros, drive, ns(map_frame="map"), dimensions=None, overlay=None, defer_preflight=True
    )
    history = []
    callbacks = []
    requests = []

    def subscribe(_, topic, callback, depth):
        assert drive.navigation is not None
        callbacks.append(callback)
        history.append(("sub", topic))
        if len(callbacks) > 1:
            callbacks[0](ns(linear=ns(x=0.4), angular=ns(z=0.1)))
            assert drive.navigation.velocity.linear == 0
        callback(ns(linear=ns(x=0.2), angular=ns(z=0.1)))
        assert drive.navigation.velocity.linear == 0.2
        return topic

    ros._node.create_subscription.side_effect = subscribe
    ros._node.destroy_subscription.side_effect = lambda topic: history.append(("unsub", topic))

    @contextmanager
    def session(*args, **kwargs):
        topic = "/minimal_vehicle/nav2/run_" + str(len(callbacks)) * 32 + "/cmd_vel"
        history.append(("start", topic))
        yield ns(pid=123), topic, (0.25, 0.25)
        assert drive.navigation is None
        history.append(("exit", topic))

    def future(value):
        f = asyncio.get_running_loop().create_future()
        f.set_result(value)
        return f

    def stamped():
        return ns(
            header=ns(frame_id="map"), pose=ns(position=ns(z=0.0), orientation=ns(x=0.0, y=0.0))
        )

    def send(goal):
        assert drive.navigation is None
        if hasattr(goal, "goal"):
            assert not goal.use_start and goal.planner_id == "GridBased"
            assert goal.goal.header.frame_id == "map"
            requests.append(goal.goal.pose.position.x)
            path = ns(header=ns(frame_id="map"), poses=[goal.goal])
            response = ns(status=6 if len(requests) == 1 else 4, result=ns(path=path))
        else:
            assert goal.pose.pose.position.x == 2.0
            if not callbacks:
                result = asyncio.get_running_loop().create_future()

                def cancel():
                    assert drive.navigation is None
                    assert history[-1][0] == "unsub"
                    history.append(("cancel", history[-1][1]))
                    result.set_result(ns(status=5))
                    return future(ns())

                return future(
                    ns(accepted=True, get_result_async=lambda: result, cancel_goal_async=cancel)
                )
            response = ns(status=4)
        return future(ns(accepted=True, get_result_async=lambda: future(response)))

    modules = ns(
        ComputePathToPose=ns(Goal=lambda: ns(goal=stamped())),
        NavigateToPose=ns(Goal=lambda: ns(pose=stamped())),
    )
    client = ns(server_is_ready=lambda: True, send_goal_async=send, destroy=lambda: None)
    monkeypatch.setitem(sys.modules, "nav2_msgs.action", modules)
    monkeypatch.setitem(sys.modules, "rclpy.action", ns(ActionClient=lambda *args: client))
    monkeypatch.setitem(sys.modules, "lifecycle_msgs.msg", ns(State=ns(PRIMARY_STATE_ACTIVE=3)))
    monkeypatch.setitem(sys.modules, "lifecycle_msgs.srv", ns(GetState=ns(Request=ns)))
    ros._node.create_client.return_value.call_async.side_effect = lambda request: future(
        ns(current_state=ns(id=3))
    )
    monkeypatch.setattr("minimal_vehicle.nav2.navigation_session", session)
    monkeypatch.setattr("minimal_vehicle.nav2._leader_exited", lambda process: False)
    target = RobotPosePayload(x=2.0, y=1.0, yaw=0.5)

    async def select(plan, tolerance, arrival):
        assert await plan(RobotPosePayload(x=1.0, y=1.0, yaw=0.5)) is None
        assert (await plan(target))[-1].x == 2.0
        assert not callbacks
        return target

    assert not await action.execute(target, lambda: bool(callbacks), lambda: None, select=select)
    assert await action.execute(target, lambda: False, lambda: None)
    assert requests == [1.0, 2.0]
    assert [name for name, _ in history] == [
        "start",
        "sub",
        "unsub",
        "cancel",
        "exit",
        "start",
        "sub",
        "unsub",
        "exit",
    ]
    assert history[1][1] != history[6][1]


def test_dimensions_and_fused_frame_gate_before_dependency_probe():
    from unittest.mock import patch

    from senior_contracts.snapshot import VehicleDimensions

    from minimal_vehicle.nav2 import _footprint, navigation_preflight

    config = SimpleNamespace(
        odom_frame="odom_combined", tf_topic="/tf", tf_static_topic="/tf_static"
    )
    dimensions = VehicleDimensions(length_m=0.6, width_m=0.4)
    import json

    assert json.loads(_footprint(dimensions))[2] == pytest.approx([0.33, 0.22])
    with patch("minimal_vehicle.nav2._installed_navigation") as inspect:
        assert navigation_preflight(config, None, "/selected") == "vehicle_dimensions_missing"
        config.odom_frame = "odom"
        assert (
            navigation_preflight(config, dimensions, "/selected")
            == "navigation_requires_odom_combined_frame"
        )
        inspect.assert_not_called()
        config.odom_frame = "odom_combined"
        inspect.side_effect = ImportError("missing plugin")
        assert "missing plugin" in navigation_preflight(config, dimensions, "/selected")


def test_selected_overlay_resources_and_plugin_binaries(tmp_path):
    import sys
    from pathlib import Path
    from unittest.mock import patch

    import yaml

    from minimal_vehicle.nav2 import _installed_navigation

    share = tmp_path / "share/senior_navigation"
    for resource in (
        "launch/navigation.launch.py",
        "config/nav2.yaml",
        "config/lattice_diff.json",
        "behavior_trees/navigate.xml",
        "behavior_trees/navigate_through_poses.xml",
    ):
        path = share / resource
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("")
    (share / "config/nav2.yaml").write_text(
        yaml.safe_dump(
            {
                "bt_navigator": {
                    "ros__parameters": {"plugin_lib_names": ["nav2_follow_path_action_bt_node"]}
                }
            }
        )
    )
    for name, executable in (
        ("nav2_controller", "controller_server"),
        ("nav2_planner", "planner_server"),
        ("nav2_bt_navigator", "bt_navigator"),
        ("nav2_lifecycle_manager", "lifecycle_manager"),
    ):
        path = tmp_path / "lib" / name / executable
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
        path.chmod(0o700)
    exports = {
        "nav2_controller": (
            "plugins.xml",
            "nav2_core",
            {
                "simple_progress_checker": [
                    ("nav2_controller::SimpleProgressChecker", None, "nav2_core::ProgressChecker")
                ],
                "simple_goal_checker": [
                    ("nav2_controller::SimpleGoalChecker", None, "nav2_core::GoalChecker")
                ],
            },
        ),
        "nav2_mppi_controller": (
            "mppic.xml",
            "nav2_core",
            {
                "mppi_controller": [
                    ("nav2_mppi_controller::MPPIController", None, "nav2_core::Controller")
                ],
            },
        ),
        "nav2_smac_planner": (
            "smac_planner_plugin.xml",
            "nav2_core",
            {
                "nav2_smac_planner": [
                    (
                        "nav2_smac_planner::SmacPlannerLattice",
                        "nav2_smac_planner/SmacPlannerLattice",
                        "nav2_core::GlobalPlanner",
                    )
                ],
            },
        ),
        "nav2_costmap_2d": (
            "costmap_plugins.xml",
            "nav2_costmap_2d",
            {
                "nav2_costmap_2d_core": [
                    ("nav2_costmap_2d::" + kind, None, "nav2_costmap_2d::Layer")
                    for kind in ("StaticLayer", "ObstacleLayer", "InflationLayer")
                ],
            },
        ),
        "senior_navigation": (
            "current_scan_layer.xml",
            "nav2_costmap_2d",
            {
                "senior_current_scan_layer": [
                    ("senior_navigation::BodyScanLayer", None, "nav2_costmap_2d::Layer")
                ]
            },
        ),
    }
    import xml.etree.ElementTree as ET

    binaries = []
    for name, (filename, base, libraries) in exports.items():
        index = (
            tmp_path / ("share/ament_index/resource_index/" + base + "__pluginlib__plugin") / name
        )
        index.parent.mkdir(parents=True, exist_ok=True)
        relative = "share/" + name + "/" + filename
        index.write_text(relative + "\n")
        xml = ET.Element("class_libraries")
        for library, entries in libraries.items():
            element = ET.SubElement(xml, "library", path=library)
            for plugin_type, alias, base_type in entries:
                attributes = dict(type=plugin_type, base_class_type=base_type)
                if alias is not None:
                    attributes["name"] = alias
                ET.SubElement(element, "class", attributes)
            binary = tmp_path / "lib" / ("lib" + library + ".so")
            binary.touch()
            binaries.append(str(binary))
        path = tmp_path / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        # Humble exports use both a library root and a class_libraries wrapper.
        ET.ElementTree(xml[0] if len(libraries) == 1 else xml).write(path)
    (tmp_path / "lib/libnav2_follow_path_action_bt_node.so").touch()
    modules = {
        "ament_index_python.packages": SimpleNamespace(get_package_prefix=lambda _: str(tmp_path)),
        "nav2_msgs.action": SimpleNamespace(),
        "nav2_common.launch": SimpleNamespace(),
        "rclpy.action": SimpleNamespace(),
    }
    import senior_navigation.parameters as parameters

    source = Path(__file__).resolve().parents[2] / "ros2/src/senior_navigation"
    with patch.object(parameters, "_package_share", return_value=source):
        generated = parameters.prepare_vehicle_parameters(
            tmp_path / "vehicle.yaml",
            map_topic="/minimal_vehicle/nav2/map",
            scan_topic="/lidar/body_scan",
            odom_topic="/odom_combined",
            map_frame="map",
            odom_frame="odom_combined",
            base_frame="base_link",
            footprint="[]",
        )
    data = yaml.safe_load(generated.read_text())
    assert data["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"]
    for role in ("global_costmap", "local_costmap"):
        layer = data[role][role]["ros__parameters"]["obstacle_layer"]
        assert layer["plugin"] == "senior_navigation::BodyScanLayer"
        assert layer["scan"]["topic"] == "/lidar/body_scan"
        assert layer["scan"]["marking"] and not layer["scan"]["clearing"]
        assert not layer["scan"]["inf_is_valid"]

    with (
        patch.dict(
            os.environ,
            SENIOR_TERRAIN_SWEEP="/lidar/terrain_sweep",
            SENIOR_TERRAIN_BRAKE_MPS2="0.45",
            SENIOR_TERRAIN_YAW_BRAKE_RPS2="0.6",
        ),
        patch.object(parameters, "_package_share", return_value=source),
    ):
        projected = parameters.prepare_vehicle_parameters(
            tmp_path / "terrain.yaml",
            map_topic="/minimal_vehicle/nav2/map",
            scan_topic="/lidar/body_scan",
            odom_topic="/odom_combined",
            map_frame="map",
            odom_frame="odom_combined",
            base_frame="base_footprint",
            footprint="[]",
            velocity_topic="/run/cmd_vel",
            command_timeout=0.25,
        )
    terrain = yaml.safe_load(projected.read_text())
    for role in ("global_costmap", "local_costmap"):
        layer = terrain[role][role]["ros__parameters"]["obstacle_layer"]
        assert layer["plugin"] == "senior_navigation::TerrainLayer"
        assert layer["scan_topic"] == "/terrain/risk"
    controller = terrain["controller_server"]["ros__parameters"]["FollowPath"]
    assert controller["plugin"] == "senior_navigation::TerrainController"
    assert terrain["local_costmap"]["local_costmap"]["ros__parameters"]["resolution"] == 0.05
    assert (controller["linear_brake"], controller["angular_brake"]) == (0.45, 0.6)
    assert controller["checked_topic"] == "/run/cmd_vel/checked"

    with (
        patch.dict(sys.modules, modules),
        patch.object(parameters, "__file__", str(tmp_path / "parameters.py")),
        patch("ctypes.CDLL") as load,
    ):
        _installed_navigation(tmp_path)
        assert [call.args[0] for call in load.call_args_list] == binaries + [
            str(tmp_path / "lib/libnav2_follow_path_action_bt_node.so")
        ]
        # An explicit alias wins over type, including when it hides a required class.
        xml = tmp_path / "share/nav2_controller/plugins.xml"
        tree = ET.parse(xml)
        entry = next(tree.getroot().iter("class"))
        entry.set("name", "other_alias")
        tree.write(xml)
        with pytest.raises(ValueError, match="missing plugin exports: nav2_controller"):
            _installed_navigation(tmp_path)
        entry.attrib.pop("name")
        tree.write(xml)
        binary = tmp_path / "lib/libsimple_goal_checker.so"
        binary.unlink()
        with pytest.raises(FileNotFoundError):
            _installed_navigation(tmp_path)
        binary.touch()
        load.side_effect = OSError("plugin dependency unavailable")
        with pytest.raises(OSError, match="plugin dependency unavailable"):
            _installed_navigation(tmp_path)
        load.side_effect = None
        (share / "behavior_trees/navigate.xml").unlink()
        with pytest.raises(ValueError, match="missing senior_navigation resource"):
            _installed_navigation(tmp_path)
        with pytest.raises(ValueError, match="outside selected overlay"):
            _installed_navigation(tmp_path / "other")


def test_navigation_tf_tracks_ekf_between_slow_slam_corrections():
    from minimal_vehicle.nav2_map import NavigationMap
    from minimal_vehicle.slam_io import SlamIO

    def stamp(ns):
        return SimpleNamespace(sec=1797511941, nanosec=ns)

    def transform(parent="odom_combined", child="base_footprint", ns=788725000):
        return SimpleNamespace(
            header=SimpleNamespace(frame_id=parent, stamp=stamp(ns)),
            child_frame_id=child,
            transform=SimpleNamespace(translation=SimpleNamespace(), rotation=SimpleNamespace()),
        )

    messages = []
    queued = []
    io = SlamIO.__new__(SlamIO)
    io.config = SimpleNamespace(
        map_frame="map", odom_frame="odom_combined", base_frame="base_footprint"
    )
    io.node = SimpleNamespace(
        create_publisher=lambda *_: SimpleNamespace(publish=messages.append),
        destroy_publisher=lambda _: None,
    )
    io.grid_type = io.grid_qos = None
    io.tf_message_type = SimpleNamespace
    io._transform_type = transform
    io.loop = SimpleNamespace(call_soon_threadsafe=lambda *args: queued.append(args))
    nav = NavigationMap(io)
    session = SimpleNamespace(
        _navigation=nav, alive=True, _recovering_pose=False, journal_poisoned=False
    )
    io._active = session

    def flush():
        while queued:
            callback, *args = queued.pop(0)
            callback(*args)

    def outputs():
        return [
            (tf.header.stamp.nanosec, tf.transform.translation.x)
            for message in messages
            for tf in message.transforms
        ]

    first = SimpleNamespace(x=1.0, y=0.0, yaw=0.0)
    corrected = SimpleNamespace(x=2.0, y=0.0, yaw=0.0)
    nav.publish_anchor(stamp(781831000), first, (1, 1))
    io._receive_dynamic_tf(SimpleNamespace(transforms=[transform()]))
    flush()
    assert outputs() == [(781831000, 1.0), (788725000, 1.0)]
    io._receive_dynamic_tf(messages[-1])
    assert not queued
    # A delayed correction is newer than SLAM's last sample, behind the EKF.
    nav.publish_anchor(stamp(784000000), corrected, (1, 2))
    nav.publish_anchor(stamp(783000000), first, (1, 3))
    io._receive_dynamic_tf(
        SimpleNamespace(
            transforms=[transform(ns=788725000), transform(ns=786000000), transform(ns=905186000)]
        )
    )
    flush()
    assert outputs() == [(781831000, 1.0), (788725000, 1.0), (905186000, 2.0)]
    io._receive_dynamic_tf(SimpleNamespace(transforms=[transform(ns=915000000)]))
    session._recovering_pose = True
    flush()
    assert len(messages) == 3
    session._recovering_pose = False
    io._receive_dynamic_tf(SimpleNamespace(transforms=[transform(ns=925000000)]))
    nav.close()
    session._navigation = NavigationMap(io)
    flush()
    assert len(messages) == 3
    # The replacement has its own time history and needs its own correction.
    io._receive_dynamic_tf(SimpleNamespace(transforms=[transform(ns=945000000)]))
    flush()
    assert len(messages) == 3
    session._navigation.publish_anchor(stamp(935000000), first)
    assert outputs()[3:] == [(935000000, 1.0), (945000000, 1.0)]
