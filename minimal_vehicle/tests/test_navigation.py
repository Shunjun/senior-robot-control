"""Offline wire and lifecycle tests; action double is not ROS acceptance evidence."""

import asyncio
import signal
import unittest
from types import SimpleNamespace as NS

from senior_contracts.mapping import MapRefPayload
from senior_contracts.snapshot import RobotPosePayload
from senior_contracts.wire import SnapshotEnvelope, serialize_envelope, validate_frame
from test_agent import frame

from minimal_vehicle.drive import ChassisLink, Drive, DriveConfig, Velocity
from minimal_vehicle.navigation import Navigation
from minimal_vehicle.protocol import ControlSession
from minimal_vehicle.raster import Geometry, Raster


def grid(width=100, *, unknown=False):
    geometry = Geometry(width, 100, 0.1, 0, 0, 0)
    return Raster.build(geometry, bytes([0 if unknown else 1]) * (width * 100), version=2)


class Action:
    def __init__(self):
        self.calls = []
        self.moves = asyncio.Queue()
        self.plans = []
        self.planning = asyncio.Event()
        self.release_plan = asyncio.Event()
        self.release_plan.set()
        self.dimensions = NS(length_m=0.5, width_m=0.5)
        self.outcome = True
        self.accept = asyncio.Event()
        self.finish = asyncio.Event()

    async def plan(self, target):
        self.plans.append(target)
        self.planning.set()
        await self.release_plan.wait()
        return [self.mapping.observation.pose, target]

    async def execute(self, target, stopped, accepted, *, select=None):
        if select:
            target = await select(self.plan, 0.25, 0.25)
            if target is None or stopped():
                return False
        self.calls.append(target)
        self.moves.put_nowait(target)
        while not self.accept.is_set() and not stopped():
            await asyncio.sleep(0)
        if stopped():
            return False
        accepted()
        while not self.finish.is_set() and not stopped():
            await asyncio.sleep(0)
        self.finish.clear()
        return self.outcome and not stopped()


class NavigationTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        self.mapping = NS(
            ref=MapRefPayload(map_id="map", reference_revision=1),
            generation="map:1",
            raster=grid(),
            observation=NS(source_id="slam", pose=RobotPosePayload(x=5.0, y=1.0, yaw=0.0)),
            home=(RobotPosePayload(x=2.0, y=3.0, yaw=0.0), 1),
        )
        self.action = Action()
        self.action.mapping = self.mapping
        self.navigation = Navigation(self.mapping, self.drive, self.action)
        self.session = ControlSession("robot", 5, self.drive, navigation=self.navigation)

    def goal(self, op="op", kind="navigation.goal", *, x=1.0, generation="map:1", yaw=0.0):
        body = dict(map_id="map", reference_revision=1, grid_id="grid", map_generation=generation)
        if kind == "navigation.goal":
            body.update(x=x, y=1.0, yaw=yaw)
        return self.session.receive(frame(kind, 1, dict(operation_id=op, body=body)))[0].payload

    async def asyncTearDown(self):
        await self.navigation.close()

    async def test_loss_cancels_even_with_cached_pose(self):
        self.assertTrue(self.goal().ok)
        self.action.accept.set()
        await asyncio.sleep(0)
        self.mapping.localization_block_reason = "localization_matching"
        self.navigation.map_changed()
        self.assertTrue(self.navigation.stopping)
        self.assertEqual(self.navigation.block_reason, "localization_matching")
        self.assertFalse(self.goal("other").ok)
        self.mapping.localization_block_reason = None
        await self.navigation.worker
        self.assertEqual(self.navigation.state.phase, "canceled")

    async def test_duplicate_disconnect_query_and_completion(self):
        self.assertTrue(self.goal().ok)
        self.assertTrue(self.goal().ok)
        await asyncio.sleep(0)
        self.assertEqual(len(self.action.calls), 1)
        self.session.close()
        self.assertFalse(self.navigation.stopping)
        self.action.accept.set()
        self.action.finish.set()
        await self.navigation.worker
        self.assertEqual(self.navigation.state.phase, "succeeded")
        session = ControlSession("robot", 6, self.drive, navigation=self.navigation)
        result = session.receive(
            frame("operation.query", 2, dict(operation_id="op", body={}), epoch=6)
        )[0].payload
        self.assertTrue(result.ok)
        self.assertEqual(len(self.action.calls), 1)

    async def test_manual_takeover_then_explicit_resume(self):
        self.goal()
        await asyncio.sleep(0)
        self.session.receive(frame("control.acquire", 2))
        await self.navigation.worker
        self.assertEqual(self.navigation.state.phase, "paused")
        self.session.receive(frame("control.release", 3))
        self.action.accept.set()
        payload = dict(
            request_id="resume",
            expected_version=self.navigation.state.version,
            task_id="op",
            action="resume",
        )
        result = self.session.receive(frame("task.execution.command", 4, payload))[0].payload
        self.assertTrue(result.ok)
        await asyncio.sleep(0)
        self.assertEqual(len(self.action.calls), 2)
        self.assertEqual(self.navigation.state.epoch, 2)

    async def test_chassis_disconnect_pauses_and_reconnect_requires_explicit_resume(self):
        self.drive.update_chassis_link(ChassisLink("first", True))
        self.drive.observe(5, 5)
        self.action.accept.set()
        self.assertTrue(self.goal().ok)
        original = await self.next_move()
        grant = self.drive.start_navigation()
        grant.receive(0.2, 0)
        self.assertEqual(self.drive.velocity, Velocity(0.2, 0))

        self.drive.update_chassis_link(ChassisLink("first", False))
        self.navigation.chassis_interrupted()
        self.assertFalse(grant.active)
        grant.receive(0.2, 0)
        self.assertEqual(self.drive.velocity, Velocity())
        await self.navigation.worker
        self.assertEqual(self.navigation.query("op")["phase"], "paused")
        self.assertEqual(self.navigation.block_reason, "chassis_serial_disconnected")
        disconnected = self.chassis_snapshot()
        self.assertEqual(disconnected.chassis_link, "disconnected")
        self.assertTrue(disconnected.chassis_paused)
        self.assertFalse(disconnected.navigation_ready)
        self.assertEqual(disconnected.vehicle_ui.task.task_id, "op")
        self.assertEqual(disconnected.vehicle_ui.task.phase, "paused")

        def resume(seq):
            payload = dict(
                request_id=f"resume-{seq}",
                expected_version=self.navigation.state.version,
                task_id="op",
                action="resume",
            )
            return self.session.receive(frame("task.execution.command", seq, payload))[0].payload

        self.assertFalse(resume(4).data.accepted)
        self.drive.update_chassis_link(ChassisLink("second", True))
        self.mapping.localization_block_reason = "localization_matching"
        self.navigation.map_changed()
        self.assertFalse(resume(5).data.accepted)
        self.assertTrue(self.navigation.chassis_paused)
        recovering = self.chassis_snapshot()
        self.assertEqual(recovering.chassis_link, "connected")
        self.assertTrue(recovering.chassis_paused)
        self.assertFalse(recovering.navigation_ready)
        self.assertEqual(recovering.navigation_block_reason, "localization_matching")
        self.assertEqual(self.action.calls, [original])
        self.mapping.localization_block_reason = None
        ready = self.chassis_snapshot()
        self.assertTrue(ready.navigation_ready)
        self.assertTrue(ready.chassis_paused)
        self.assertEqual(ready.execution_status, "paused")
        self.assertTrue(resume(6).data.accepted)
        self.assertEqual(await self.next_move(), original)
        self.assertEqual(self.navigation.state.task_id, "op")
        self.assertEqual(self.navigation.state.epoch, 2)
        self.assertFalse(self.navigation.chassis_paused)

    def chassis_snapshot(self):
        envelope = validate_frame(serialize_envelope(self.session.snapshot()), "robot")
        self.assertIsInstance(envelope, SnapshotEnvelope)
        return envelope.payload

    async def test_chassis_snapshot_distinguishes_disabled_and_waiting(self):
        self.assertEqual(self.chassis_snapshot().chassis_link, "disabled")
        self.drive.chassis_link = ChassisLink("", False)
        waiting = self.chassis_snapshot()
        self.assertEqual(waiting.chassis_link, "awaiting_status")
        self.assertFalse(waiting.chassis_paused)
        self.assertEqual(waiting.execution_status, "idle")
        self.drive.update_chassis_link(ChassisLink("first", False))
        self.drive.estop()
        stopped = self.chassis_snapshot()
        self.assertEqual(stopped.chassis_link, "disconnected")
        self.assertEqual(stopped.vehicle_ui.confirmed_estop_status, "software_latched")
        self.assertIn("estop_reset", stopped.vehicle_ui.allowed_actions)

    async def test_cancel_late_accept_and_switch_map(self):
        self.goal()
        await asyncio.sleep(0)
        self.navigation.stop("cancel")
        self.action.accept.set()
        await self.navigation.worker
        self.assertEqual(self.navigation.state.phase, "canceled")
        self.assertTrue(self.goal("next").ok)
        self.mapping.generation = "map:2"
        self.navigation.map_changed()
        await self.navigation.worker
        self.assertEqual(self.navigation.state.phase, "canceled")

    async def test_runtime_preflight_rejects_before_goal_acceptance(self):
        for reason in (
            "navigation_preflight_pending",
            "vehicle_dimensions_missing",
            "navigation_requires_odom_combined_frame",
            "navigation_dependencies_unavailable",
        ):
            self.action.block_reason = reason
            self.assertFalse(self.navigation.ready)
            self.assertEqual(self.navigation.block_reason, reason)
            snapshot = self.session.snapshot().payload
            self.assertFalse(snapshot.navigation_ready)
            self.assertEqual(snapshot.navigation_block_reason, reason)
            self.assertFalse(self.goal(reason).ok)
            self.assertIsNone(self.navigation.worker)
            self.assertEqual(self.action.calls, [])

    async def test_new_raster_and_target_outside_preview_do_not_block_submission(self):
        self.assertNotEqual(self.mapping.raster.grid_id, "grid")
        self.assertFalse(self.goal("wrong-selection", generation="map:0").ok)
        self.assertTrue(self.goal(x=12.0).ok)
        self.action.accept.set()
        first = await self.next_move()
        self.assertLess(first.x, 10)
        self.mapping.observation.pose = first
        self.mapping.raster = grid(110)
        self.action.finish.set()
        second = await self.next_move()
        self.assertTrue(first.x < second.x < 11)
        self.assertEqual(self.navigation.query("op")["completed"], [])
        self.mapping.raster = grid(130)
        final = await self.next_move()
        self.assertEqual(final.x, 12)
        self.action.finish.set()
        await self.navigation.worker
        self.assertEqual(self.navigation.query("op")["completed"], ["goal"])
        self.assertEqual(self.navigation.state.epoch, 1)
        self.assertEqual(self.navigation.status("op"), "succeeded")

    async def next_move(self):
        return await asyncio.wait_for(self.action.moves.get(), 2)

    async def test_unknown_in_grid_skips_planning(self):
        self.mapping.raster = grid(unknown=True)
        self.assertTrue(self.goal(yaw=0.75).ok)
        self.assertEqual(await self.next_move(), RobotPosePayload(x=1.0, y=1.0, yaw=0.75))
        self.assertFalse(self.action.plans)

    async def test_growth_during_motion_preserves_final_orientation(self):
        self.action.accept.set()
        self.goal(x=12.0, yaw=1.25)
        first = await self.next_move()
        self.mapping.raster = grid(110)
        await asyncio.sleep(0)
        self.assertEqual(self.action.calls, [first])
        self.mapping.raster = grid(130)
        self.assertEqual(await self.next_move(), RobotPosePayload(x=12.0, y=1.0, yaw=1.25))
        self.assertEqual(self.navigation.state.phase, "running")

    async def test_growth_during_plan_discards_late_path(self):
        self.action.release_plan.clear()
        self.goal(x=12.0, yaw=0.75)
        await asyncio.wait_for(self.action.planning.wait(), 2)
        self.mapping.raster = grid(130)
        self.action.release_plan.set()
        self.assertEqual(await self.next_move(), RobotPosePayload(x=12.0, y=1.0, yaw=0.75))
        self.assertEqual(len(self.action.plans), 1)
        self.assertEqual(len(self.action.calls), 1)

    async def test_unreachable_and_visited_openings_exhaust_without_oscillation(self):
        cells = bytearray([4]) * 10000
        for row in range(5, 15):
            cells[row * 100 : (row + 1) * 100] = bytes([1]) * 100

        def publish():
            self.mapping.raster = Raster.build(
                self.mapping.raster.geometry, bytes(cells), version=2
            )

        publish()
        self.action.accept.set()
        self.goal(x=12.0)
        a = await self.next_move()
        self.action.outcome = False
        cells[-1] = 0
        publish()
        self.action.finish.set()
        b = await self.next_move()
        self.assertLess(b.x, a.x)
        self.mapping.observation.pose = b
        cells[-2] = 0
        publish()
        self.action.outcome = True
        self.action.finish.set()
        await asyncio.wait_for(self.navigation.worker, 2)
        self.assertEqual(self.action.calls, [a, b])
        self.assertEqual(self.navigation.status("op"), "failed")
        self.assertIsNone(self.drive.navigation)

    async def test_loss_while_planning_fences_late_result(self):
        self.action.release_plan.clear()
        self.goal(x=12.0)
        await asyncio.wait_for(self.action.planning.wait(), 2)
        self.mapping.localization_block_reason = "localization_matching"
        self.navigation.map_changed()
        self.action.release_plan.set()
        await self.navigation.worker
        self.assertFalse(self.action.calls)
        self.assertIsNone(self.drive.navigation)
        self.assertEqual(self.navigation.state.phase, "canceled")

    async def test_return_home_captures_latest_value(self):
        self.assertNotEqual(self.mapping.raster.grid_id, "grid")
        self.mapping.home = (RobotPosePayload(x=4.0, y=5.0, yaw=1.0), 2)
        self.assertTrue(self.goal(kind="navigation.return_home").ok)
        await asyncio.sleep(0)
        self.assertEqual(self.action.calls[0].x, 4.0)
        self.assertEqual(self.action.calls[0].y, 5.0)


class Nav2BoundaryTests(unittest.IsolatedAsyncioTestCase):
    async def test_no_grant_before_acceptance_or_after_stop(self):
        from contextlib import contextmanager
        from unittest.mock import patch

        from minimal_vehicle.nav2 import Nav2Action

        sending = asyncio.get_running_loop().create_future()
        result = asyncio.get_running_loop().create_future()
        cancelled = []
        grants = []
        stopped = False

        def cancel():
            cancelled.append(True)
            result.set_result(NS(status=5))
            future = asyncio.get_running_loop().create_future()
            future.set_result(NS())
            return future

        handle = NS(accepted=True, get_result_async=lambda: result, cancel_goal_async=cancel)
        client = NS(
            server_is_ready=lambda: True, send_goal_async=lambda _: sending, destroy=lambda: None
        )
        pose = NS(header=NS(), pose=NS(position=NS(), orientation=NS()))
        modules = {
            "nav2_msgs.action": NS(NavigateToPose=NS(Goal=lambda: NS(pose=pose))),
            "rclpy.action": NS(ActionClient=lambda *args: client),
        }

        @contextmanager
        def session(*args, **kwargs):
            yield NS(pid=123), "/private", None

        @contextmanager
        def output(*args):
            grants.append(True)
            yield None

        drive = NS(revoke_navigation=lambda: None)
        ros = NS(
            _node=NS(get_clock=lambda: NS(now=lambda: NS(to_msg=lambda: NS()))),
            navigation_output=output,
        )
        action = Nav2Action(
            ros,
            drive,
            NS(map_frame="map"),
            dimensions=None,
            overlay=None,
        )
        self.assertEqual(action.options["scan_topic"], "/lidar/body_scan")
        self.assertEqual(action.options["odom_topic"], "/odom_combined")
        with (
            patch.dict("sys.modules", modules),
            patch("minimal_vehicle.nav2.navigation_session", session),
            patch.object(action, "_active", return_value=True),
            patch("minimal_vehicle.nav2._leader_exited", return_value=False),
        ):
            task = asyncio.create_task(
                action.execute(NS(x=1.0, y=1.0, yaw=0.0), lambda: stopped, lambda: None)
            )
            while not hasattr(pose.header, "frame_id"):
                await asyncio.sleep(0)
            self.assertEqual(grants, [])
            stopped = True
            sending.set_result(handle)
            self.assertFalse(await task)
            self.assertEqual(grants, [])
            self.assertEqual(cancelled, [True])
            stopped = False
            result = asyncio.get_running_loop().create_future()
            result.set_result(NS(status=4))
            self.assertTrue(
                await action.execute(NS(x=1.0, y=1.0, yaw=0.0), lambda: stopped, lambda: None)
            )
            self.assertEqual(grants, [True])

    async def test_unconfirmed_cleanup_never_acknowledges_or_resumes(self):
        from unittest.mock import patch

        from senior_contracts.tasks import TaskExecutionCommandPayload

        from minimal_vehicle.nav2 import Nav2CleanupError

        case = NavigationTests()
        case.setUp()

        async def fail(*args):
            raise Nav2CleanupError("unconfirmed group")

        with patch.object(case.action, "execute", fail):
            case.goal()
            await case.navigation.worker
        nav = case.navigation
        self.assertTrue(nav.blocked)
        self.assertEqual(nav.state.phase, "revoking")
        pending = nav.state.pending
        nav.stop("cancel")
        self.assertIsNotNone(nav.state.pending)
        self.assertEqual(nav.state.phase, "revoking")
        self.assertFalse(nav.ready)
        self.assertIsNone(
            nav.command(
                TaskExecutionCommandPayload(
                    request_id="resume",
                    expected_version=nav.state.version,
                    task_id="op",
                    action="resume",
                )
            )
        )
        self.assertEqual(pending.kind, "revoke")
        self.assertEqual(nav.view().allowed_actions, [])

    def test_launch_coordinates_normal_shutdown_without_group_interrupt(self):
        from unittest.mock import Mock, patch

        from minimal_vehicle.nav2 import _close_group

        process = NS(pid=123, wait=Mock(return_value=0))
        leader = NS(group=123, zombie=False)
        child = NS(group=123, zombie=False)

        def interrupt(pid, sig):
            self.assertEqual((pid, sig), (123, signal.SIGINT))
            leader.zombie = True

        def finish_child(_):
            process.wait.assert_not_called()
            child.zombie = True

        with (
            patch(
                "vehicle_core.owned_processes.collect_process_table",
                return_value={123: leader, 124: child},
            ),
            patch("minimal_vehicle.nav2.os.kill", side_effect=interrupt) as notify,
            patch("minimal_vehicle.nav2.os.killpg") as group,
            patch("minimal_vehicle.nav2.time.sleep", side_effect=finish_child),
        ):
            _close_group(process)
        notify.assert_called_once_with(123, signal.SIGINT)
        group.assert_not_called()
        self.assertTrue(child.zombie)
        process.wait.assert_called_once()

    def test_stuck_launch_or_surviving_child_requires_verified_group_exit(self):
        from unittest.mock import patch

        from minimal_vehicle.nav2 import Nav2CleanupError, _close_group

        process = NS(pid=123, wait=lambda **kwargs: self.fail("must not reap unconfirmed group"))
        rows = {
            123: NS(group=123, zombie=True),
            124: NS(group=123, zombie=False),
            999: NS(group=999, zombie=False),
        }
        for exited in (True, False):
            rows[123].zombie = exited
            with (
                self.subTest(leader_exited=exited),
                patch("vehicle_core.owned_processes.collect_process_table", return_value=rows),
                patch("minimal_vehicle.nav2.os.kill") as notify,
                patch("minimal_vehicle.nav2.os.killpg") as kill,
                patch("minimal_vehicle.nav2.time.monotonic", side_effect=range(100)),
                patch("minimal_vehicle.nav2.time.sleep"),
            ):
                with self.assertRaises(Nav2CleanupError):
                    _close_group(process)
                if exited:
                    notify.assert_not_called()
                else:
                    notify.assert_called_once_with(123, signal.SIGINT)
                self.assertEqual(
                    [call.args for call in kill.call_args_list],
                    [(123, signal.SIGTERM), (123, signal.SIGKILL)],
                )

        with (
            patch(
                "vehicle_core.owned_processes.collect_process_table",
                return_value={123: NS(group=999, zombie=False)},
            ),
            patch("minimal_vehicle.nav2.os.kill") as notify,
            patch("minimal_vehicle.nav2.os.killpg") as kill,
        ):
            with self.assertRaises(Nav2CleanupError):
                _close_group(process)
            notify.assert_not_called()
            kill.assert_not_called()
