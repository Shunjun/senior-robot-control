"""Private classified display and real native v3 cut -> existing paired storage."""

import asyncio
import json
import math
import os
import sqlite3
import tempfile
import unittest
from array import array
from collections import deque
from hashlib import sha256
from pathlib import Path
from struct import pack, unpack_from
from types import SimpleNamespace as NS
from unittest.mock import patch

from senior_contracts.mapping import MapRefPayload
from senior_contracts.snapshot import RobotPosePayload

from minimal_vehicle.map_storage import MapStorage, Receipt, graph_files
from minimal_vehicle.mapping import Mapping
from minimal_vehicle.native.humble.fixture import _assert_sweep_fields
from minimal_vehicle.nav2_map import MAP_TOPIC
from minimal_vehicle.raster import CellDisplay, Geometry, Raster, cell_raster, decode_cell_display
from minimal_vehicle.slam_io import SealedObservations, SlamError, SlamIO, SlamSession
from minimal_vehicle.stable_checkpoint import RECORD_HEADER, FixedCapture, observation_metadata


def display_packet(cells, *, revision=1, resolution=0.03):
    return pack(
        "<8sIQQIIdddd", b"MVCELLS\0", 1, 7, revision, len(cells), 1, resolution, 0.0, 0.0, 0.0
    ) + bytes(cells)


class CellDisplayTests(unittest.TestCase):
    def test_dual_navigation_preserves_wall_candidate_and_edge(self):
        from minimal_vehicle.frontier import Frontier
        from minimal_vehicle.nav2_map import occupancy

        packet = bytearray(display_packet([0x14, 0x13, 0x10, 0x31, 0x22, 0]))
        packet[8] = 2
        display = decode_cell_display(bytes(packet))
        front = Frontier(cell_raster(display), NS(length_m=0.01, width_m=0.01))
        self.assertEqual(front.cells.tolist(), [[4, 3, 1, 4, 4, 0]])
        self.assertEqual(list(occupancy(display)), [100, 100, 0, 100, 100, -1])

    def test_candidate_only_change_has_distinct_typed_tile_identity(self):
        before = cell_raster(decode_cell_display(display_packet([0, 1, 2, 0, 4])))
        after = cell_raster(
            decode_cell_display(display_packet([0, 1, 2, 3, 4], revision=2)), before
        )
        self.assertNotEqual(before.grid_id, after.grid_id)
        self.assertEqual(after.tiles, (bytes([0, 1, 2, 3, 4]),))
        manifest = after.manifest("robot", MapRefPayload(map_id="map", reference_revision=0))
        self.assertEqual(manifest.raster_version, 2)
        # Identical numeric bytes may mean probabilities to the historical reader.
        occupancy = Raster.build(after.geometry, bytes([0, 1, 2, 3, 4]))
        self.assertNotEqual(occupancy.grid_id, after.grid_id)

    def test_private_envelope_rejects_wrong_version_scale_and_cells(self):
        for payload in (
            display_packet([0, 5]),
            display_packet([0], resolution=0.05),
            display_packet([0])[:-1],
            b"bad-magic" + display_packet([0])[9:],
        ):
            with self.subTest(payload=payload[:16]), self.assertRaises(ValueError):
                decode_cell_display(payload)


class NativeCellSessionTests(unittest.IsolatedAsyncioTestCase):
    def session(self, mode):
        session = SlamSession.__new__(SlamSession)
        session._closed = False
        session._process = NS(returncode=None)
        session.cell_owner = mode
        session.latest = NS(data="stock pixels")
        session.stable_grid = None
        session.display_changed = None
        session.fixed_hint = None
        session.restored_fixed = None
        session._forwarding = True
        session._map_from_odom = None
        session.first_pose = None
        session._live_after_ns = None
        session.pending_serialization = None
        session.journal_owner = None
        session.journal_poisoned = False
        session._io = NS(
            native=True,
            active=None,
            loop=asyncio.get_running_loop(),
            config=NS(service_timeout=0.1),
            pause_type=NS(Request=lambda: NS()),
            serialize_type=NS(Request=lambda **kw: NS(**kw)),
        )
        session._pause, session._serialize = object(), object()
        session._map_seen = asyncio.Event()
        session.wakes = []
        session._changed = lambda: session.wakes.append(True)
        return session

    def test_compensated_wire_fields_preserve_float_bits_and_sequence_order(self):
        class Message(NS):
            def get_fields_and_field_types(self):
                return vars(self)

        def sample(bits=0x7FF8000000000001, bucket=0x7FC00001):
            ranges = array("f")
            ranges.frombytes(pack("=II", bucket, 0x80000000))
            nan = unpack_from("=d", pack("=Q", bits))[0]
            return Message(
                raw=Message(circle=7, echoes=[0, 1]),
                beams=[Message(x=-0.0), Message(x=nan)],
                projection=Message(ranges=ranges),
            )

        original = sample()
        _assert_sweep_fields(original, sample())
        changed = sample()
        changed.beams[0].x = 0.0
        reordered = sample()
        reordered.raw.echoes.reverse()
        truncated = sample()
        truncated.beams.pop()
        zero = sample()
        zero.projection.ranges[1] = 0.0
        for other in (
            changed,
            reordered,
            truncated,
            zero,
            sample(bits=0x7FF8000000000002),
            sample(bucket=0x7FC00002),
        ):
            with self.subTest(other=other), self.assertRaises(AssertionError):
                _assert_sweep_fields(original, other)

    def test_raw_scan_is_only_a_legacy_witness_and_preview_targets_current_session(self):
        io = SlamIO.__new__(SlamIO)
        io.native = True
        io._passive_scans = deque(maxlen=4)
        seen = []
        io._active = NS(
            _attempt="",
            _recovering_pose=False,
            observe_preview=lambda msg, received: seen.append(msg),
        )
        from minimal_vehicle.drive import Drive, DriveConfig
        from minimal_vehicle.ros_io import ScanSectors, observe_scan
        from minimal_vehicle.telemetry import Telemetry

        drive = Drive(DriveConfig(0.4, 1, 0.5, 1.5, 0.3), lambda _: None)
        drive.set_input(1, 0, "high")
        raw = NS(
            header=NS(frame_id="laser", stamp=NS(sec=7, nanosec=0)),
            angle_min=0,
            angle_increment=0.1,
            range_min=0.08,
            range_max=5,
            ranges=[0.1],
        )
        observe_scan(drive, Telemetry(), ScanSectors(0, 0.4, 0.4), raw)
        io.raw_witness(raw)
        self.assertEqual(drive.velocity.linear, 0)
        self.assertFalse(seen)
        io._preview = deque(maxlen=1)
        io._receive_preview(NS())
        io._receive_preview(raw)
        io.consume_preview()
        self.assertEqual(seen, [raw])
        io._receive_preview(raw)
        io.active._attempt = "next"
        io.consume_preview()
        io._receive_preview(raw)
        io._active = NS(_attempt="next", observe_preview=lambda msg, received: seen.append(msg))
        io.consume_preview()
        self.assertEqual(seen, [raw])
        self.assertIs(io._passive_scans[-1][1], raw)
        self.assertEqual(drive.front_m, 0.1)
        self.assertEqual(drive.velocity.linear, 0)

    def navigation_io(self):
        io = SlamIO.__new__(SlamIO)
        io._active = None
        io.native = False
        io.loop = asyncio.get_running_loop()
        io.config = NS(map_frame="world", odom_frame="odom", base_frame="base")
        io.grid_qos = object()
        io.grid_type = lambda: NS(header=NS(), info=NS(origin=NS(position=NS(), orientation=NS())))
        io._transform_type = lambda: NS(header=NS(), transform=NS(translation=NS(), rotation=NS()))
        io.tf_message_type = NS
        publishers = {}

        def create_publisher(kind, topic, qos):
            messages = []
            publisher = NS(topic=topic, qos=qos, publish=messages.append, messages=messages)
            publishers[topic] = publisher
            return publisher

        io.node = NS(
            create_publisher=create_publisher,
            destroy_publisher=lambda publisher: publishers.pop(publisher.topic),
            get_clock=lambda: NS(now=lambda: NS(to_msg=lambda: io.now)),
        )
        io.now = 1
        return io, publishers

    async def test_reanchor_keeps_pose_during_gap_until_native_loss(self):
        io, publishers = self.navigation_io()
        io.native = True
        io.config.service_timeout = 2
        io.odom_transform = lambda *_: NS(translation=NS(x=0, y=0), rotation=NS(x=0, y=0, z=0, w=1))
        io.latest_transform = lambda *_: None
        io._time_type = lambda nanoseconds: NS(
            to_msg=lambda: NS(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)
        )
        session = self.session(True)
        session._io = io
        session._match_input = asyncio.Event()
        session._cell_seen = asyncio.Event()
        session._journal_identity = ("room", 9)
        session.journal_owner = "stream"
        decisions = []
        io.string_type = NS
        session._input_control = NS(publish=lambda msg: decisions.append(msg.data))
        session.suspend()
        io.active = session
        session._store_cells(decode_cell_display(display_packet([4])))
        self.assertEqual(publishers, {})
        attempt = "a" * 32
        calls = []
        seen = []
        lost = []

        async def command(op, fields):
            calls.append(op)
            self.assertEqual(fields["attempt"], attempt)
            self.assertFalse(session._forwarding)
            self.assertIsNone(session.observation)
            self.assertEqual(publishers, {})
            state = dict(
                attempt=attempt,
                mode="matching",
                poisoned=False,
                owner_id="stream",
                map_id="room",
                content_generation=9,
                assigned=23,
                completed=23,
            )
            if op == "begin_match":
                self.assertEqual(fields["seed"], [2.0, 1.0, 0.3])
            if op == "match_sweep":
                self.assertEqual(fields, {"attempt": attempt})
                n = calls.count("match_sweep")
                state.update(match_status="confirming")
                if n == 3:
                    state.update(
                        match_status="confirmed",
                        handoff_id=attempt,
                        handoff_stamp_ns=5_000_000_003,
                        map_from_odom=[2.1, 1.2, 0.25],
                    )
            if op == "activate_match":
                state.update(mode="live", active_handoff=attempt, graph=7, display=2)
                asyncio.get_running_loop().call_soon(
                    session._store_cells, decode_cell_display(display_packet([1], revision=2))
                )
            if op != "activate_match" and len(calls) <= 3:
                session._receive_fixed(
                    NS(data=json.dumps(dict(kind="match_ready", attempt=attempt)))
                )
            return state

        session._journal_command = command
        session.localization_lost = lambda owner: (lost.append(owner), owner.suspend())
        with patch("minimal_vehicle.slam_io.time.time_ns", return_value=5_950_000_000):
            self.assertTrue(
                await session.match(
                    attempt, RobotPosePayload(x=2, y=1, yaw=0.3), lambda: seen.append(True)
                )
            )
        self.assertEqual(len(seen), 2)
        self.assertEqual(decisions, ["pause", "live:" + attempt])
        self.assertTrue(session._forwarding)
        self.assertEqual(session.observation.pose.x, 2.1)
        self.assertEqual(len(publishers["/tf"].messages), 1)
        self.assertEqual(list(publishers[MAP_TOPIC].messages[0].data), [0])
        event = dict(
            kind="scan",
            attempt=attempt,
            cell_owner=True,
            graph_sequence=7,
            display_revision=2,
            evidence_revision=24,
            stamp_ns=5_010_000_000,
            hit_count=30,
            map_from_odom=[2.2, 0, 0],
        )
        with patch("minimal_vehicle.slam_io.time.time_ns", return_value=5_950_000_000):
            session._receive_fixed(NS(data=json.dumps(event)))
            await asyncio.sleep(0)
            self.assertEqual(session.observation.pose.x, 2.2)
            event.update(hit_count=0, map_from_odom=[99, 0, 0])
            for i in range(5):
                # Occluded scans and corrections cannot replace the accepted anchor.
                event.update(evidence_revision=25 + i, stamp_ns=5_900_000_000 + i)
                for kind in ("scan", "graph_correction"):
                    event["kind"] = kind
                    session._receive_fixed(NS(data=json.dumps(event)))
                await asyncio.sleep(0)
                self.assertEqual(session.observation.pose.x, 2.2)
            self.assertEqual(len(publishers["/tf"].messages), 2)
        await asyncio.sleep(1.1)
        self.assertEqual(lost, [])
        self.assertTrue(session._forwarding)
        self.assertEqual(session.observation.pose.x, 2.2)
        self.assertIsNotNone(session._map_from_odom)
        loss = dict(kind="localization_lost", attempt=attempt)
        session._receive_fixed(NS(data=json.dumps(loss)))
        await asyncio.sleep(0)
        self.assertEqual(lost, [session])
        self.assertFalse(session._forwarding)
        self.assertIsNone(session.observation)
        self.assertIsNone(session._map_from_odom)
        event.update(kind="scan", hit_count=30)
        with patch("minimal_vehicle.slam_io.time.time_ns", return_value=5_950_000_000):
            session._receive_fixed(NS(data=json.dumps(event)))
            await asyncio.sleep(0)
        self.assertIsNone(session.observation)
        self.assertFalse(publishers)

    async def test_local_correction_is_replaced_by_graph_anchor(self):
        io, publishers = self.navigation_io()
        io.native = True
        io._time_type = lambda nanoseconds: NS(
            to_msg=lambda: NS(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)
        )
        io.odom_transform = lambda *_: NS(translation=NS(x=1, y=0), rotation=NS(x=0, y=0, z=0, w=1))
        io.latest_transform = lambda *_: None
        session = self.session(True)
        session._io = io
        session._source_id = "current"
        session._attempt = "live"
        session._recovering_pose = False
        session._scan = None
        session.journal_owner = "stream"
        session.localization_lost = lambda _: self.fail("unexpected search")
        io.active = session
        session._store_cells(decode_cell_display(display_packet([4])))
        writer = publishers["/tf"]
        event = dict(
            kind="local_correction",
            journal_owner_id="stream",
            attempt="live",
            cell_owner=True,
            graph_sequence=7,
            display_revision=1,
            evidence_revision=6,
            hit_count=40,
            stamp_ns=5_000_000_000,
            map_from_odom=[2, 0, 0],
        )

        async def send(**overrides):
            session._receive_fixed(NS(data=json.dumps(event | overrides)))
            await asyncio.sleep(0)

        with patch("minimal_vehicle.slam_io.time.time_ns", return_value=5_200_000_000):
            await send(attempt="old")
            await send(journal_owner_id="old")
            await send(stamp_ns=4_000_000_000)
            await send(display_revision=0)
            self.assertFalse(writer.messages)
            await send()
            await send()
            self.assertEqual(len(writer.messages), 1)
            self.assertEqual(session.observation.pose.x, 3)
            self.assertEqual(writer.messages[0].transforms[0].header.stamp.sec, 5)
            self.assertIsNone(session.fixed_hint)
            await send(
                kind="graph_correction",
                graph_sequence=8,
                display_revision=2,
                map_from_odom=[3, 0, 0],
            )
            self.assertEqual(session.observation.pose.x, 3)
            session._store_cells(CellDisplay(8, 2, session.stable_grid.geometry, bytes([4])))
            self.assertEqual(session.observation.pose.x, 4)
            await send(
                kind="scan",
                graph_sequence=8,
                display_revision=2,
                evidence_revision=7,
                stamp_ns=5_100_000_000,
                map_from_odom=[4, 0, 0],
            )
            await send()
            self.assertEqual(session.observation.pose.x, 5)
            self.assertEqual(len(writer.messages), 3)
            self.assertEqual(writer.messages[-1].transforms[0].transform.translation.x, 4)
            self.assertEqual(session._attempt, "live")

    async def test_native_loss_only_revokes_the_live_attempt(self):
        session = self.session(True)
        session._io.active = session
        session._attempt = "current"
        lost = []
        session.localization_lost = lambda owner: (lost.append(owner), owner.suspend())
        for attempt in ("old", "current", "current"):
            event = dict(kind="localization_lost", attempt=attempt)
            session._receive_fixed(NS(data=json.dumps(event)))
            await asyncio.sleep(0)
            self.assertEqual(lost, [] if attempt == "old" else [session])
        self.assertFalse(session._forwarding)

    async def test_live_cells_retain_new_wall_without_refresh(self):
        io, publishers = self.navigation_io()
        session = self.session(True)
        session._io = io
        geometry = Geometry(3, 2, 0.03, -4.0, 8.0, math.pi / 2)
        first = CellDisplay(7, 1, geometry, bytes([0, 1, 2, 3, 4, 1]))
        session._store_cells(first)
        self.assertFalse(publishers)
        io.active = session
        writer = publishers[MAP_TOPIC]
        self.assertIs(writer.qos, io.grid_qos)
        self.assertEqual(list(writer.messages[0].data), [-1, 0, 0, 100, 100, 0])
        session._store_cells(CellDisplay(7, 2, geometry, bytes([0, 1, 2, 3, 4, 3])))
        io.now += 365 * 86400
        session._store_cells(first)
        self.assertEqual(len(writer.messages), 2)
        grid = publishers[MAP_TOPIC].messages[-1]
        self.assertEqual(list(grid.data), [-1, 0, 0, 100, 100, 100])
        self.assertEqual(grid.header.frame_id, "world")
        self.assertEqual((grid.info.width, grid.info.height, grid.info.resolution), (3, 2, 0.03))
        origin = grid.info.origin
        self.assertEqual((origin.position.x, origin.position.y), (-4, 8))
        self.assertAlmostEqual(origin.orientation.z, math.sqrt(0.5))
        self.assertAlmostEqual(origin.orientation.w, math.sqrt(0.5))

    async def test_exact_pose_and_switch_discard_queued_source(self):
        io, publishers = self.navigation_io()
        session = self.session(True)
        session._io = io
        session._recovering_pose = False
        session._source_id = "old"
        session.observation = None
        io.active = session
        session._store_cells(decode_cell_display(display_packet([1])))
        writer = publishers["/tf"]
        stamp = NS(sec=5, nanosec=9)
        identity = NS(x=0, y=0, z=0, w=1)
        pose = NS(position=NS(x=3, y=4), orientation=NS(x=0, y=0, z=1, w=1))
        message = NS(header=NS(frame_id="world", stamp=stamp), pose=NS(pose=pose))
        io.odom_transform = lambda *_: None
        session._receive_pose(message)
        await asyncio.sleep(0)
        self.assertFalse(writer.messages)

        def odometry(frame, at):
            self.assertEqual((frame, at), ("base", stamp))
            return NS(translation=NS(x=1, y=0), rotation=identity)

        io.odom_transform = odometry
        session._update_anchor()
        await asyncio.sleep(0)
        transform = writer.messages[0].transforms[0]
        self.assertEqual((transform.header.frame_id, transform.child_frame_id), ("world", "odom"))
        self.assertIs(transform.header.stamp, stamp)
        self.assertAlmostEqual(transform.transform.translation.x, 3)
        self.assertAlmostEqual(transform.transform.translation.y, 3)
        self.assertAlmostEqual(transform.transform.rotation.z, math.sqrt(0.5))
        io.native = True
        io._time_type = lambda nanoseconds: NS(
            to_msg=lambda: NS(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)
        )
        io.latest_transform = lambda *_: None
        session._scan = None

        def corrected(graph, evidence, revision, x):
            event = dict(
                kind="graph_correction",
                cell_owner=True,
                graph_sequence=graph,
                display_revision=revision,
                evidence_revision=evidence,
                stamp_ns=5_000_000_009,
                map_from_odom=[x, 0, 0],
            )
            session._receive_fixed(NS(data=json.dumps(event)))

        corrected(8, 3, 2, 9)
        await asyncio.sleep(0)
        self.assertEqual(len(writer.messages), 1)
        grid = session.stable_grid
        session._store_cells(CellDisplay(8, 2, grid.geometry, bytes([4])))
        self.assertEqual(session.observation.pose.x, 10)
        self.assertEqual(session.first_pose.x, 3)
        self.assertEqual(writer.messages[-1].transforms[0].header.stamp, stamp)
        self.assertEqual(writer.messages[-1].transforms[0].transform.translation.x, 9)
        corrected(8, 3, 2, 100)
        corrected(7, 4, 1, 100)
        await asyncio.sleep(0)
        self.assertEqual(len(writer.messages), 2)
        self.assertEqual(session.observation.pose.x, 10)
        corrected(8, 4, 2, 11)
        await asyncio.sleep(0)
        self.assertEqual(session.observation.pose.x, 12)
        self.assertEqual(len(writer.messages), 3)
        corrected(8, 5, 2, 15)
        io.native = False
        stamp = NS(sec=6, nanosec=0)
        message.header.stamp = stamp
        session._receive_pose(message)
        session._update_anchor()
        new = self.session(True)
        new._io = io
        io.active = new
        self.assertFalse(publishers)
        new._store_cells(decode_cell_display(display_packet([0])))
        session._store_cells(decode_cell_display(display_packet([4], revision=2)))
        await asyncio.sleep(0)
        self.assertEqual(len(writer.messages), 3)
        self.assertFalse(publishers["/tf"].messages)
        self.assertEqual(list(publishers[MAP_TOPIC].messages[-1].data), [-1])

    @unittest.skipUnless(
        os.getenv("MV_NATIVE_RESTORE_FIXTURE"), "requires a recorded ROS scan and extrinsic"
    )
    async def test_passive_stationary_clock_odom_and_lidar_qualification(self):
        packet = json.loads(
            (Path(os.environ["MV_NATIVE_RESTORE_FIXTURE"]) / "durable-batch.json").read_bytes()
        )
        last = packet["records"][-1]
        record = bytes.fromhex(last["payload_hex"])
        meta = observation_metadata(record, last["sequence"])
        old_stamp, old_steady = meta["source_stamp_ns"], meta["sampled_steady_ns"]
        _, _, _, m, n, _, _ = RECORD_HEADER.unpack_from(record)
        scan_cdr = record[RECORD_HEADER.size + m : RECORD_HEADER.size + m + n]

        def stamp(ns):
            return NS(sec=ns // 10**9, nanosec=ns % 10**9)

        def ros_text(raw, offset):
            (size,) = unpack_from("<I", raw, offset)
            return raw[offset + 4 : offset + 3 + size].decode(), (offset + 4 + size + 3) // 4 * 4

        frame, rest = ros_text(scan_cdr, 12)
        low, high, step, _, _, rmin, rmax, count = unpack_from("<7fI", scan_cdr, rest)
        ranges = unpack_from(f"<{count}f", scan_cdr, rest + 32)

        def scan(ns, values):
            return NS(
                header=NS(stamp=stamp(ns), frame_id=frame),
                ranges=values,
                angle_min=low,
                angle_max=high,
                angle_increment=step,
                range_min=rmin,
                range_max=rmax,
            )

        saved = scan(old_stamp, ranges)
        mount_cdr = bytes.fromhex(meta["base_laser_cdr_hex"])
        parent, offset = ros_text(mount_cdr, 12)
        child, _ = ros_text(mount_cdr, offset)
        x, y, z, qx, qy, qz, qw = unpack_from("<7d", mount_cdr, len(mount_cdr) - 56)
        mount = NS(translation=NS(x=x, y=y, z=z), rotation=NS(x=qx, y=qy, z=qz, w=qw))
        archived_mount = NS(header=NS(frame_id=parent), child_frame_id=child, transform=mount)

        def deserialize(raw, kind):
            self.assertEqual(raw, scan_cdr if kind == "scan" else mount_cdr)
            return saved if kind == "scan" else archived_mount

        for case in (
            "same",
            "local_yaw",
            "large_yaw",
            "moved",
            "reset",
            "reboot",
            "clock_jump",
            "no_exact_tf",
        ):
            with self.subTest(case=case):
                io = SlamIO.__new__(SlamIO)
                io.config = NS(odom_frame="odom", base_frame=parent, service_timeout=0.12)
                io.scan_type, io._transform_type = "scan", lambda: NS(header=NS())
                io._serialize_message = lambda message: repr(message).encode()
                witnesses = []

                async def qualify(frames, stamp_ns, base, witnesses=witnesses):
                    self.assertEqual(len(frames), 2)
                    self.assertLess(frames[0]["steady_ns"], frames[1]["steady_ns"])
                    self.assertTrue(all(f["scan"] and f["odom"] and f["mount"] for f in frames))
                    witnesses.extend(frames)

                io._qualify_recovery = qualify
                io._deserialize_message = deserialize
                io._time_type = NS(from_msg=lambda msg: msg)
                io._transform = lambda *_: mount
                raw_x, raw_y, _ = meta["raw_odom"]
                yaw = meta["raw_odom"][2] + {"local_yaw": 0.0358123, "large_yaw": 0.08}.get(case, 0)
                base = NS(
                    translation=NS(x=0.0 if case == "reset" else raw_x, y=raw_y, z=0),
                    rotation=NS(x=0, y=0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
                )
                transform = None if case == "no_exact_tf" else base
                io.odom_transform = lambda *_, transform=transform: transform
                io._passive_scans = []
                clock = NS(elapsed=2_000_000_000)
                clocks = NS(
                    CLOCK_BOOTTIME=7,
                    monotonic_ns=lambda clock=clock: old_steady + clock.elapsed,
                    time_ns=lambda clock=clock: old_stamp + clock.elapsed,
                    clock_gettime_ns=lambda _, clock=clock, reboot=case == "reboot": (
                        10 if reboot else old_steady + clock.elapsed
                    ),
                )
                with patch("minimal_vehicle.slam_io.time", clocks):
                    task = asyncio.create_task(io.confirm_continuation(record, last["sequence"]))
                    await asyncio.sleep(0)
                    for increment in (50_000_000, 100_000_000):
                        now = clock.elapsed + increment
                        values = [r + 1 for r in ranges] if case == "moved" else ranges
                        source = old_stamp + now + (1_000_000_000 if case == "clock_jump" else 0)
                        io._passive_scans.append((old_steady + now, scan(source, values)))
                    clock.elapsed += 100_000_000
                    if case in ("same", "local_yaw"):
                        self.assertEqual(await task, old_stamp + clock.elapsed)
                        self.assertEqual(len(witnesses), 2)
                    else:
                        with self.assertRaises(SlamError):
                            await task

    async def test_rejection_event_does_not_publish_pose_or_lose_owner(self):
        session = self.session(None)
        session._receive_fixed(
            NS(
                data=json.dumps(
                    dict(
                        kind="journal_rejected",
                        journal_owner_id="owner",
                        cell_owner=True,
                        journal_poisoned=False,
                        journal_completed=1,
                    )
                )
            )
        )
        await asyncio.sleep(0)
        session.require_clean_journal()
        self.assertEqual(session.journal_owner, "owner")
        self.assertIsNone(session.fixed_hint)
        self.assertIsNone(session.first_pose)
        self.assertEqual(session.wakes, [])

    async def test_terminal_poison_before_scan_hint_is_latched(self):
        session = self.session(None)
        for kind in ("journal_failed", "journal_processed"):
            session._receive_fixed(
                NS(
                    data=json.dumps(
                        dict(
                            kind=kind,
                            journal_owner_id="owner",
                            cell_owner=True,
                            journal_poisoned=kind == "journal_failed",
                            journal_completed=1,
                        )
                    )
                )
            )
        await asyncio.sleep(0)
        self.assertTrue(session.cell_owner)
        self.assertTrue(session.journal_poisoned)
        self.assertIsNone(session.fixed_hint)
        self.assertEqual(len(session.wakes), 1)
        with self.assertRaises(SlamError):
            session.require_clean_journal()

    @staticmethod
    def sealed_source(sequence, **values):
        data = dict(
            source_stamp_ns=100,
            source="driver",
            circle=42,
            prediction_source="ekf",
            prediction_version=13,
            algorithm_version=1,
            sensor_frame="laser",
            body_frame="body",
            projection_bins=900,
            installation_hex="00" * 60,
            laser_frame="mv_circle_end_projection",
            continuation={},
        )
        data.update(values)
        meta = json.dumps(data).encode()
        raw = RECORD_HEADER.pack(b"MVOBSRC\0", 3, sequence, len(meta), 1, 1, 1) + meta + b"abc"
        return raw + sha256(raw).digest()

    def test_bridge_source_has_an_explicit_format_and_bounded_predecessor(self):
        bridge = dict(
            id="a" * 32,
            previous="",
            parent="b" * 64,
            witness_sha256="c" * 64,
            through=8,
            stamp_ns=99,
            pose=[0.12, -0.18, -0.036],
        )

        record = self.sealed_source(9, continuation=dict(bridge=bridge))
        self.assertEqual(observation_metadata(record, 9)["continuation"]["bridge"], bridge)
        with self.assertRaises(ValueError):
            observation_metadata(record[:8] + pack("<I", 2) + record[12:], 9)
        for invalid in (dict(bridge, through=9), dict(bridge, witness_sha256="wrong")):
            with self.assertRaises(ValueError):
                observation_metadata(self.sealed_source(9, continuation=dict(bridge=invalid)), 9)

    def test_sealed_batch_validates_source_length_and_hash(self):
        owner = "00000000-0000-4000-8000-000000000001"
        payload = self.sealed_source(1, owner_id=owner, fixed_status=0, legacy=False)
        digest = sha256(pack("<QI", 1, len(payload)) + payload).hexdigest()
        data = dict(
            version=1,
            owner_id=owner,
            first_sequence=1,
            last_sequence=1,
            batch_sha256=digest,
            records=[dict(sequence=1, payload_hex=payload.hex())],
        )
        self.assertEqual(SealedObservations.decode(json.dumps(data)).records, (payload,))
        for change in (
            {"batch_sha256": "0" * 64},
            {"last_sequence": 2},
            {"records": [dict(sequence=2, payload_hex=payload.hex())]},
            {"records": [dict(sequence=1, payload_hex=(payload + b"a").hex())]},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                SealedObservations.decode(json.dumps(data | change))

    async def test_unidentified_fresh_owner_ignores_stock_save_signal(self):
        session = self.session(None)
        session._store_grid(session.latest)
        self.assertEqual(session.wakes, [])
        session._store_owner(True)
        session._store_grid(session.latest)
        self.assertEqual(session.wakes, [])
        display = decode_cell_display(display_packet([0, 1, 2, 3, 4], revision=4))
        session._store_cells(display)
        session._store_cells(decode_cell_display(display_packet([0, 1, 2, 0, 4], revision=3)))
        self.assertIs(session.stable_grid, display)
        self.assertEqual(session.wakes, [])

    async def test_missing_cell_receipt_fails_without_stock_two_map_wait(self):
        session = self.session(True)
        session.fixed_hint = ("owner", 7, 4)

        class NoMapWait:
            def clear(self):
                raise AssertionError("fresh cell owner entered historical two-map wait")

        session._map_seen = NoMapWait()

        loop = asyncio.get_running_loop()
        pending = loop.create_future()
        entered = asyncio.Event()
        pauses = []

        def pause(request):
            pauses.append(request)
            result = loop.create_future()
            result.set_result(NS(status=True))
            return result

        def serialize(request):
            entered.set()
            return pending

        def client(call):
            return NS(
                service_is_ready=lambda: True,
                call_async=call,
                remove_pending_request=lambda _: None,
            )

        session._pause = client(pause)
        session._serialize = client(serialize)
        published = []
        session._scan = None
        session._publisher = None
        session._input_control = NS(publish=published.append)
        with tempfile.TemporaryDirectory() as root, self.assertRaises(SlamError):
            saving = asyncio.create_task(session.checkpoint(Path(root) / "cut"))
            await asyncio.wait_for(entered.wait(), 1)
            session.observe_preview("during capture", 1.0)
            pending.set_result(NS(result=0, RESULT_SUCCESS=0))
            await saving
        self.assertEqual(published, [])
        self.assertEqual(session._scan.message, "during capture")
        self.assertEqual(pauses, [])
        self.assertTrue(session._forwarding)

    async def test_timeout_keeps_one_native_capture_until_actual_reply(self):
        session = self.session(True)
        session.fixed_hint = ("owner", 7, 4)
        session.first_pose = RobotPosePayload(x=0, y=0, yaw=0)
        loop = asyncio.get_running_loop()
        calls = []

        def start(request):
            pending = loop.create_future()
            calls.append((Path(request.filename), pending))
            return pending

        def pause(request):
            pending = loop.create_future()
            pending.set_result(NS(status=True))
            return pending

        session._pause = NS(
            service_is_ready=lambda: True, call_async=pause, remove_pending_request=lambda _: None
        )
        session._serialize = NS(
            service_is_ready=lambda: True, call_async=start, remove_pending_request=lambda _: None
        )
        session._io.config.service_timeout = 0.01
        with tempfile.TemporaryDirectory() as root:
            storage = MapStorage(Path(root))
            storage.open()
            catalog = storage.change("a", Receipt("a", "a", 1), create=("a", "First"))
            mapping = Mapping(storage, NS(active=None, native=False), catalog)
            mapping._select(catalog, session, None)
            with self.assertLogs("minimal_vehicle.mapping", level="ERROR") as logged:
                await mapping._save_latest()
            self.assertIn("native capture timed out", logged.output[0])
            abandoned, pending = calls[0]
            self.assertTrue(abandoned.parent.is_dir())
            with self.assertRaises(SlamError):
                await session.checkpoint(Path(root) / "second")
            self.assertEqual(len(calls), 1)
            # A late SDK reply may still write to its unique prefix after selection changes.
            catalog = storage.change("b", Receipt("b", "b", 2), create=("b", "Second"))
            replacement = self.session(True)
            mapping._select(catalog, replacement, None)
            self.assertIsNone(mapping._save_timer)
            graph_files(abandoned)[0].write_bytes(b"late graph")
            pending.set_result(NS(result=0, RESULT_SUCCESS=0))
            for _ in range(4):
                await asyncio.sleep(0)
            self.assertFalse(abandoned.parent.exists())
            await mapping._save_latest()
            self.assertIsNone(mapping._saved_fixed)
            self.assertTrue(
                all(entry.checkpoint_id is None for entry in storage.open().entries.values())
            )
            with self.assertRaisesRegex(SlamError, "timed out"):
                await session.checkpoint(Path(root) / "third")
            self.assertEqual(len(calls), 2)
            calls[1][1].set_exception(RuntimeError("client lost the reply"))
            for _ in range(4):
                await asyncio.sleep(0)
            self.assertIsNotNone(session.pending_serialization)
            session._process.returncode = 1
            session._process.wait = lambda: asyncio.sleep(0)
            await session._watch_exit()
            await asyncio.sleep(0)
            self.assertIsNone(session.pending_serialization)

    async def test_historical_stock_owner_keeps_original_map_wait(self):
        session = self.session(False)

        class MapWait:
            count = 0

            def clear(self):
                pass

            async def wait(self):
                self.count += 1

        session._map_seen = MapWait()

        async def call(client, request):
            return NS(status=True) if client is session._pause else NS(result=0, RESULT_SUCCESS=0)

        session._call = call
        with tempfile.TemporaryDirectory() as root:
            captured = await session.checkpoint(Path(root) / "cut")
        self.assertIs(captured, session.latest)
        self.assertEqual(session._map_seen.count, 2)

    async def test_cell_receipt_wakes_only_for_durable_high_water(self):
        session = self.session(None)
        event = dict(
            kind="scan",
            fixed=True,
            cell_owner=True,
            reference_generation="owner",
            graph_sequence=7,
            evidence_revision=10,
            persistent_revision=4,
        )
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertTrue(session.cell_owner)
        self.assertEqual(session.fixed_hint, ("owner", 7, 4))
        self.assertEqual(len(session.wakes), 1)
        event["evidence_revision"] = 11
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(len(session.wakes), 1)
        event.update(evidence_revision=12, persistent_revision=5)
        session._receive_fixed(NS(data=json.dumps(event)))
        await asyncio.sleep(0)
        self.assertEqual(len(session.wakes), 2)

    async def test_historical_fixed_changes_keep_sdk_map_coalescing(self):
        session = self.session(False)
        session._store_fixed(("old-owner", 1, 1))
        session._store_fixed(("old-owner", 1, 2))
        self.assertEqual(len(session.wakes), 1)
        session._store_grid(session.latest)
        self.assertEqual(len(session.wakes), 2)


@unittest.skipUnless(
    os.getenv("MV_CELL_CUT"), "requires an explicitly generated current native v3 cut"
)
class NativeCellCaptureTests(unittest.TestCase):
    def test_native_dual_checkpoint_and_live_display(self):
        source = Path(os.environ["MV_CELL_CUT"] + "-dual")
        live = decode_cell_display(source.with_suffix(".display").read_bytes())
        self.assertEqual(live.depth[-1], 3)
        payload = source.with_suffix(".fixed").read_bytes()
        with tempfile.TemporaryDirectory() as root:
            prefix = Path(root) / "cut"
            graph, scans = graph_files(prefix)
            graph.write_bytes(b"graph")
            scans.write_bytes(b"scans")
            pixels = payload[-len(live.cells) :]
            prefix.with_suffix(".fixed").write_bytes(payload)
            prefix.with_suffix(".fixed-grid").write_bytes(pixels)
            prefix.with_suffix(".fixed-proof").write_bytes(
                b"".join(sha256(data).digest() for data in (payload, b"graph", b"scans", pixels))
            )
            capture = FixedCapture.read(prefix)
            self.assertEqual(capture.raster.depth_view().tobytes(), live.depth)
            self.assertNotIn(3, capture.raster.cells_view().tobytes())
            storage = MapStorage(Path(root))
            storage.open()
            storage.change("map", Receipt("create", "create", 1), create=("map", "Depth"))
            storage.save_fixed(
                "map",
                capture.raster,
                prefix,
                capture.fixed,
                expected_generation=1,
                expected_checkpoint_id=None,
            )
            saved = storage.read_checkpoint("map")
            restored = saved.fixed.restore_raster(expected_grid_id=saved.grid_id)
            self.assertEqual(restored.grid_id, saved.grid_id)
            with self.assertRaises(ValueError):
                saved.fixed.restore_raster(expected_grid_id="other")
            archive = next(
                path for path in Path(root).rglob("*.fixed") if path != prefix.with_suffix(".fixed")
            )
            archive.write_bytes(payload[:-1] + bytes([payload[-1] ^ 0x10]))
            with self.assertRaises(ValueError):
                storage.read_checkpoint("map")

    def test_native_same_cut_installs_v3_pair_and_rejects_candidate_archive(self):
        source = Path(os.environ["MV_CELL_CUT"])
        live = decode_cell_display(source.with_suffix(".display").read_bytes())
        self.assertIn(3, live.cells)
        self.assertNotIn(4, live.cells)
        self.assertEqual(cell_raster(live).version, 2)
        with tempfile.TemporaryDirectory() as root:
            prefix = Path(root) / "cut"
            payload = source.with_suffix(".fixed").read_bytes()
            pixels = source.with_suffix(".fixed-grid").read_bytes()
            self.assertTrue({1, 2, 4}.issubset(pixels))
            graph, scans = graph_files(prefix)
            graph.write_bytes(b"owner-supplied SDK graph fixture")
            scans.write_bytes(b"owner-supplied SDK scan data fixture")
            prefix.with_suffix(".fixed").write_bytes(payload)
            prefix.with_suffix(".fixed-grid").write_bytes(pixels)

            def receipt():
                prefix.with_suffix(".fixed-proof").write_bytes(
                    b"".join(
                        sha256(p.read_bytes()).digest()
                        for p in (
                            prefix.with_suffix(".fixed"),
                            graph,
                            scans,
                            prefix.with_suffix(".fixed-grid"),
                        )
                    )
                )

            receipt()
            capture = FixedCapture.read(prefix)
            self.assertEqual(capture.raster.geometry.resolution, 0.03)
            self.assertEqual(capture.raster.version, 2)
            storage = MapStorage(Path(root) / "storage")
            storage.open()
            catalog = storage.change(
                "map", Receipt("create", "create", 1), create=("map", "Cell map")
            )
            wrong = bytearray(pixels)
            wrong[0] = 3
            with self.assertRaises(ValueError):
                storage.save_fixed(
                    "map",
                    Raster.build(capture.raster.geometry, wrong, version=2),
                    prefix,
                    capture.fixed,
                    expected_generation=catalog.generation,
                    expected_checkpoint_id=None,
                )
            wrong[0] = 1
            with self.assertRaises(ValueError):
                storage.save_fixed(
                    "map",
                    Raster.build(capture.raster.geometry, wrong, version=2),
                    prefix,
                    capture.fixed,
                    expected_generation=catalog.generation,
                    expected_checkpoint_id=None,
                )
            self.assertIsNone(storage.open().entries["map"].checkpoint_id)
            storage.save_fixed(
                "map",
                capture.raster,
                prefix,
                capture.fixed,
                expected_generation=catalog.generation,
                expected_checkpoint_id=None,
            )
            restored = storage.read_checkpoint("map")
            self.assertEqual(restored.fixed.payload, payload)
            self.assertEqual(restored.grid_id, capture.raster.grid_id)
            with storage._connect(write=True) as db:
                db.execute("""CREATE TRIGGER reject_cell_install
                              BEFORE UPDATE OF checkpoint_key ON maps
                              BEGIN SELECT RAISE(ABORT, 'fixture cell install failure'); END""")
            with self.assertRaises(sqlite3.IntegrityError):
                storage.save_fixed(
                    "map",
                    capture.raster,
                    prefix,
                    capture.fixed,
                    expected_generation=catalog.generation,
                    expected_checkpoint_id=restored.checkpoint_id,
                )
            self.assertEqual(storage.read_checkpoint("map"), restored)
            malformed = bytearray(payload)
            malformed[8:12] = pack("<I", 2)  # 3cm bytes can never masquerade as v2/5cm.
            prefix.with_suffix(".fixed").write_bytes(malformed)
            receipt()
            with self.assertRaises(ValueError):
                FixedCapture.read(prefix)
            prefix.with_suffix(".fixed").write_bytes(payload)
            # All hashes still agree, but a C class may never enter the durable cut.
            candidate = bytearray(pixels)
            candidate[0] = 3
            prefix.with_suffix(".fixed-grid").write_bytes(candidate)
            receipt()
            with self.assertRaises(ValueError):
                FixedCapture.read(prefix)


if __name__ == "__main__":
    unittest.main()
