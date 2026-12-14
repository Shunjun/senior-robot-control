"""Exercise the candidate on an externally isolated Humble ROS domain."""

import json
import math
import shutil
import subprocess
import sys
import tempfile
import time
from array import array
from contextlib import ExitStack, closing, suppress
from hashlib import sha256
from itertools import pairwise
from pathlib import Path
from struct import pack, unpack_from
from types import SimpleNamespace as NS
from uuid import uuid4


def fixed_cut(prefix):
    payload, graph, data, pixels = [
        Path(prefix + ext).read_bytes() for ext in (".fixed", ".posegraph", ".data", ".fixed-grid")
    ]
    assert all((payload, graph, data, pixels))
    receipt = b"".join(sha256(content).digest() for content in (payload, graph, data, pixels))
    assert Path(prefix + ".fixed-proof").read_bytes() == receipt
    magic, version, size, _ = unpack_from("<8sIQQ", payload)
    assert magic == b"MVFIXED\0" and version in (1, 2, 3) and size == len(payload)
    offset = 28
    fields = []
    for _ in range(2):
        (length,) = unpack_from("<I", payload, offset)
        offset += 4
        fields.append(payload[offset : offset + length].decode())
        offset += length
    resolution, _, _, left, bottom, right, top, _, evidence, _, _ = unpack_from(
        "<ddd4q4Q", payload, offset
    )
    assert resolution == (0.03 if version == 3 else 0.05)
    assert version != 3 or 3 not in pixels
    assert len(pixels) == (right - left) * (top - bottom) and 0 in pixels
    return fields[1], evidence, pixels


def main(binary):
    # The wrapper supplies a loopback-only namespace and dedicated ROS domain.
    if not Path(binary).is_file():
        raise SystemExit(f"candidate executable missing: {binary}")

    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph
    from std_msgs.msg import String, UInt8MultiArray
    from tf2_msgs.msg import TFMessage
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    def run(
        prefix,
        saved,
        legacy=False,
        wall_episode=False,
        moving=False,
        inferred_episode=False,
        full_room=False,
        second_view=False,
    ):
        namespace = f"/mv_slam_{uuid4().hex}"
        tf_args = [
            "-r",
            f"/tf:={namespace}/tf",
            "-r",
            f"/tf_static:={namespace}/tf_static",
        ]
        args = [binary, "--ros-args", "-r", f"__ns:={namespace}", *tf_args]
        parameters = {
            "scan_topic": f"{namespace}/scan",
            "map_name": f"{namespace}/map",
            "base_frame": "base_link",
            "odom_frame": "odom",
            "map_frame": "map",
            "minimum_time_interval": 0.0,
            "minimum_travel_distance": 0.2,
            "minimum_travel_heading": 0.2,
            "transform_publish_period": 0.05,
            "transform_timeout": 0.5,
            "map_update_interval": 0.2,
            "do_loop_closing": "false",
            "use_map_saver": "false",
        }
        for key, value in parameters.items():
            args.extend(("-p", f"{key}:={value}"))
        process = subprocess.Popen(args)
        rclpy.init()
        node = rclpy.create_node("humble_stable_fixture", cli_args=["--ros-args", *tf_args])
        scanner = node.create_publisher(
            LaserScan, parameters["scan_topic"], qos_profile_sensor_data
        )
        static_tf = StaticTransformBroadcaster(node)
        dynamic_tf = TransformBroadcaster(node)
        observations = []
        poses = set()
        transforms = set()
        map_transforms = {}
        rasters = []
        stock_grids = []

        def stamp_ns(stamp):
            return stamp.sec * 10**9 + stamp.nanosec

        def on_tf(message):
            transforms.update(
                stamp_ns(tf.header.stamp)
                for tf in message.transforms
                if tf.header.frame_id == "map" and tf.child_frame_id == "odom"
            )
            map_transforms.update(
                (stamp_ns(tf.header.stamp), tf.transform)
                for tf in message.transforms
                if tf.header.frame_id == "map" and tf.child_frame_id == "odom"
            )

        node.create_subscription(
            String,
            f"{namespace}/stable_observation",
            lambda msg: observations.append(json.loads(msg.data)),
            10,
        )
        node.create_subscription(
            PoseWithCovarianceStamped,
            f"{namespace}/pose",
            lambda msg: poses.add(stamp_ns(msg.header.stamp)),
            10,
        )
        node.create_subscription(TFMessage, "/tf", on_tf, 10)
        node.create_subscription(
            OccupancyGrid,
            f"{namespace}/stable_map",
            rasters.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def on_cells(message):
            raw = bytes(message.data)
            magic, version, graph, revision, width, height, resolution, x, y, yaw = unpack_from(
                "<8sIQQIIdddd", raw
            )
            assert magic == b"MVCELLS\0" and version == 1 and resolution == 0.03 and yaw == 0
            assert len(raw) == 68 + width * height and all(c <= 4 for c in raw[68:])
            rasters.append(
                NS(
                    cell_revision=revision,
                    graph_sequence=graph,
                    info=NS(
                        width=width,
                        height=height,
                        resolution=resolution,
                        origin=NS(position=NS(x=x, y=y)),
                    ),
                    data=array("b", raw[68:]),
                )
            )

        node.create_subscription(
            UInt8MultiArray,
            f"{namespace}/stable_cells_v1",
            on_cells,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        node.create_subscription(
            OccupancyGrid,
            parameters["map_name"],
            stock_grids.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def wait_for(predicate, label, timeout=8.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if predicate():
                    return
                assert process.poll() is None, f"{label}: process exited {process.returncode}"
                rclpy.spin_once(node, timeout_sec=0.03)
            assert predicate(), label

        def spin_for(duration):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)

        def transform(parent, child, stamp, x, yaw=0.0):
            message = TransformStamped()
            message.header.frame_id, message.child_frame_id = parent, child
            message.header.stamp = stamp
            message.transform.translation.x = x
            message.transform.rotation.z = math.sin(yaw / 2)
            message.transform.rotation.w = math.cos(yaw / 2)
            return message

        def service(service_type, name, request):
            client = node.create_client(service_type, f"{namespace}/slam_toolbox/{name}")
            assert client.wait_for_service(timeout_sec=6.0), name
            pending = client.call_async(request)
            wait_for(pending.done, name)
            return pending.result()

        def room_scan(x, target_x=None):
            msg = LaserScan()
            msg.header.frame_id = "probe_laser"
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.angle_min = -math.pi
            msg.angle_increment = 2 * math.pi / 360
            msg.angle_max = msg.angle_min + 359 * msg.angle_increment
            msg.range_min, msg.range_max = 0.05, 15.0
            msg.time_increment, msg.scan_time = 0.001, 0.5
            for i in range(360):
                angle = msg.angle_min + i * msg.angle_increment
                dx, dy = math.cos(angle), math.sin(angle)
                a = ((5.0 if dx > 0 else -3.0) - (x + 0.15)) / dx if dx else math.inf
                b = (4.0 if dy > 0 else -2.0) / dy if dy else math.inf
                distance = min(a, b)
                if target_x is not None:
                    # This control has two isolated surfaces of different
                    # lengths: a fixed long wall and the translating patch.
                    # Other beams are invalid, preserving both contours rather
                    # than changing the room perimeter through occlusion.
                    if full_room:
                        target = (target_x - (x + 0.15)) / dx if dx > 0 else math.inf
                        if target > 0 and abs(target * dy) <= 0.3:
                            distance = min(distance, target)
                    elif abs(angle) <= 0.07:
                        distance = (target_x - (x + 0.15)) / dx
                    elif not full_room and not math.radians(10) <= angle <= math.radians(30):
                        distance = math.nan
                msg.ranges.append(distance)
            return msg

        def send_scan(x):
            msg = room_scan(x)
            stamp = stamp_ns(msg.header.stamp)
            scanner.publish(msg)
            spin_for(0.20)
            dynamic_tf.sendTransform(transform("odom", "base_link", msg.header.stamp, x))
            wait_for(
                lambda: any(row.get("stamp_ns") == stamp for row in observations),
                f"stable observation for {stamp}",
            )
            row = next(entry for entry in observations if entry.get("stamp_ns") == stamp)
            assert row["beam_count"] == row["hit_count"] == 360, row
            assert row["geometry"] == "none", row
            spin_for(0.31)
            return row

        def raster_for(row):
            stamp = row["raster_stamp_ns"]

            def matches(grid):
                if row.get("cell_owner"):
                    return (
                        getattr(grid, "cell_revision", None),
                        getattr(grid, "graph_sequence", None),
                    ) == (row["display_revision"], row["graph_sequence"])
                return hasattr(grid, "header") and stamp_ns(grid.header.stamp) == stamp

            wait_for(
                lambda: any(matches(grid) for grid in rasters),
                f"stable raster for {stamp}",
            )
            return next(grid for grid in rasters if matches(grid))

        def check_raster(row):
            grid = raster_for(row)
            assert grid.info.width > 1 and 0 in grid.data
            return array("b", grid.data).tobytes()

        def check_tf(rows):
            expected = {row["stamp_ns"] + 500_000_000 for row in rows}
            wait_for(lambda: expected.issubset(transforms), "map-to-odom TF from all scans")

        def check_long_wall():
            # Keep the original slow filter/restore scenario separate. Prepare
            # exact-stamp TF first and send independent scans at 10 Hz. Wall
            # evidence no longer discards its window for a delivery pause.
            send_scan(0.0)
            stamps = []
            for index in range(14):
                start = time.monotonic()
                msg = room_scan(0.0, 2.0 + 0.12 * index if moving else None)
                stamps.append(stamp_ns(msg.header.stamp))
                dynamic_tf.sendTransform(transform("odom", "base_link", msg.header.stamp, 0.0))
                spin_for(0.015)
                scanner.publish(msg)
                spin_for(max(0.0, 0.1 - (time.monotonic() - start)))
            assert all(a < b for a, b in pairwise(stamps)), stamps
            wait_for(
                lambda: set(stamps).issubset({row.get("stamp_ns") for row in observations}),
                "all fast wall scans consumed",
            )
            row = next(row for row in observations if row.get("stamp_ns") == stamps[-1])
            check_raster(row)
            grid = raster_for(row)

            def pixel(x, y):
                column = math.floor((x - grid.info.origin.position.x) / grid.info.resolution)
                line = math.floor((y - grid.info.origin.position.y) / grid.info.resolution)
                # A probe outside the finite published extent is unknown;
                # it cannot satisfy a candidate/stable assertion below.
                if not (0 <= column < grid.info.width and 0 <= line < grid.info.height):
                    return 0
                return grid.data[line * grid.info.width + column]

            if full_room:
                # Same complete perimeter and 0.6 m translating patch as the
                # original failing episode. At x=2..3.56 it occludes only
                # -9..9 degrees; probes at 10..28 degrees remain visible.
                for index in range(14):
                    x = 2.0 + 0.12 * index
                    assert all(pixel(x, y) not in (3, 4) for y in (-0.2, 0.0, 0.2)), (
                        x,
                        row,
                    )
                assert any(
                    pixel(-3.0 + dx, -3.15 * math.tan(math.radians(10)) + dy) == 3
                    for dx in (-0.025, 0.0, 0.025)
                    for dy in (-0.025, 0.0, 0.025)
                ), row
                print(
                    "FULL_ROOM_CONTROL_VERIFIED moving_trail_clear=yes left_wall_candidate=yes",
                    flush=True,
                )

            # Probe actual sampled endpoints across a long, unobstructed wall.
            # Gaps between one-degree rays are not occupied measurements.
            for angle in (10, 17, 23, 28):
                y = 4.85 * math.tan(math.radians(angle))
                assert any(
                    pixel(x, y + offset) == 3
                    for x in (4.95, 5.0, 5.05)
                    for offset in (-0.025, 0.0, 0.025)
                ), (y, row)
            if moving:
                for index in range(14):
                    x = 2.0 + 0.12 * index
                    assert all(pixel(x, y) not in (3, 4) for y in (-0.2, 0.0, 0.2)), (
                        x,
                        row,
                    )
            live_pixels = check_raster(row)
            assert 4 not in live_pixels, "single origin created stable evidence"
            request = SerializePoseGraph.Request(filename=prefix)
            assert service(SerializePoseGraph, "serialize_map", request).result == 0
            digest, evidence, saved_pixels = fixed_cut(prefix)
            assert (digest, evidence) == (
                row["anchor_digest"],
                row["evidence_revision"],
            )
            assert 3 in live_pixels and 3 not in saved_pixels
            assert len(live_pixels) == len(saved_pixels)
            assert all(a == b for a, b in zip(live_pixels, saved_pixels, strict=True) if a != 3)
            print(
                "LONG_WALL_CANDIDATE_VERIFIED",
                {"moving": moving, "stamps": stamps, "cut": row},
                flush=True,
            )
            if not second_view:
                raster_start, observation_start = len(rasters), len(observations)
                request = DeserializePoseGraph.Request(filename=prefix)
                request.match_type = request.START_AT_FIRST_NODE
                service(DeserializePoseGraph, "deserialize_map", request)
                wait_for(
                    lambda: (
                        len(rasters) > raster_start
                        and any(r["kind"] == "restore" for r in observations[observation_start:])
                    ),
                    "candidate cut restored without runtime tickets",
                )
                assert array("b", rasters[-1].data).tobytes() == saved_pixels
                assert 3 not in rasters[-1].data
                print("CANDIDATE_CUT_RESTORE_VERIFIED", flush=True)
            if second_view:
                for _ in range(14):
                    start = time.monotonic()
                    msg = room_scan(0.8)
                    stamp = stamp_ns(msg.header.stamp)
                    dynamic_tf.sendTransform(transform("odom", "base_link", msg.header.stamp, 0.8))
                    spin_for(0.015)
                    scanner.publish(msg)
                    wait_for(
                        lambda stamp=stamp: any(
                            entry.get("stamp_ns") == stamp for entry in observations
                        ),
                        "second origin scan",
                    )
                    spin_for(max(0.0, 0.1 - (time.monotonic() - start)))
                row = next(entry for entry in observations if entry.get("stamp_ns") == stamp)
                assert 4 in check_raster(row), row
                print("SECOND_ORIGIN_STABLE_VERIFIED", row, flush=True)
                stable_prefix = prefix + "-stable"
                request = SerializePoseGraph.Request(filename=stable_prefix)
                assert service(SerializePoseGraph, "serialize_map", request).result == 0
                digest, evidence, stable_pixels = fixed_cut(stable_prefix)
                assert (digest, evidence) == (
                    row["anchor_digest"],
                    row["evidence_revision"],
                )
                assert 4 in stable_pixels and 3 not in stable_pixels
                raster_start, observation_start = len(rasters), len(observations)
                request = DeserializePoseGraph.Request(filename=stable_prefix)
                request.match_type = request.START_AT_FIRST_NODE
                service(DeserializePoseGraph, "deserialize_map", request)
                wait_for(
                    lambda: (
                        len(rasters) > raster_start
                        and any(r["kind"] == "restore" for r in observations[observation_start:])
                    ),
                    "stable cell cut restored",
                )
                assert array("b", rasters[-1].data).tobytes() == stable_pixels
                assert 4 in rasters[-1].data and 3 not in rasters[-1].data
                print("SECOND_ORIGIN_STABLE_CUT_RESTORE_VERIFIED", flush=True)

        def check_inferred_tail():
            if saved is not None:
                request = DeserializePoseGraph.Request(filename=prefix)
                request.match_type = request.START_AT_FIRST_NODE
                service(DeserializePoseGraph, "deserialize_map", request)
                assert Path(prefix + ".restored").read_text() == "fixed"
            basis_row = send_scan(0.0)  # Establish the SDK basis using the original room.
            sensor_yaw = 0.0
            probe_origin = (0.15, 0.0)
            # Use the actual float32 LaserScan direction, including its side
            # of the y=0 cell boundary.
            nominal_angle = array("f", [-math.pi])[0] + 180 * array("f", [2 * math.pi / 360])[0]
            probe_angle = nominal_angle

            def pulse(distance):
                start = time.monotonic()
                msg = room_scan(0.0)
                msg.ranges = [math.nan] * 360
                msg.ranges[180] = distance
                stamp = stamp_ns(msg.header.stamp)
                dynamic_tf.sendTransform(
                    transform("odom", "base_link", msg.header.stamp, 0.0, sensor_yaw)
                )
                spin_for(0.015)
                scanner.publish(msg)
                wait_for(
                    lambda: any(row.get("stamp_ns") == stamp for row in observations),
                    "inferred pulse",
                )
                spin_for(max(0.0, 0.1 - (time.monotonic() - start)))
                return next(row for row in observations if row.get("stamp_ns") == stamp)

            def pixel(row, x):
                check_raster(row)
                grid = raster_for(row)
                column = math.floor((x - grid.info.origin.position.x) / grid.info.resolution)
                y = probe_origin[1] + (x - probe_origin[0]) * math.tan(probe_angle)
                line = math.floor((y - grid.info.origin.position.y) / grid.info.resolution)
                return grid.data[line * grid.info.width + column]

            if saved is None:
                rows = [pulse(math.inf) for _ in range(3)]
                assert pixel(rows[-1], 1.0) == pixel(rows[-1], 4.0) == 2
                request = SerializePoseGraph.Request(filename=prefix)
                assert service(SerializePoseGraph, "serialize_map", request).result == 0
                fixed_cut(prefix)
            hit = pulse(2.0)
            assert pixel(hit, 1.0) == 2, "hit erased inferred front"
            if saved is not None:
                check_tf([basis_row])
                anchor = map_transforms[basis_row["stamp_ns"] + 500_000_000]
                yaw = 2 * math.atan2(anchor.rotation.z, anchor.rotation.w)
                new_y = anchor.translation.y + 0.15 * math.sin(yaw)
                old_y = (4.0 - 0.15) * math.tan(nominal_angle)
                actual_y = new_y + (4.0 - anchor.translation.x - 0.15 * math.cos(yaw)) * math.tan(
                    yaw + nominal_angle
                )
                # Preserve the original failed input as a negative control:
                # the SDK's real registration correction moved this ray into
                # the adjacent row; an untraversed old I cell must survive.
                assert math.floor(actual_y / 0.03) != math.floor(old_y / 0.03)
                assert pixel(hit, 4.0) == 2, "untraversed adjacent inferred cell was erased"
                print("RESTORED_UNTRAVERSED_CELL_VERIFIED", (old_y, actual_y), flush=True)
                # Physically rotate the sensor using stamped TF so the actual
                # ray crosses the old inferred cell's centre. Scan angles and
                # SDK registration/locking remain unchanged.
                sensor_yaw = (
                    math.atan2(-0.015 - anchor.translation.y, 4.005 - anchor.translation.x)
                    - yaw
                    - nominal_angle
                )
                total_yaw = yaw + sensor_yaw
                probe_origin = (
                    anchor.translation.x + 0.15 * math.cos(total_yaw),
                    anchor.translation.y + 0.15 * math.sin(total_yaw),
                )
                probe_angle = total_yaw + nominal_angle
                for _ in range(3):
                    crossing = pulse(math.inf)
                assert pixel(crossing, 4.0) == 2
                hit = pulse(2.0)
                assert pixel(hit, 4.0) == 0, "actual restored tail crossing left old I"
                # The newly registered anchor is translated by 1 cm. A single
                # narrow local free strip need not fully cover a world cell;
                # do not reuse the fresh identity-anchor front-M/I assertions.
                # This control verifies the restored old I cell actually
                # intersected by the new source, including cross-anchor erase.
                print(
                    "RESTORED_INFERRED_INTERSECTION_VERIFIED",
                    {"origin": probe_origin, "angle": probe_angle, "cut": hit},
                    flush=True,
                )
                return hit
            assert pixel(hit, 4.0) == 0, "hit left inferred tail free"
            for _ in range(12):
                measured = pulse(2.0)
            assert pixel(measured, 1.0) == 1
            for _ in range(3):
                inferred = pulse(math.inf)
            assert pixel(inferred, 1.0) == 1 and pixel(inferred, 4.0) == 2
            revoked = pulse(2.0)
            assert pixel(revoked, 1.0) == 1 and pixel(revoked, 4.0) == 0
            for _ in range(2):
                recount = pulse(math.inf)
                assert pixel(recount, 4.0) == 0, "revoked cell borrowed old Inf count"
            assert pixel(pulse(math.inf), 4.0) == 2
            assert pixel(pulse(2.0), 1.0) == 1
            print(
                "INFERRED_TAIL_VERIFIED",
                {"restored": saved is not None, "cut": hit},
                flush=True,
            )
            return hit

        try:
            static_tf.sendTransform(
                transform("base_link", "probe_laser", node.get_clock().now().to_msg(), 0.15)
            )
            wait_for(scanner.get_subscription_count, "SDK scan reader")
            wait_for(
                lambda: any(
                    endpoint.node_name == "slam_toolbox" and endpoint.node_namespace == namespace
                    for endpoint in node.get_subscriptions_info_by_topic(parameters["scan_topic"])
                ),
                "SDK scan endpoint identity",
            )
            if inferred_episode:
                return check_inferred_tail()
            if wall_episode:
                check_long_wall()
                return
            if saved is None:
                rows = [send_scan(x) for x in (0.0, 0.01, 0.19, 0.20, 0.8)]
                assert [r["registered"] for r in rows] == [
                    True,
                    False,
                    False,
                    False,
                    True,
                ], rows
                assert [r["anchor_count"] for r in rows] == [1, 1, 1, 1, 2], rows
                assert [r["anchor_id"] for r in rows] == [0, 0, 0, 0, 1], rows
                assert [r["graph_sequence"] for r in rows] == [1, 1, 1, 1, 2], rows
                assert len({r["anchor_digest"] for r in rows[:4]}) == 1
                assert rows[4]["anchor_digest"] != rows[0]["anchor_digest"]
                assert all(
                    a["evidence_revision"] < b["evidence_revision"] for a, b in pairwise(rows)
                ), rows
                assert poses == {rows[0]["stamp_ns"], rows[4]["stamp_ns"]}, poses
                check_tf(rows)
                pixels = check_raster(rows[-1])
                request = SerializePoseGraph.Request(filename=prefix)
                assert service(SerializePoseGraph, "serialize_map", request).result == 0
                digest, evidence, saved_pixels = fixed_cut(prefix)
                assert (digest, evidence) == (
                    rows[-1]["anchor_digest"],
                    rows[-1]["evidence_revision"],
                )
                assert len(pixels) == len(saved_pixels)
                assert all(a == b for a, b in zip(pixels, saved_pixels, strict=True) if a != 3)
                print("MAP_VERIFIED", rows, flush=True)
                return rows[-1]

            request = DeserializePoseGraph.Request(filename=prefix)
            request.match_type = request.START_AT_FIRST_NODE
            service(DeserializePoseGraph, "deserialize_map", request)
            if legacy:
                assert Path(prefix + ".restored").read_text() == "stock"
                wait_for(lambda: stock_grids, "rendered stock-only graph")
                stock_prefix = prefix + "-saved"
                request = SerializePoseGraph.Request(filename=stock_prefix)
                assert service(SerializePoseGraph, "serialize_map", request).result == 0
                assert not Path(stock_prefix + ".fixed-proof").exists()
                assert all(
                    Path(stock_prefix + ext).stat().st_size > 0 for ext in (".posegraph", ".data")
                )
                print("LEGACY_VERIFIED", flush=True)
                return
            assert Path(prefix + ".restored").read_text() == "fixed"
            wait_for(
                lambda: any(r["kind"] == "restore" for r in observations),
                "restored graph",
            )
            restored = next(r for r in observations if r["kind"] == "restore")
            assert restored["anchor_count"] == 2, restored
            assert restored["anchor_digest"] == saved["anchor_digest"], restored
            assert restored["reference_generation"] != saved["reference_generation"], restored
            assert restored["evidence_revision"] == saved["evidence_revision"], restored
            assert check_raster(restored) == fixed_cut(prefix)[2]
            rows = [send_scan(x) for x in (0.0, 0.01, 0.015, 0.02)]
            assert [r["registered"] for r in rows] == [True, False, False, False], rows
            assert all(r["anchor_id"] == 2 and r["anchor_count"] == 3 for r in rows), rows
            assert restored["evidence_revision"] < rows[0]["evidence_revision"], rows
            assert all(
                a["evidence_revision"] < b["evidence_revision"] for a, b in pairwise(rows)
            ), rows
            assert poses == {rows[0]["stamp_ns"]}
            check_tf(rows)
            pixels = check_raster(rows[-1])
            request = SerializePoseGraph.Request(filename=prefix + "-resumed")
            assert service(SerializePoseGraph, "serialize_map", request).result == 0
            digest, evidence, saved_pixels = fixed_cut(prefix + "-resumed")
            assert (digest, evidence) == (
                rows[-1]["anchor_digest"],
                rows[-1]["evidence_revision"],
            )
            assert len(pixels) == len(saved_pixels)
            assert all(a == b for a, b in zip(pixels, saved_pixels, strict=True) if a != 3)
            print("RESTORE_VERIFIED", restored, rows, flush=True)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    with tempfile.TemporaryDirectory(prefix="stable-humble-") as scratch:
        graph = str(Path(scratch) / "graph")
        saved = run(graph, None)
        run(graph, saved)
        legacy = str(Path(scratch) / "legacy")
        for suffix in (".posegraph", ".data"):
            shutil.copyfile(graph + suffix, legacy + suffix)
        run(legacy, saved, legacy=True)
        run(str(Path(scratch) / "long-wall"), None, wall_episode=True)
        run(str(Path(scratch) / "moving-target"), None, wall_episode=True, moving=True)
        inferred = str(Path(scratch) / "inferred-tail")
        saved_inferred = run(inferred, None, inferred_episode=True)
        run(inferred, saved_inferred, inferred_episode=True)
        run(
            str(Path(scratch) / "full-room-moving"),
            None,
            wall_episode=True,
            moving=True,
            full_room=True,
        )
        run(
            str(Path(scratch) / "second-origin"),
            None,
            wall_episode=True,
            second_view=True,
        )


def _assert_sweep_fields(expected, actual, path="sweep"):
    """Compare the two decoded wire messages without comparing CDR alignment bytes."""
    assert type(actual) is type(expected), path
    if hasattr(expected, "get_fields_and_field_types"):
        for field in expected.get_fields_and_field_types():
            _assert_sweep_fields(
                getattr(expected, field), getattr(actual, field), f"{path}.{field}"
            )
    elif isinstance(expected, array):
        # LaserScan float32 sequences retain the exact NaN payloads and zero signs.
        assert actual.typecode == expected.typecode, path
        assert actual.tobytes() == expected.tobytes(), path
    elif isinstance(expected, (list, tuple)):
        assert len(actual) == len(expected), path
        for i, item in enumerate(expected):
            _assert_sweep_fields(item, actual[i], f"{path}[{i}]")
    elif isinstance(expected, float):
        # Both operands are deserialized, so float32 scalars have already been
        # widened to Python doubles. Compare their bits, including signed zero.
        assert pack("<d", actual) == pack("<d", expected), path
    else:
        assert actual == expected, path


def _stop_journal_process(process):
    import os
    import signal

    # Popen starts this child in a new session. Never target the caller's group.
    if process.poll() is not None:
        return
    with suppress(ProcessLookupError):
        os.killpg(process.pid, signal.SIGTERM)
    try:
        process.wait(timeout=6)
    except subprocess.TimeoutExpired:
        with suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=4)


def _room_ranges(pose):
    """Ray-cast a stationary 450-firing sweep from a base pose in the map."""
    x, y, yaw = pose
    # The body frame is 5 cm ahead of base_link, the sensor another 10 cm.
    x += 0.15 * math.cos(yaw)
    y += 0.15 * math.sin(yaw)
    # Interior half-planes nx*x + ny*y <= d. Unequal clipped corners break
    # the 180-degree ambiguity of a rectangular room.
    walls = (
        (1, 0, 1.815),
        (-1, 0, 1.515),
        (0, 1, 1.395),
        (0, -1, 1.185),
        (1, 1, 2.05),
        (-1, 1.4, 2.7),
    )
    for i in range(450):
        angle = -i * math.tau / 450
        dx, dy = math.cos(yaw + angle), math.sin(yaw + angle)
        distance = min(
            (d - nx * x - ny * y) / projection
            for nx, ny, d in walls
            if (projection := nx * dx + ny * dy) > 0
        )
        yield angle, round(distance * 1000)


def journal_scenarios(
    binary,
    faults=True,
    restore=False,
    car_replay=False,
    handoff=False,
    tf_isolation=False,
    compensated=False,
    reanchor=False,
):
    """Exercise the real SDK and its private journal protocol on an isolated domain."""
    import os
    import signal

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import LaserScan
    from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph
    from std_msgs.msg import String, UInt8MultiArray, UInt64
    from std_srvs.srv import Trigger
    from tf2_msgs.msg import TFMessage
    from tf2_ros import (
        Buffer,
        StaticTransformBroadcaster,
        TransformBroadcaster,
        TransformListener,
    )

    sys.path.insert(0, os.environ["JOURNAL_PYTHON_ROOT"])
    from minimal_vehicle.observation_journal import ObservationJournal

    output = Path(os.environ["NATIVE_JOURNAL_OUT"])
    output.mkdir()
    report = []
    rclpy.init()

    if compensated:
        from lslidar_msgs.msg import CompensatedBeam, CompensatedSweep, TimedBeam

    def decode(record):
        raw = bytes.fromhex(record["payload_hex"])
        magic, version, sequence, *sizes = unpack_from("<8sIQ4I", raw)
        assert magic == b"MVOBSRC\0" and sequence == record["sequence"]
        assert version in ((3,) if compensated else (1, 2))
        assert len(raw) == 36 + sum(sizes) + (32 if version == 3 else 0)
        if version == 3:
            assert sha256(raw[:-32]).digest() == raw[-32:]
        offset = 36
        parts = []
        for size in sizes:
            parts.append(raw[offset : offset + size])
            offset += size
        metadata = json.loads(parts[0])
        return (
            raw,
            metadata,
            deserialize_message(parts[1], CompensatedSweep if version == 3 else LaserScan),
            [deserialize_message(part, TransformStamped) for part in parts[2:]],
        )

    class Session:
        def __init__(self, label):
            self.label = label
            self.namespace = "/journal_" + uuid4().hex
            self.rows = []
            self.inputs = {}
            self.results = {}
            self.cells = []
            self.historical = False
            tf_args = [
                "-r",
                f"/tf:={self.namespace}/tf",
                "-r",
                f"/tf_static:={self.namespace}/tf_static",
            ]
            args = [
                binary,
                "--ros-args",
                "--log-level",
                "debug",
                "-r",
                f"__ns:={self.namespace}",
                *tf_args,
            ]
            params = {
                "scan_topic": self.namespace + "/scan",
                "map_name": self.namespace + "/map",
                "base_frame": "base_link",
                "odom_frame": "odom",
                "map_frame": "map",
                "minimum_time_interval": 0.0,
                "minimum_travel_distance": 0.2,
                "minimum_travel_heading": 0.2,
                "transform_publish_period": 0.05,
                "transform_timeout": 0.5,
                "do_loop_closing": "false",
                "use_map_saver": "false",
            }
            if compensated:
                params["compensated_input"] = "true"
                args += ["-r", f"/lidar/compensated_sweep:={self.namespace}/compensated_sweep"]
            if car_replay or handoff or tf_isolation:
                params.update(
                    base_frame="base_footprint",
                    odom_frame="odom_combined",
                    minimum_time_interval=0.5,
                    minimum_travel_distance=0.5,
                )
            for key, value in params.items():
                args += ["-p", f"{key}:={value}"]
            with ExitStack() as resources:
                self._start(resources, label, args, tf_args)
                self.resources = resources.pop_all()

        def _start(self, resources, label, args, tf_args):
            log = resources.enter_context((output / (label + ".process.log")).open("w"))
            self.process = subprocess.Popen(
                args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
            )
            resources.callback(_stop_journal_process, self.process)
            self.node = rclpy.create_node(
                "journal_fixture_" + label.replace("-", "_"),
                cli_args=["--ros-args", *tf_args],
            )
            resources.callback(self.node.destroy_node)
            self.node.create_subscription(
                String,
                self.namespace + "/stable_observation",
                lambda msg: self.rows.append(json.loads(msg.data)),
                100,
            )
            self.node.create_subscription(
                UInt8MultiArray,
                self.namespace + "/stable_cells_v1",
                lambda msg: self.cells.append(bytes(msg.data)),
                10,
            )
            if handoff:
                from geometry_msgs.msg import PoseWithCovarianceStamped

                self.sdk_poses = []
                self.node.create_subscription(
                    PoseWithCovarianceStamped,
                    self.namespace + "/pose",
                    self.sdk_poses.append,
                    10,
                )
            self.commands = self.node.create_publisher(
                String, self.namespace + "/journal/command", 10
            )
            self.node.create_subscription(
                String,
                self.namespace + "/journal/result",
                lambda msg: self.results.__setitem__(
                    json.loads(msg.data)["request_id"], json.loads(msg.data)
                ),
                10,
            )
            if compensated:
                from rclpy.qos import DurabilityPolicy, QoSProfile

                self.control = self.node.create_publisher(
                    String,
                    self.namespace + "/live_input",
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )
            self.scanner = self.node.create_publisher(
                CompensatedSweep if compensated else LaserScan,
                self.namespace + ("/compensated_sweep" if compensated else "/scan"),
                qos_profile_sensor_data,
            )
            self.ack = self.node.create_publisher(UInt64, self.namespace + "/journal/ack", 10)
            self.static = StaticTransformBroadcaster(self.node)
            self.dynamic = TransformBroadcaster(self.node)
            self.tf_monitor = Buffer()
            self.tf_listener = TransformListener(self.tf_monitor, self.node)
            self.tf_messages = []
            self.node.create_subscription(
                TFMessage, self.namespace + "/tf", self.tf_messages.append, 10
            )
            self.static.sendTransform(
                self.tf(
                    "base_link",
                    "probe_laser",
                    self.node.get_clock().now().to_msg(),
                    0.15,
                )
            )
            if compensated and label == "sweep-live":
                self.static.sendTransform(
                    self.tf("base_link", "body", self.node.get_clock().now().to_msg(), 0.05)
                )
            self.wait(
                lambda: self.scanner.get_subscription_count() and self.ack.get_subscription_count(),
                "native readers",
            )
            (output / (label + ".maps")).write_text(
                Path(f"/proc/{self.process.pid}/maps").read_text()
            )
            assert self.call(Trigger, "journal/drain", Trigger.Request()).success
            self.spin(0.1)
            if not faults:
                assert self.namespace + "/journal/test_fail_after_sdk" not in dict(
                    self.node.get_service_names_and_types()
                )

        def wait(self, condition, label, timeout=8):
            end = time.monotonic() + timeout
            while time.monotonic() < end and not condition():
                assert self.process.poll() is None, (label, self.process.returncode)
                rclpy.spin_once(self.node, timeout_sec=0.02)
            assert condition(), (label, self.rows[-3:])

        def spin(self, duration):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.01)

        @staticmethod
        def tf(parent, child, stamp, x):
            value = TransformStamped()
            value.header.frame_id, value.child_frame_id, value.header.stamp = (
                parent,
                child,
                stamp,
            )
            value.transform.translation.x = x
            value.transform.rotation.w = 1.0
            return value

        def call(self, kind, name, request):
            client = self.node.create_client(kind, self.namespace + "/" + name)
            try:
                assert client.wait_for_service(timeout_sec=6), name
                pending = client.call_async(request)
                self.wait(pending.done, name)
                return pending.result()
            finally:
                self.node.destroy_client(client)

        def state(self):
            return json.loads(self.call(Trigger, "journal/state", Trigger.Request()).message)

        def command(self, op, success=True, request_id=None, **fields):
            request = {
                "version": 1,
                "request_id": request_id or uuid4().hex,
                "op": op,
                **fields,
            }
            text = json.dumps(request, separators=(",", ":"))
            self.wait(lambda: self.commands.get_subscription_count(), "command reader")
            self.commands.publish(String(data=text))
            self.wait(
                lambda: (
                    request["request_id"] in self.results
                    or self.state()["last_result"]
                    and self.state()["last_result"]["request_id"] == request["request_id"]
                ),
                "journal command " + op,
            )
            result = self.results.get(request["request_id"]) or self.state()["last_result"]
            assert result["success"] is success, result
            if compensated and success and op in ("start_live", "activate_match"):
                self.control.publish(String(data="live:" + fields.get("attempt", "")))
                self.spin(0.05)
            return result

        def replay(self, records, **fields):
            proof = b"".join(
                pack("<QI", item["sequence"], len(bytes.fromhex(item["payload_hex"])))
                + bytes.fromhex(item["payload_hex"])
                for item in records
            )
            return self.command(
                "replay",
                records=records,
                batch_sha256=sha256(proof).hexdigest(),
                **fields,
            )

        def drain(self):
            response = self.call(Trigger, "journal/drain", Trigger.Request())
            assert response.success
            batch = json.loads(response.message)
            digest = b"".join(
                pack("<QI", item["sequence"], len(bytes.fromhex(item["payload_hex"])))
                + bytes.fromhex(item["payload_hex"])
                for item in batch["records"]
            )
            assert sha256(digest).hexdigest() == batch["batch_sha256"]
            for item in batch["records"]:
                _raw, metadata, scan, transforms = decode(item)
                stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
                if compensated:
                    expected = deserialize_message(self.inputs[stamp], CompensatedSweep)
                    _assert_sweep_fields(expected, scan)
                else:
                    assert serialize_message(scan) == self.inputs[stamp]
                assert metadata["source_stamp_ns"] == stamp
                assert all(tf.header.stamp == scan.header.stamp for tf in transforms)
                assert metadata["owner_id"] == batch["owner_id"]
            return response.message, batch

        def scan(self, x, pending=False, fast=False, oversized=False):
            started = time.monotonic()
            msg = LaserScan()
            msg.header.frame_id = "probe_laser"
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.angle_min = -math.pi
            msg.angle_increment = 2 * math.pi / 360
            msg.angle_max = msg.angle_min + 359 * msg.angle_increment
            msg.range_min, msg.range_max = 0.05, 15.0
            msg.time_increment, msg.scan_time = 0.001, 0.5
            for i in range(360):
                angle = msg.angle_min + i * msg.angle_increment
                dx, dy = math.cos(angle), math.sin(angle)
                horizontal = ((5.0 if dx > 0 else -3.0) - x - 0.15) / dx if dx else math.inf
                vertical = (4.0 if dy > 0 else -2.0) / dy if dy else math.inf
                msg.ranges.append(min(horizontal, vertical))
            if oversized:
                # Within the DDA span. A single diagonal endpoint exceeds the
                # fixed raster area, after real SDK registration or throttling.
                msg.range_max = 121.0
                msg.ranges[225] = 120.0
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            self.inputs[stamp] = serialize_message(msg)
            if fast:
                self.dynamic.sendTransform(self.tf("odom", "base_link", msg.header.stamp, x))
                self.spin(0.015)
                self.scanner.publish(msg)
                self.processed(msg)
                self.spin(max(0, 0.1 - (time.monotonic() - started)))
                return msg
            self.scanner.publish(msg)
            if not pending:
                # Reuse the original fixture's tested TF-filter ordering.
                self.spin(0.20)
                self.dynamic.sendTransform(self.tf("odom", "base_link", msg.header.stamp, x))
                self.wait(
                    lambda: self.tf_monitor.can_transform(
                        "odom",
                        "probe_laser",
                        rclpy.time.Time.from_msg(msg.header.stamp),
                    ),
                    "fixture exact TF",
                )
                self.processed(msg, rejected=oversized)
            return msg

        def processed(self, msg, failure=False, rejected=False):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            kind = (
                "historical_scan"
                if self.historical
                else (
                    "journal_failed"
                    if failure
                    else "journal_rejected"
                    if rejected
                    else "journal_processed"
                )
            )
            self.wait(
                lambda: any(row["kind"] == kind and row["stamp_ns"] == stamp for row in self.rows),
                kind,
            )
            return next(
                row for row in self.rows if row["kind"] == kind and row["stamp_ns"] == stamp
            )

        def capture(self, name, success=True):
            prefix = output / name
            response = self.call(
                SerializePoseGraph,
                "slam_toolbox/serialize_map",
                SerializePoseGraph.Request(filename=str(prefix)),
            )
            if not success:
                assert response.result == response.RESULT_FAILED_TO_WRITE_FILE
                assert not prefix.with_suffix(".journal-cut").exists()
                return
            assert response.result == response.RESULT_SUCCESS
            receipt = json.loads(prefix.with_suffix(".journal-cut").read_text())
            assert not receipt["poisoned"] and receipt["watermark"] == receipt["assigned_through"]
            for field, suffix in (
                ("posegraph", ".posegraph"),
                ("data", ".data"),
                ("fixed", ".fixed"),
                ("fixed_grid", ".fixed-grid"),
            ):
                assert (
                    receipt["proof_sha256"][field]
                    == sha256(prefix.with_suffix(suffix).read_bytes()).hexdigest()
                )
            assert unpack_from("<I", prefix.with_suffix(".fixed").read_bytes(), 8)[0] == 3
            return receipt

        def close(self):
            self.resources.close()
            (output / (self.label + ".observations.json")).write_text(
                json.dumps(self.rows, indent=2) + "\n"
            )
            report.append(
                {
                    "owner": self.label,
                    "pid": self.process.pid,
                    "returncode": self.process.returncode,
                    "reaped": True,
                }
            )

    def witness(item, *, stamp=None, steady=None):
        _, meta, scan, (base, _) = decode(item)
        mount = deserialize_message(bytes.fromhex(meta["base_laser_cdr_hex"]), TransformStamped)
        if stamp is not None:
            scan.header.stamp = stamp
        base.header.stamp = mount.header.stamp = scan.header.stamp
        return {
            "scan": serialize_message(scan).hex(),
            "odom": serialize_message(base).hex(),
            "mount": serialize_message(mount).hex(),
            "steady_ns": steady or meta["sampled_steady_ns"],
        }

    def qualify(session, terminal, witnesses, *, success=True):
        raw, meta, _, _ = decode(terminal)
        return session.command(
            "qualify_handoff",
            version=2,
            map_id=meta["map_id"],
            content_generation=meta["content_generation"],
            owner_id=meta["owner_id"],
            reference_generation=meta["reference_generation"],
            through=terminal["sequence"],
            terminal_hex=raw.hex(),
            witnesses=witnesses,
            success=success,
        )

    def start_witnessed(session, terminal, packet):
        return session.command(
            "start_live",
            version=2,
            through=terminal["sequence"],
            handoff_id=packet["request_id"],
            basis="continuous_odom_same_position",
        )

    if compensated:
        # The stored circle includes its own installation. Only the live owner
        # receives the body TF, so replay cannot silently use a live lookup.
        def circle(session, number, odom_x, pose, source):
            msg = CompensatedSweep()
            msg.header.frame_id = "body"
            # An exact binary fraction keeps float seconds and the ns stamp identical.
            ticks = session.node.get_clock().now().nanoseconds // 3906250
            stamp, end = ticks * 3906250, ticks / 256
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            msg.raw.source, msg.raw.circle, msg.raw.end_time = source, number, end
            msg.raw.frame_id, msg.raw.projection_bins = "probe_laser", 900
            msg.body_from_sensor.translation.x = 0.1
            msg.body_from_sensor.rotation.w = 1.0
            msg.prediction_source, msg.prediction_version = "history", number
            msg.algorithm_version = 1
            scan = msg.projection
            scan.header = msg.header
            scan.angle_min, scan.angle_increment, scan.range_max = -math.pi, math.tau / 900, 100.0

            def f32(x):
                return unpack_from("<f", pack("<f", x))[0]

            scan.angle_max = f32(scan.angle_min) + 899 * f32(scan.angle_increment)
            scan.ranges = [math.nan] * 900
            returns = (
                _room_ranges(pose)
                if pose is not None
                else ((-i * math.tau / 450, 4000) for i in range(450))
            )
            for i, (angle, mm) in enumerate(returns):
                x, y = 0.1 + mm * 0.001 * math.cos(angle), mm * 0.001 * math.sin(angle)
                index = round((math.atan2(y, x) - scan.angle_min) / scan.angle_increment) % 900
                scan.ranges[index] = math.hypot(x, y)
                for echo in (0, 1):
                    raw = TimedBeam(
                        packet=i // 16 + 1,
                        group=i % 16,
                        echo=echo,
                        time=end,
                        received_at=end,
                        angle=angle,
                    )
                    beam = CompensatedBeam()
                    if not echo:
                        raw.state, raw.raw_mm = TimedBeam.HIT, mm
                        beam.geometry_valid, beam.state = True, raw.state
                        beam.origin_x, beam.endpoint_x, beam.endpoint_y = 0.1, x, y
                        beam.position_uncertainty = 0.01
                    msg.raw.beams.append(raw)
                    msg.beams.append(beam)
            session.dynamic.sendTransform(session.tf("odom", "base_link", msg.header.stamp, odom_x))
            return stamp, msg

        def send_circle(session, number, odom_x=0.0, pose=None, source="fixture", journal=None):
            stamp, msg = circle(session, number, odom_x, pose, source)
            session.inputs[stamp] = serialize_message(msg)
            session.scanner.publish(msg)
            session.processed(msg)
            _, batch = session.drain()
            assert len(batch["records"]) == 1
            record = batch["records"][0]
            payload, metadata, _, _ = decode(record)
            assert metadata["circle"] == number
            sequence = record["sequence"]
            if journal is not None:
                assert math.dist(metadata["raw_odom"], [odom_x, 0, 0]) < 1e-8, metadata
                journal.append(sequence, [payload])
            else:
                assert sequence == number
            session.ack.publish(UInt64(data=sequence))
            session.wait(lambda: session.state()["acked"] == sequence, "circle ack")
            return record

        if reanchor:
            identity = dict(map_id="anchor-room", content_generation=1)
            # Physical odom restarts at zero. The room stays in the first map frame.
            moved = (0.77, -0.37, 1.83)

            def room_pose(distance):
                x, y, yaw = moved
                return x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw

            def open_journal():
                return ObservationJournal(
                    output, identity["map_id"], identity["content_generation"], max_bytes=8 << 20
                )

            def mount(session):
                now = session.node.get_clock().now().to_msg()
                session.static.sendTransform(session.tf("base_link", "body", now, 0.05))
                session.spin(0.1)

            def restore_room(session, name, cut):
                terminal = open_journal().read_after(cut["watermark"] - 1)[0]
                digest = sha256(terminal.payload).hexdigest()
                assert terminal.sequence == cut["watermark"] and digest == cut["record_sha256"]
                state = session.command(
                    "restore",
                    prefix=str(output / name),
                    cut=cut,
                    terminal_sha256=digest,
                    **identity,
                )["state"]
                assert state["mode"] == "replay" and state["completed"] == cut["watermark"], state
                session.wait(lambda: bool(session.cells), "restored room")
                return state

            def confirm_room(session, base):
                restored = restore_room(session, "room-base", base)
                mount(session)
                attempt = uuid4().hex
                state = session.command(
                    "begin_match",
                    attempt=attempt,
                    owner_id=base["owner_id"],
                    **identity,
                )["state"]
                graph = state["graph"], state["display"]
                assert state["match_status"] == "waiting" and state["graph"] > 0, state
                for number, distance in enumerate((0.0, 0.04, 0.08), 1):
                    stamp, msg = circle(session, number, distance, room_pose(distance), "relocated")
                    # Direct input stays read-only during matching.
                    start = len(session.rows)
                    session.scanner.publish(msg)
                    session.wait(
                        lambda start=start: any(
                            row["kind"] == "match_ready" and row["attempt"] == attempt
                            for row in session.rows[start:]
                        ),
                        "native matching input",
                    )
                    state = session.command("match_sweep", attempt=attempt)["state"]
                    report.append({"match_circle": number, "stamp_ns": stamp, "state": state})
                    assert state["mode"] == "matching" and state["attempt"] == attempt, state
                    assert state["completed"] == state["assigned"] == base["watermark"], state
                    assert not state["poisoned"] and not state["active_handoff"], state
                    assert state["gate_calls"] == restored["gate_calls"], state
                    assert (state["graph"], state["display"]) == graph, state
                    if number < 3:
                        assert state["match_status"] == "confirming", state
                        assert "handoff_id" not in state and "map_from_odom" not in state, state
                assert state["match_status"] == "confirmed", state
                assert state["handoff_id"] == attempt, state
                assert state["handoff_stamp_ns"] == stamp, state
                fitted = state["map_from_odom"]
                assert math.dist(fitted[:2], moved[:2]) < 0.05, (fitted, moved)
                assert abs(math.remainder(fitted[2] - moved[2], math.tau)) < 0.03, (fitted, moved)
                activated = session.command("activate_match", attempt=attempt)["state"]
                assert activated["mode"] == "live" and activated["active_handoff"] == attempt
                assert activated["assigned"] == activated["completed"] == base["watermark"]
                assert not any("map_from_odom" in row for row in session.rows), session.rows[-3:]
                report.append(dict(expected_map_from_odom=moved, activated=activated))
                return attempt, stamp

            def replay_room(name, cut, expected):
                # No live odometry or body TF in either readback process.
                with closing(Session("read-" + name)) as session:
                    restore_room(session, name, cut)
                    journal = open_journal()
                    for record in journal.read_after(cut["watermark"]):
                        session.replay(
                            [dict(sequence=record.sequence, payload_hex=record.payload.hex())]
                        )
                    result = session.capture("read-" + name)
                    assert result["watermark"] == journal.committed_through > cut["watermark"]
                    for key in (
                        "version",
                        "watermark",
                        "record_sha256",
                        "context_hex",
                        "continuation",
                    ):
                        assert result[key] == expected[key], (name, key)
                    pixels = result["proof_sha256"]["fixed_grid"]
                    assert pixels == expected["proof_sha256"]["fixed_grid"], name
                    report.append(
                        dict(replayed_from=name, through=result["watermark"], fixed_grid=pixels)
                    )

            def build_room():
                with closing(Session("anchor-build")) as session:
                    session.command("restore", prefix="", cut=None, **identity)
                    session.command("start_live", through=0, basis="continuous_odom_same_position")
                    mount(session)
                    journal = open_journal()
                    # Multiple real circles at each viewpoint qualify the durable obstacles.
                    for number, x in enumerate([0.0] * 5 + [0.12] * 5, 1):
                        send_circle(session, number, x, (x, 0.0, 0.0), journal=journal)
                    base = session.capture("room-base")
                    stable = (output / "room-base.fixed-grid").read_bytes().count(4)
                    report.append({"stable_cells": stable, "watermark": base["watermark"]})
                    assert base["version"] == 3 and stable >= 200, (base["version"], stable)
                    assert base["watermark"] == journal.committed_through == 10
                    return base

            def continue_room(base):
                with closing(Session("anchor-live")) as session:
                    attempt, stamp = confirm_room(session, base)
                    journal = open_journal()

                    def advance(number, distance):
                        return send_circle(
                            session, number, distance, room_pose(distance), "relocated", journal
                        )

                    advance(4, 0.10)
                    modern = session.capture("room-v5")
                    anchor = modern["continuation"]["reanchor"]
                    assert modern["version"] == 5 and modern["watermark"] == base["watermark"] + 1
                    assert anchor["id"] == attempt and anchor["stamp_ns"] == stamp, anchor
                    assert anchor["parent"] == base["record_sha256"] and not anchor["previous"]
                    assert anchor["through"] == base["watermark"] and anchor["frames"] == 3
                    assert len(bytes.fromhex(anchor["evidence_sha256"])) == 32, anchor
                    assert "witness_sha256" not in anchor and "bridge" not in modern["continuation"]

                    for number, distance in enumerate((0.14, 0.18, 0.22, 0.29, 0.39, 0.43), 5):
                        terminal = advance(number, distance)
                    live = session.capture("room-end")
                    assert live["watermark"] == journal.committed_through == base["watermark"] + 7
                    assert (
                        live["record_sha256"]
                        == sha256(bytes.fromhex(terminal["payload_hex"])).hexdigest()
                    )
                    assert live["continuation"]["reanchor"] == anchor
                    before = json.loads(bytes.fromhex(base["context_hex"]))
                    after = json.loads(bytes.fromhex(live["context_hex"]))
                    assert after["evidence_epoch_id"] == attempt, after
                    assert after["evidence_after"] > before["evidence_after"], after
                    assert after["sdk_anchor_count"] > before["sdk_anchor_count"], after
                    assert any(
                        row.get("attempt") == attempt and "map_from_odom" in row
                        for row in session.rows
                    )
                    report.append(
                        dict(
                            reanchor=anchor,
                            sdk_anchors=[before["sdk_anchor_count"], after["sdk_anchor_count"]],
                            evidence=[before["evidence_after"], after["evidence_after"]],
                            watermark=live["watermark"],
                        )
                    )
                    return modern, live

            try:
                base = build_room()
                modern, live = continue_room(base)
                replay_room("room-base", base, live)
                replay_room("room-v5", modern, live)
            finally:
                rclpy.shutdown()
                (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
            print("JOURNAL_REANCHOR_PASSED", json.dumps(report), flush=True)
            return

        active = None
        try:
            active = Session("sweep-live")
            identity = dict(map_id="sweep-map", content_generation=1)
            active.command("restore", prefix="", cut=None, **identity)
            active.command("start_live", through=0, basis="continuous_odom_same_position")
            send_circle(active, 1)
            terminal = send_circle(active, 2)
            base = active.capture("sweep-base")
            assert base["record_sha256"] == sha256(decode(terminal)[0]).hexdigest()
            tail = send_circle(active, 3)
            live = active.capture("sweep-next")
            active.spin(0.1)
            pixels = active.cells[-1][68:]
            active.close()
            active = None
            active = Session("sweep-replay")
            active.command(
                "restore",
                prefix=str(output / "sweep-base"),
                cut=base,
                terminal_sha256=base["record_sha256"],
                **identity,
            )
            active.replay([tail])
            resumed = active.capture("sweep-resumed")
            active.spin(0.1)
            assert resumed["watermark"] == live["watermark"] == 3
            assert resumed["context_hex"] == live["context_hex"]
            assert resumed["proof_sha256"]["fixed_grid"] == live["proof_sha256"]["fixed_grid"]
            assert active.cells[-1][68:] == pixels
        finally:
            if active:
                active.close()
            rclpy.shutdown()
        return

    if tf_isolation and os.environ.get("TF_PHASE") == "bootstrap":
        active = None
        try:
            items = json.loads(Path(os.environ["CAR_REPLAY_RECORDS"]).read_text())[:2]
            assert [item["sequence"] for item in items] == [1, 2]
            meta = decode(items[0])[1]
            assert meta["sdk_registered"]
            active = Session("history-bootstrap-registered")
            active.command(
                "restore",
                map_id=meta["map_id"],
                content_generation=meta["content_generation"],
                prefix="",
                cut=None,
            )
            active.replay(
                [
                    {"sequence": item["sequence"], "payload_hex": item["payload_hex"]}
                    for item in items
                ]
            )
            assert active.state()["completed"] == 2 and not active.state()["poisoned"]
            assert any(
                row["kind"] == "journal_replayed" and row["registered"] for row in active.rows
            )
            active.capture("bootstrap-2")
            report.append(
                {
                    "case": "empty-owner-actual-source1-SDK-registration",
                    "through": 2,
                    "structural_proofs_exact": True,
                }
            )
        finally:
            if active is not None:
                active.close()
            rclpy.shutdown()
            (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
        print("HISTORICAL_TF_BOOTSTRAP_FINISHED", json.dumps(report), flush=True)
        return

    if tf_isolation:
        active = None
        try:
            evidence = Path(os.environ["CAR_REPLAY_EVIDENCE"])
            cut = json.loads(Path(os.environ["CAR_REPLAY_CUT"]).read_text())
            source = json.loads(Path(os.environ["CAR_REPLAY_RECORDS"]).read_text())
            records = [
                {"sequence": item["sequence"], "payload_hex": item["payload_hex"]}
                for item in source
            ]
            tail = [item for item in records if item["sequence"] > cut["watermark"]]
            assert cut["watermark"] == 251 and len(tail) == 216 and tail[-1]["sequence"] == 467
            active = Session("history-tf-" + os.environ.get("TF_PHASE", "control"))
            active.command(
                "restore",
                map_id=cut["map_id"],
                content_generation=cut["content_generation"],
                prefix=str(evidence),
                cut=cut,
            )
            active.replay(tail[:2])
            assert active.state()["completed"] == 253
            active.replay(tail[2:5])
            assert active.state()["completed"] == 256
            phase = os.environ.get("TF_PHASE", "control")
            if phase != "control":
                saved = json.loads(Path(os.environ["LIVE_TF_RECORD"]).read_text())
                live = TransformStamped()
                live.header.frame_id = saved["parent"]
                live.child_frame_id = saved["child"]
                live.header.stamp.sec, live.header.stamp.nanosec = divmod(
                    saved["source_stamp_ns"], 10**9
                )
                (
                    live.transform.translation.x,
                    live.transform.translation.y,
                    live.transform.translation.z,
                ) = saved["translation"]
                (
                    live.transform.rotation.x,
                    live.transform.rotation.y,
                    live.transform.rotation.z,
                    live.transform.rotation.w,
                ) = saved["rotation"]
                active.dynamic.sendTransform(live)
                active.wait(
                    lambda: active.tf_monitor.can_transform(
                        live.header.frame_id,
                        live.child_frame_id,
                        rclpy.time.Time.from_msg(live.header.stamp),
                    ),
                    "real captured live TF received",
                )
                active.spin(0.25)
                # Wait for live-listener delivery without altering native state.
                active.state()
            if phase == "red":
                failure = active.replay(tail[5:6], success=False)
                assert "record TF insertion failed" in failure["error"], failure
                assert active.state()["completed"] == 256 and active.state()["poisoned"]
                (output / "failure.json").write_text(json.dumps(failure, indent=2) + "\n")
                report.append(
                    {
                        "case": "real-live-TF-evicts-source257",
                        "last_completed": 256,
                        "failure_stamp_ns": source[
                            next(i for i, x in enumerate(source) if x["sequence"] == 257)
                        ]["metadata"]["source_stamp_ns"],
                        "live_stamp_ns": saved["source_stamp_ns"],
                        "error": failure["error"],
                    }
                )
            elif phase == "invalid":
                raw, meta, scan, transforms = decode(tail[5])
                sizes = unpack_from("<4I", raw, 20)
                offset = 36
                parts = []
                for size in sizes:
                    parts.append(raw[offset : offset + size])
                    offset += size
                transforms[1].transform.translation.x += 0.001
                parts[3] = serialize_message(transforms[1])
                version = unpack_from("<I", raw, 8)[0]
                changed = pack("<8sIQ4I", b"MVOBSRC\0", version, 257, *map(len, parts)) + b"".join(
                    parts
                )
                failure = active.replay(
                    [{"sequence": 257, "payload_hex": changed.hex()}], success=False
                )
                assert "record TF physical translation differs" in failure["error"], failure
                assert active.state()["completed"] == 256 and active.state()["poisoned"]
                report.append(
                    {
                        "case": "future-live-TF-does-not-bypass-physical-proof",
                        "completed": 256,
                        "error": failure["error"],
                    }
                )
            else:
                for index in range(5, len(tail), 16):
                    active.replay(tail[index : index + 16])
                assert active.state()["completed"] == 467 and not active.state()["poisoned"]
                count = len([row for row in active.rows if row["kind"] == "journal_replayed"])
                assert count == 216
                for index in range(0, len(tail), 16):
                    active.replay(tail[index : index + 16])
                assert len([row for row in active.rows if row["kind"] == "journal_replayed"]) == 216
                final = active.capture("D467")
                assert (
                    final["watermark"] == 467
                    and json.loads(bytes.fromhex(final["context_hex"])) == decode(tail[-1])[1]
                )
                report.append(
                    {
                        "case": phase,
                        "through": 467,
                        "applied_once": 216,
                        "all_structural_proofs_exact": True,
                        "last_context_exact": True,
                        "start_live_called": False,
                    }
                )
        finally:
            if active is not None:
                active.close()
            rclpy.shutdown()
            (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
        print("HISTORICAL_TF_PROBE_FINISHED", json.dumps(report), flush=True)
        return

    if handoff:
        from copy import deepcopy

        assets = Path(os.environ["CAR_REPLAY_EVIDENCE"])
        sources = {r["sequence"]: r for r in json.loads((assets / "records.json").read_text())}
        cut = json.loads((assets / "cut.json").read_text())
        active = None

        def restore_w(session, prefix, cut, terminal):
            session.command(
                "restore",
                map_id=cut["map_id"],
                content_generation=cut["content_generation"],
                prefix=str(prefix),
                cut=cut,
                terminal_sha256=sha256(bytes.fromhex(terminal["payload_hex"])).hexdigest(),
            )

        def witness_now(session, template, source):
            _, meta, scan, frames = decode(source)
            _, _, appearance, _ = decode(template)
            scan.ranges = appearance.ranges
            now = session.node.get_clock().now().to_msg()
            scan.header.stamp = frames[0].header.stamp = now
            mount = deserialize_message(bytes.fromhex(meta["base_laser_cdr_hex"]), TransformStamped)
            mount.header.stamp = now
            return {
                "scan": serialize_message(scan).hex(),
                "odom": serialize_message(frames[0]).hex(),
                "mount": serialize_message(mount).hex(),
                "steady_ns": time.monotonic_ns(),
            }

        def send(session, template, physical, rotation_bins=0):
            _, meta, msg, (base, _) = decode(template)
            msg.header.stamp = session.node.get_clock().now().to_msg()
            base.header.stamp = msg.header.stamp
            base.transform.translation.x, base.transform.translation.y, yaw = physical
            base.transform.rotation.z, base.transform.rotation.w = (
                math.sin(yaw / 2),
                math.cos(yaw / 2),
            )
            if rotation_bins:
                msg.ranges = msg.ranges[rotation_bins:] + msg.ranges[:rotation_bins]
            mount = deserialize_message(bytes.fromhex(meta["base_laser_cdr_hex"]), TransformStamped)
            mount.header.stamp = msg.header.stamp
            session.static.sendTransform(mount)
            session.dynamic.sendTransform(base)
            ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            session.inputs[ns] = serialize_message(msg)
            session.spin(0.05)
            session.scanner.publish(msg)
            session.processed(msg)
            return ns

        def persist(session, journal):
            _, batch = session.drain()
            items = batch["records"]
            assert items
            journal.append(items[0]["sequence"], [bytes.fromhex(r["payload_hex"]) for r in items])
            session.ack.publish(UInt64(data=items[-1]["sequence"]))
            session.wait(
                lambda: session.state()["acked"] == items[-1]["sequence"],
                "real durable ACK",
            )
            return items

        def kill(session):
            os.killpg(session.process.pid, signal.SIGKILL)
            session.process.wait(timeout=5)
            session.close()

        try:
            active = Session("archive-pair")
            restore_w(active, assets / "map", cut, sources[275])
            for begin in (276, 292):
                active.replay([sources[k] for k in range(begin, begin + 16)])
            pair = [witness(sources[i]) for i in (435, 436)]
            bad = deepcopy(pair)
            bad[1] = bad[0]
            assert not qualify(active, sources[307], bad, success=False)["success"]
            packet = qualify(active, sources[307], pair)
            assert packet["state"]["handoff_stamp_ns"] == decode(sources[436])[1]["source_stamp_ns"]
            assert packet["state"]["completed"] == 307
            start_witnessed(active, sources[307], packet)
            active.capture("archive-pending", success=False)
            report.append(
                {
                    "case": "archive-275-307-with-435-436",
                    "map_from_odom": packet["state"]["map_from_odom"],
                    "terminal_digest": sha256(
                        bytes.fromhex(sources[307]["payload_hex"])
                    ).hexdigest(),
                }
            )
            active.close()
            active = Session("live-original")
            active.command(
                "restore",
                map_id="bridge-map",
                content_generation=0,
                prefix="",
                cut=None,
            )
            active.command("start_live", through=0, basis="continuous_odom_same_position")
            journal = ObservationJournal(
                Path(os.environ["NATIVE_JOURNAL_RUNTIME"]),
                "bridge-map",
                0,
                max_bytes=8 << 20,
            )
            old = (0.62, -0.34, 0.08913877363201526)
            new = (old[0], old[1], 0.12525534634605756)
            for _ in range(3):
                send(active, sources[307], old)
            originals = persist(active, journal)
            active.wait(lambda: bool(active.sdk_poses), "baseline registered SDK pose")
            pose = active.sdk_poses[-1].pose.pose
            original_map_body = (
                pose.position.x,
                pose.position.y,
                2 * math.atan2(pose.orientation.z, pose.orientation.w),
            )
            before_cut = active.capture("bridge-original")
            assert before_cut["watermark"] == originals[-1]["sequence"]
            kill(active)
            active = Session("first-resume")
            restore_w(active, output / "bridge-original", before_cut, originals[-1])
            witnesses = []
            for seq in (435, 436):
                w = witness_now(active, sources[seq], originals[-1])
                base = deserialize_message(bytes.fromhex(w["odom"]), TransformStamped)
                yaw = decode(sources[seq])[1]["raw_odom"][2]
                base.transform.rotation.z, base.transform.rotation.w = (
                    math.sin(yaw / 2),
                    math.cos(yaw / 2),
                )
                w["odom"] = serialize_message(base).hex()
                witnesses.append(w)
                active.spin(0.04)
            packet = qualify(active, originals[-1], witnesses)
            ox, oy, oa = packet["state"]["map_from_odom"]
            displayed = (
                ox + math.cos(oa) * new[0] - math.sin(oa) * new[1],
                oy + math.sin(oa) * new[0] + math.cos(oa) * new[1],
                oa + new[2],
            )
            assert all(abs(a - b) < 1e-8 for a, b in zip(displayed, original_map_body, strict=True))
            report.append(
                {
                    "case": "display-continuity",
                    "old_sdk": original_map_body,
                    "displayed_from_physical": displayed,
                }
            )
            active.command(
                "start_live",
                version=2,
                through=originals[-1]["sequence"],
                basis="continuous_odom_same_position",
                handoff_id="stale",
                success=False,
            )
            start_witnessed(active, originals[-1], packet)
            active.capture("no-premature-cut", success=False)
            send(active, sources[436], new)
            first = persist(active, journal)
            first_meta = decode(first[0])[1]
            assert len(first) == 1 and not first_meta["sdk_registered"]
            bridge = first_meta["continuation"]["bridge"]
            angle = old[2] - new[2]
            hx = old[0] - (math.cos(angle) * new[0] - math.sin(angle) * new[1])
            hy = old[1] - (math.sin(angle) * new[0] + math.cos(angle) * new[1])
            assert (
                max(abs(a - b) for a, b in zip(bridge["pose"], (hx, hy, angle), strict=True)) < 1e-9
            )
            assert max(abs(a - b) for a, b in zip(first_meta["raw_odom"], new, strict=True)) < 1e-8
            assert (
                packet["request_id"] == bridge["id"]
                and bridge["parent"]
                == sha256(bytes.fromhex(originals[-1]["payload_hex"])).hexdigest()
            )
            modern = active.capture("bridge-modern")
            assert (
                modern["version"] == 4
                and modern["record_sha256"]
                == sha256(bytes.fromhex(first[0]["payload_hex"])).hexdigest()
            )
            active.spin(0.55)
            moved = (new[0] + 0.65, new[1], new[2] + 0.1978)
            # Rotate the measured polar contour independently of odom; then a
            # translated test pose also exercises actual SDK graph admission.
            send(active, sources[436], (new[0], new[1], moved[2]), 17)
            later = persist(active, journal)
            for _ in range(6):
                active.spin(0.55)
                send(active, sources[436], moved, 17)
                later.extend(persist(active, journal))
                if decode(later[-1])[1]["sdk_registered"]:
                    break
            terminal = later[-1]
            terminal_meta = decode(terminal)[1]
            assert terminal_meta["sdk_registered"], terminal_meta
            gate = terminal_meta["continuation"]["gate_pose"]
            expected = (
                hx + math.cos(angle) * moved[0] - math.sin(angle) * moved[1],
                hy + math.sin(angle) * moved[0] + math.cos(angle) * moved[1],
                moved[2] + angle,
            )
            assert all(abs(a - b) < 1e-8 for a, b in zip(gate, expected, strict=True))
            (output / "bridge-records.json").write_text(json.dumps(originals + first + later))
            live = active.capture("bridge-live-end")
            assert live["watermark"] == journal.committed_through
            kill(active)
            active = None
            for label, original, w, base_item in (
                ("before-new-W", "bridge-original", before_cut, originals[-1]),
                ("after-new-W", "bridge-modern", modern, first[0]),
            ):
                active = Session(label)
                restore_w(active, output / original, w, base_item)
                records = [
                    {"sequence": r.sequence, "payload_hex": r.payload.hex()}
                    for batch in journal.replay_batches()
                    for r in batch
                    if r.sequence > w["watermark"]
                ]
                active.replay(records)
                result = active.capture("readback-" + label)
                for key in (
                    "context_sha256",
                    "continuation",
                    "record_sha256",
                    "watermark",
                ):
                    assert result[key] == live[key], (label, key)
                assert result["proof_sha256"]["fixed_grid"] == live["proof_sha256"]["fixed_grid"]
                report.append(
                    {
                        "case": label,
                        "W": w["watermark"],
                        "D": result["watermark"],
                        "registered_gate": gate,
                        "raw": terminal_meta["raw_odom"],
                        "H": bridge["pose"],
                        "fixed_grid": result["proof_sha256"]["fixed_grid"],
                    }
                )
                if label == "after-new-W":
                    next_physical = (moved[0], moved[1], moved[2] + 0.012)
                    pair = []
                    for _ in range(2):
                        w = witness_now(active, terminal, terminal)
                        base = deserialize_message(bytes.fromhex(w["odom"]), TransformStamped)
                        base.transform.rotation.z = math.sin(next_physical[2] / 2)
                        base.transform.rotation.w = math.cos(next_physical[2] / 2)
                        w["odom"] = serialize_message(base).hex()
                        pair.append(w)
                        active.spin(0.04)
                    proof = qualify(active, terminal, pair)
                    start_witnessed(active, terminal, proof)
                    send(active, terminal, next_physical)
                    next_records = persist(active, journal)
                    nmeta = decode(next_records[-1])[1]
                    child = nmeta["continuation"]["bridge"]
                    assert (child["previous"], child["through"], child["parent"]) == (
                        bridge["id"],
                        live["watermark"],
                        live["record_sha256"],
                    )
                    assert abs(child["pose"][2] - angle + 0.012) < 1e-8
                    assert (
                        next_records[-1]["sequence"]
                        == live["watermark"] + 1
                        == journal.committed_through
                    )
                    report.append(
                        {
                            "case": "second-live-durable",
                            "D": journal.committed_through,
                            "previous_H": bridge["pose"],
                            "H": child["pose"],
                        }
                    )
                active.close()
                active = None
            for label, physical in (
                ("canonical-control", old),
                ("uncorrected-control", new),
            ):
                active = Session(label)
                restore_w(active, output / "bridge-original", before_cut, originals[-1])
                pair = []
                for seq in (435, 436):
                    pair.append(witness_now(active, sources[seq], originals[-1]))
                    active.spin(0.04)
                proof = qualify(active, originals[-1], pair)
                start_witnessed(active, originals[-1], proof)
                send(active, sources[436], physical)
                control = active.capture(label + "-cut")
                cmeta = json.loads(bytes.fromhex(control["context_hex"]))
                assert all(abs(x) < 1e-9 for x in cmeta["continuation"]["bridge"]["pose"])
                equal = cmeta["persistent_state_sha256"] == first_meta["persistent_state_sha256"]
                assert equal == (label == "canonical-control"), (label, equal)
                report.append(
                    {
                        "case": label,
                        "persistent_equal": equal,
                        "digest": cmeta["persistent_state_sha256"],
                    }
                )
                active.close()
                active = None
        finally:
            if active is not None:
                active.close()
            rclpy.shutdown()
            (output / "summary.json").write_text(json.dumps(report, indent=2))
        print("BRIDGE_SDK_VERIFIED", json.dumps(report), flush=True)
        return

    if car_replay:
        active = None
        try:
            evidence = Path(os.environ["CAR_REPLAY_EVIDENCE"])
            cut = json.loads(Path(os.environ["CAR_REPLAY_CUT"]).read_text())
            records = json.loads(Path(os.environ["CAR_REPLAY_RECORDS"]).read_text())
            records = [
                {"sequence": item["sequence"], "payload_hex": item["payload_hex"]}
                for item in records
            ]
            tail = [item for item in records if item["sequence"] > cut["watermark"]]
            assert cut["watermark"] == 247 and len(tail) == 215 and tail[-1]["sequence"] == 462
            # Exact same tf2 composition as native prepare_observation; field-level red evidence.
            raw, metadata, scan, transforms = decode(tail[0])
            extrinsic = deserialize_message(
                bytes.fromhex(metadata["base_laser_cdr_hex"]), TransformStamped
            )
            diagnostic = Buffer()
            diagnostic.set_transform(transforms[0], "durable-source")
            diagnostic.set_transform_static(extrinsic, "durable-source")
            differences = {}
            for name, original in (("odom", transforms[0]), ("laser", transforms[1])):
                rebuilt = diagnostic.lookup_transform(
                    original.header.frame_id,
                    original.child_frame_id,
                    rclpy.time.Time.from_msg(scan.header.stamp),
                )
                for group in ("translation", "rotation"):
                    actual, expected = (
                        getattr(rebuilt.transform, group),
                        getattr(original.transform, group),
                    )
                    for axis in ("x", "y", "z", "w") if group == "rotation" else ("x", "y", "z"):
                        x, y = getattr(actual, axis), getattr(expected, axis)
                        if x != y:
                            differences[name + "." + group + "." + axis] = {
                                "reconstructed": x,
                                "source": y,
                                "delta": x - y,
                                "reconstructed_hex": x.hex(),
                                "source_hex": y.hex(),
                            }
            (output / "tf-differences.json").write_text(json.dumps(differences, indent=2) + "\n")
            assert differences, "fixture no longer reproduces the field-level TF mismatch"
            active = Session("car-replay")
            active.command(
                "restore",
                map_id=cut["map_id"],
                content_generation=cut["content_generation"],
                prefix=str(evidence),
                cut=cut,
            )
            if os.environ.get("CAR_REPLAY_EXPECT_RED") == "1":
                failure = active.replay(tail[:1], success=False)
                assert "reconstructed exact TF differs from source" in failure["error"], failure
                assert active.state()["completed"] == 247
                (output / "first-failure.json").write_text(json.dumps(failure, indent=2) + "\n")
                report.append(
                    {
                        "case": "car-source248-red",
                        "through": 247,
                        "error": failure["error"],
                        "fields": differences,
                    }
                )
            else:
                # A valid outer batch cannot make physically inconsistent/nonfinite TF safe.
                for defect, expected in (
                    ("translation", "record TF physical translation differs"),
                    ("nonfinite", "nonfinite durable TF"),
                    ("stamp", "record exact TF identity"),
                ):
                    negative = Session("car-invalid-" + defect)
                    try:
                        negative.command(
                            "restore",
                            map_id=cut["map_id"],
                            content_generation=cut["content_generation"],
                            prefix=str(evidence),
                            cut=cut,
                        )
                        raw, _meta, _source_scan, source_tf = decode(tail[0])
                        sizes = unpack_from("<4I", raw, 20)
                        offset = 36
                        parts = []
                        for size in sizes:
                            parts.append(raw[offset : offset + size])
                            offset += size
                        changed = source_tf[1]
                        if defect == "translation":
                            changed.transform.translation.x += 0.001
                        if defect == "nonfinite":
                            changed.transform.translation.x = math.nan
                        if defect == "stamp":
                            changed.header.stamp.nanosec += 1
                        parts[3] = serialize_message(changed)
                        payload = pack(
                            "<8sIQ4I", b"MVOBSRC\0", 1, 248, *map(len, parts)
                        ) + b"".join(parts)
                        failure = negative.replay(
                            [{"sequence": 248, "payload_hex": payload.hex()}],
                            success=False,
                        )
                        assert expected in failure["error"], failure
                        assert negative.state()["completed"] == 247 and negative.state()["poisoned"]
                        report.append(
                            {
                                "case": "car-invalid-" + defect,
                                "rejected_at": 247,
                                "error": failure["error"],
                            }
                        )
                    finally:
                        negative.close()
                for index in range(0, len(tail), 16):
                    active.replay(tail[index : index + 16])
                assert active.state()["completed"] == 462 and not active.state()["poisoned"]
                count = len([row for row in active.rows if row["kind"] == "journal_replayed"])
                assert count == 215
                for index in range(0, len(tail), 16):
                    active.replay(tail[index : index + 16])
                assert (
                    len([row for row in active.rows if row["kind"] == "journal_replayed"]) == count
                )
                final = active.capture("car-D462")
                assert final["watermark"] == 462
                last = json.loads(bytes.fromhex(final["context_hex"]))
                assert last == decode(tail[-1])[1]
                report.append(
                    {
                        "case": "car-all-durable-tail",
                        "baseline_w": 247,
                        "through": 462,
                        "exact_terminal_metadata": True,
                        "per_record_structural_proof": True,
                        "tail_once": 215,
                        "live_started": False,
                    }
                )
        finally:
            if active is not None:
                active.close()
            rclpy.shutdown()
            (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
        print("CAR_REPLAY_CONTRACT_FINISHED", json.dumps(report), flush=True)
        return

    if restore:
        active = None
        try:
            identity = dict(map_id="capacity", content_generation=7)
            active = Session("capacity-live")
            active.command("restore", prefix="", cut=None, **identity)
            active.command("start_live", through=0, basis="continuous_odom_same_position")
            for _ in range(14):
                active.scan(0.0, fast=True)
            active.scan(0.01, oversized=True)
            active.scan(0.02)
            active.spin(1.1)
            active.scan(0.8, oversized=True)
            refused = active.capture("capacity-tail")
            _, batch = active.drain()
            records = batch["records"]
            assert refused["watermark"] == len(records)
            for index, registered in ((-3, False), (-1, True)):
                meta = decode(records[index])[1]
                assert meta["sdk_registered"] is registered
                assert meta["fixed_status"] == 3 and meta["fixed_rejection"] == "raster_extent"
                assert meta["error"] == "" and meta["fixed_protocol"] == 1
            assert decode(records[-2])[1]["fixed_status"] == 0
            active.ack.publish(UInt64(data=len(records)))
            active.spin(0.1)
            active.scan(0.81)
            _, batch = active.drain()
            tail = batch["records"]
            assert len(tail) == 1 and decode(tail[0])[1]["fixed_status"] == 0
            final = active.capture("capacity-final")
            active.close()
            active = None
            for label, cut in (("from-empty", None), ("from-rejection", refused)):
                active = Session(label)
                active.command(
                    "restore",
                    prefix=str(output / "capacity-tail") if cut else "",
                    terminal_sha256=refused["record_sha256"] if cut else "",
                    cut=cut,
                    **identity,
                )
                if not cut:
                    active.replay(records)
                    active.replay(records)
                active.replay(tail)
                saved = active.capture(label + "-cut")
                assert saved["continuation"] == final["continuation"]
                assert saved["proof_sha256"]["fixed_grid"] == final["proof_sha256"]["fixed_grid"]
                active.close()
                active = None
            for label, key, replacement in (
                ("old", b"fixed_protocol", b"other_protocol"),
                ("forged", b"raster_extent", b"hit_footprint"),
            ):
                active = Session(label)
                active.command("restore", prefix="", cut=None, **identity)
                raw = bytes.fromhex(records[-1]["payload_hex"])
                altered = raw.replace(key, replacement, 1)
                assert altered != raw and len(altered) == len(raw)
                active.replay(
                    records[:-1] + [dict(records[-1], payload_hex=altered.hex())], success=False
                )
                assert active.state()["poisoned"]
                active.close()
                active = None
            active = Session("live-A")
            active.command(
                "restore",
                map_id="restore-map",
                content_generation=7,
                prefix="",
                cut=None,
            )
            active.command("start_live", through=0, basis="continuous_odom_same_position")
            active.scan(0.0)
            for _ in range(14):
                active.scan(0.0, fast=True)
            active.wait(
                lambda: active.cells and 3 in active.cells[-1][68:],
                "real baseline candidate",
            )
            (output / "A-baseline-preview.cells").write_bytes(active.cells[-1])
            base = active.capture("A-baseline")
            w = base["watermark"]
            assert 1 in (output / "A-baseline.fixed-grid").read_bytes()
            for _ in range(30):
                active.scan(0.8, fast=True)
            stable = active.capture("A-stable")
            stable_w = stable["watermark"]
            assert 4 in (output / "A-stable.fixed-grid").read_bytes()
            for _ in range(14):
                active.scan(0.8, fast=True)
            final = active.capture("A-tail")
            (output / "A-final-preview.cells").write_bytes(active.cells[-1])
            journal = ObservationJournal(
                Path(os.environ["NATIVE_JOURNAL_RUNTIME"]),
                "restore-map",
                7,
                max_bytes=2000000,
            )
            batches = []
            records = []
            while True:
                _, batch = active.drain()
                if not batch["records"]:
                    break
                journal.append(
                    batch["first_sequence"],
                    [bytes.fromhex(item["payload_hex"]) for item in batch["records"]],
                )
                batches.append(batch)
                records.extend(batch["records"])
                active.ack.publish(UInt64(data=batch["last_sequence"]))
                active.spin(0.05)
            assert journal.synced_cut(final["watermark"]).watermark == final["watermark"]
            durable = [
                {"sequence": item.sequence, "payload_hex": item.payload.hex()}
                for item in journal.read_after(0)
            ]
            assert durable == records
            records = durable
            terminal = decode(records[-1])[1]
            assert any(decode(item)[1]["sdk_registered"] for item in records[w:])
            assert any(not decode(item)[1]["sdk_registered"] for item in records[w:])
            (output / "durable-batches.json").write_text(json.dumps(batches, indent=2) + "\n")
            source = active
            active = None
            source.close()
            for label, version in (("stock-compat", None), ("v2-compat", 2)):
                old = output / label
                for ext in (".posegraph", ".data"):
                    shutil.copyfile(str(output / "A-baseline") + ext, str(old) + ext)
                if version == 2:
                    raw = (output / "A-baseline.fixed").read_bytes()
                    offset = 28

                    def read_text(raw=raw):
                        nonlocal offset
                        length = unpack_from("<I", raw, offset)[0]
                        offset += 4
                        value = raw[offset : offset + length]
                        offset += length
                        return pack("<I", length) + value

                    reference = read_text()
                    digest = read_text()
                    offset += 24 + 32 + 32
                    anchor_start = offset
                    count = unpack_from("<I", raw, offset)[0]
                    offset += 4
                    for _ in range(count):
                        read_text()
                        offset += 24
                    anchor_table = raw[anchor_start:offset]
                    checksum = ((14695981039346656037 ^ 255) * 1099511628211) & ((1 << 64) - 1)
                    payload = (
                        b"MVFIXED\0"
                        + pack("<IQQ", 2, 0, unpack_from("<Q", raw, 20)[0])
                        + reference
                        + digest
                    )
                    payload += (
                        pack("<3d4q4Q", 0.05, 0, 0, 0, 0, 1, 1, 1, 0, 0, checksum)
                        + anchor_table
                        + pack("<3I", 0, 0, 0)
                    )
                    payload = payload[:12] + pack("<Q", len(payload)) + payload[20:]
                    Path(str(old) + ".fixed").write_bytes(payload)
                    Path(str(old) + ".fixed-proof").write_bytes(
                        b"".join(
                            sha256(part).digest()
                            for part in (
                                payload,
                                Path(str(old) + ".posegraph").read_bytes(),
                                Path(str(old) + ".data").read_bytes(),
                            )
                        )
                    )
                active = Session(label)
                active.historical = True
                request = DeserializePoseGraph.Request(filename=str(old))
                request.match_type = request.START_AT_FIRST_NODE
                active.call(DeserializePoseGraph, "slam_toolbox/deserialize_map", request)
                assert Path(str(old) + ".restored").read_text() == (
                    "stock" if version is None else "fixed"
                )
                for x in (0.0, 0.01, 0.02, 0.03):
                    active.scan(x)
                state = active.state()
                assert (
                    not state["cell_owner"]
                    and state["assigned"] == state["completed"] == state["acked"] == 0
                )
                assert active.drain()[1]["records"] == []
                assert any(
                    row["kind"] == "historical_scan" and row["registered"] for row in active.rows
                )
                old_save = output / (label + "-saved")
                response = active.call(
                    SerializePoseGraph,
                    "slam_toolbox/serialize_map",
                    SerializePoseGraph.Request(filename=str(old_save)),
                )
                assert response.result == 0 and not Path(str(old_save) + ".journal-cut").exists()
                report.append(
                    {
                        "case": label,
                        "actual_callbacks": len(
                            [row for row in active.rows if row["kind"] == "historical_scan"]
                        ),
                        "journal_assigned": state["assigned"],
                        "journal_empty": True,
                        "save_without_cut": True,
                    }
                )
                active.close()
                active = None

            active = Session("transient-baseline-B")
            active.command(
                "restore",
                success=False,
                map_id="wrong-map",
                content_generation=7,
                prefix=str(output / "A-baseline"),
                cut=base,
            )
            active.command(
                "restore",
                map_id="restore-map",
                content_generation=7,
                prefix=str(output / "A-baseline"),
                cut=base,
            )
            probe = active.scan(0.8, pending=True)
            active.spin(0.20)
            active.dynamic.sendTransform(active.tf("odom", "base_link", probe.header.stamp, 0.8))
            active.spin(0.15)
            assert active.state()["completed"] == w
            failure = None
            for batch in batches:
                result = active.replay(batch["records"], success=False)
                failure = result
                break
            assert "persistent replay state differs" in failure["error"], failure
            state = active.state()
            assert state["poisoned"] and state["completed"] < final["watermark"]
            active.capture("B-rejected", success=False)
            report.append(
                {
                    "case": "delta22-transient-window-boundary",
                    "success": False,
                    "baseline_w": w,
                    "durable_through": journal.committed_through,
                    "last_verified": state["completed"],
                    "error": failure["error"],
                    "cut_rejected": True,
                    "journal_preserved": True,
                }
            )
            (output / "B-failure.json").write_text(json.dumps(failure, indent=2) + "\n")
            active.close()
            active = None
            active = Session("empty-C")
            active.command(
                "restore",
                map_id="restore-map",
                content_generation=7,
                prefix="",
                cut=None,
            )
            for batch in batches:
                active.replay(batch["records"])
            empty = active.capture("C-bootstrap")
            assert (
                empty["watermark"] == final["watermark"]
                and empty["reference_generation"] == final["reference_generation"]
            )
            assert (
                empty["owner_id"] == final["owner_id"]
                and empty["continuation"] == terminal["continuation"]
            )
            assert (output / "C-bootstrap.fixed-grid").read_bytes() == (
                output / "A-tail.fixed-grid"
            ).read_bytes()
            assert (
                next(row for row in reversed(active.rows) if row["kind"] == "journal_replayed")[
                    "anchor_digest"
                ]
                == terminal["anchor_digest"]
            )
            (output / "C-final-preview.cells").write_bytes(active.cells[-1])
            report.append(
                {
                    "case": "delta21",
                    "empty_owner_replayed": empty["watermark"],
                    "persistent_equal": True,
                    "anchor_digest_equal": True,
                    "stable_cells_present": True,
                }
            )
            active.close()
            active = None
            active = Session("stable-baseline-D")
            active.command(
                "restore",
                map_id="restore-map",
                content_generation=7,
                prefix=str(output / "A-stable"),
                cut=stable,
            )
            for batch in batches:
                active.replay(batch["records"])
            resumed = active.capture("D-replayed")
            assert (output / "D-replayed.fixed-grid").read_bytes() == (
                output / "A-tail.fixed-grid"
            ).read_bytes()
            assert resumed["continuation"] == terminal["continuation"]
            assert json.loads(bytes.fromhex(resumed["context_hex"])) == terminal
            count = len([row for row in active.rows if row["kind"] == "journal_replayed"])
            for batch in batches:
                active.replay(batch["records"])
            assert (
                len([row for row in active.rows if row["kind"] == "journal_replayed"])
                == count
                == final["watermark"] - stable_w
            )
            active.command(
                "start_live",
                success=False,
                through=final["watermark"] - 1,
                basis="continuous_odom_same_position",
            )
            terminal_item = batches[-1]["records"][-1]
            raw_stamp = decode(terminal_item)[1]["source_stamp_ns"]
            recorded_steady = decode(terminal_item)[1]["sampled_steady_ns"]
            witnesses = [
                witness(
                    terminal_item,
                    stamp=rclpy.time.Time(nanoseconds=raw_stamp + n).to_msg(),
                    steady=recorded_steady + n,
                )
                for n in (10_000_000, 20_000_000)
            ]
            start_witnessed(active, terminal_item, qualify(active, terminal_item, witnesses))
            active.scan(0.81)
            live = active.capture("D-live")
            _, new = active.drain()
            assert [item["sequence"] for item in new["records"]] == [final["watermark"] + 1]
            journal.append(
                final["watermark"] + 1,
                [bytes.fromhex(item["payload_hex"]) for item in new["records"]],
            )
            assert journal.committed_through == live["watermark"] == final["watermark"] + 1
            assert 4 in (output / "D-live.fixed-grid").read_bytes()
            report.append(
                {
                    "case": "delta25-and-W-continuation",
                    "baseline_w": stable_w,
                    "replayed_through": final["watermark"],
                    "replayed_count": count,
                    "live_watermark": live["watermark"],
                    "actual_new_sdk_registered": decode(new["records"][0])[1]["sdk_registered"],
                    "durable_through": journal.committed_through,
                    "persistent_equal": True,
                    "stable_cells_retained": True,
                }
            )
            active.close()
            active = None
            # The ordinary pre-journal Deserialize/first-live entry still works on a fresh owner.
            active = Session("ordinary-compat")
            request = DeserializePoseGraph.Request(filename=str(output / "A-baseline"))
            request.match_type = request.START_AT_FIRST_NODE
            active.call(DeserializePoseGraph, "slam_toolbox/deserialize_map", request)
            assert (output / "A-baseline.restored").read_text() == "fixed"
            active.scan(0.0)
            assert active.state()["completed"] == 1
            report.append({"case": "ordinary-deserialize-first-frame", "passed": True})
            active.close()
            active = None

        finally:
            if active is not None:
                active.close()
            rclpy.shutdown()
            (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
        print(
            "NATIVE_RESTORE_SHORT_CONTRACTS_PASSED_WITH_TRANSIENT_BOUNDARY",
            json.dumps(report),
            flush=True,
        )
        return

    active = None
    try:
        active = Session("normal")
        active.scan(0.0)
        active.scan(0.01)
        sealed_text, first = active.drain()
        assert [record["sequence"] for record in first["records"]] == [1, 2]
        a, b = [decode(record)[1] for record in first["records"]]
        assert a["sdk_registered"] and not b["sdk_registered"]
        assert a["fixed_status"] == b["fixed_status"] == 0
        active.scan(0.02, pending=True)
        pending = active.scan(0.03, pending=True)
        active.spin(0.1)
        cut_pending = active.capture("normal-pending")
        assert cut_pending["watermark"] == 2
        active.dynamic.sendTransform(active.tf("odom", "base_link", pending.header.stamp, 0.03))
        row = active.processed(pending)
        assert row["journal_assigned"] == row["journal_completed"] == 3
        active.scan(0.8)
        assert active.drain()[0] == sealed_text  # More real processing cannot change frozen export.
        active.ack.publish(UInt64(data=3))  # Invalid mid/future ACK cannot release first batch.
        active.spin(0.05)
        assert active.drain()[0] == sealed_text
        cut = active.capture("normal-final")
        assert cut["watermark"] == 4 and cut["acked_through"] == 0
        j = ObservationJournal(
            Path(os.environ["NATIVE_JOURNAL_RUNTIME"]), "normal", 0, max_bytes=1000000
        )
        payloads = [bytes.fromhex(item["payload_hex"]) for item in first["records"]]
        assert j.append(1, payloads).created
        assert not j.append(1, payloads).created
        active.ack.publish(UInt64(data=2))
        active.spin(0.05)
        second_text, second = active.drain()
        assert [item["sequence"] for item in second["records"]] == [3, 4]
        j.append(3, [bytes.fromhex(item["payload_hex"]) for item in second["records"]])
        assert j.synced_cut(cut["watermark"]).watermark == 4
        active.ack.publish(UInt64(data=2))
        active.spin(0.05)
        assert active.drain()[0] == second_text
        active.ack.publish(UInt64(data=4))
        active.spin(0.05)
        assert active.drain()[1]["records"] == []
        stale = output / "normal-final.restored"
        stale.write_text("fixed")
        request = DeserializePoseGraph.Request(filename=str(output / "normal-final"))
        request.match_type = request.START_AT_FIRST_NODE
        active.call(DeserializePoseGraph, "slam_toolbox/deserialize_map", request)
        assert not stale.exists(), "rejected late load left a false success marker"
        assert active.drain()[1]["records"] == []
        (output / "normal-batches.json").write_text(json.dumps([first, second], indent=2) + "\n")
        report.append(
            {
                "case": "delta15_16_18_19",
                "pending_unassigned_cut": 2,
                "final_w": 4,
                "first_actual_sdk_registered": a["sdk_registered"],
                "fixed_only": b["fixed_status"],
                "frozen_retry_identical": True,
                "durable_confirmed": j.committed_through,
            }
        )
        active.close()
        active = None
        if faults:
            active = Session("poison")
            active.scan(0.0)
            active.scan(0.01)
            old = active.capture("poison-cut")
            response = active.call(Trigger, "journal/test_fail_after_sdk", Trigger.Request())
            assert response.success
            failed = None
            for x in (0.8, 1.6, 2.4):
                # Use real elapsed time and real SDK acceptance; never force a graph result.
                active.spin(1.1)
                msg = active.scan(x, pending=True)
                active.spin(0.20)
                active.dynamic.sendTransform(active.tf("odom", "base_link", msg.header.stamp, x))
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                active.wait(
                    lambda stamp=stamp: any(
                        row["kind"] in ("journal_processed", "journal_failed")
                        and row["stamp_ns"] == stamp
                        for row in active.rows
                    ),
                    "actual SDK fault candidate",
                )
                row = next(
                    row
                    for row in active.rows
                    if row["kind"] in ("journal_processed", "journal_failed")
                    and row["stamp_ns"] == stamp
                )
                if row["kind"] == "journal_failed":
                    failed = row
                    break
            assert failed is not None, "no genuine SDK registration reached the fault point"
            assert (
                failed["journal_poisoned"]
                and failed["journal_completed"] == failed["journal_assigned"] - 1
            )
            _, batch = active.drain()
            error = decode(batch["records"][-1])[1]
            assert (
                error["sdk_registered"]
                and error["sdk_anchor_count"] == 2
                and error["fixed_status"] == 4
            )
            active.capture("poison-cut", success=False)
            tainted = ObservationJournal(
                Path(os.environ["NATIVE_JOURNAL_RUNTIME"]),
                "poison",
                0,
                max_bytes=1000000,
            )
            tainted.append(1, [bytes.fromhex(item["payload_hex"]) for item in batch["records"]])
            assert tainted.committed_through == failed["journal_assigned"]
            active.ack.publish(UInt64(data=batch["last_sequence"]))
            active.spin(0.05)
            assert active.drain()[1]["records"] == []
            active.capture("poison-cut", success=False)  # Durability ACK never clears poison.
            for field, suffix in (
                ("posegraph", ".posegraph"),
                ("data", ".data"),
                ("fixed", ".fixed"),
            ):
                assert (
                    sha256((output / ("poison-cut" + suffix)).read_bytes()).hexdigest()
                    == old["proof_sha256"][field]
                )
            report.append(
                {
                    "case": "delta17",
                    "sdk_mutation_confirmed": True,
                    "durable_tainted_through": tainted.committed_through,
                    "eligible_completed": failed["journal_completed"],
                    "exported_failure": error,
                    "cut_rejected": True,
                }
            )
            (output / "poison-batch.json").write_text(json.dumps(batch, indent=2) + "\n")
            active.close()
            active = None
    finally:
        if active is not None:
            active.close()
        rclpy.shutdown()
        (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print("NATIVE_JOURNAL_SHORT_CONTRACTS_PASSED", json.dumps(report), flush=True)


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[2] in (
        "--journal",
        "--journal-smoke",
        "--journal-sweep",
        "--journal-reanchor",
        "--journal-restore",
        "--journal-car-replay",
        "--journal-handoff",
        "--journal-tf-isolation",
    ):
        journal_scenarios(
            str(Path(sys.argv[1]).resolve()),
            faults=sys.argv[2] == "--journal",
            compensated=sys.argv[2] in ("--journal-sweep", "--journal-reanchor"),
            reanchor=sys.argv[2] == "--journal-reanchor",
            restore=sys.argv[2] == "--journal-restore",
            car_replay=sys.argv[2] == "--journal-car-replay",
            handoff=sys.argv[2] == "--journal-handoff",
            tf_isolation=sys.argv[2] == "--journal-tf-isolation",
        )
    else:
        main(str(Path(sys.argv[1]).resolve()))
