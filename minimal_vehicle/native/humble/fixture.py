"""Exercise the candidate on an externally isolated Humble ROS domain."""

import json
import math
import shutil
import subprocess
import sys
import tempfile
import time
from array import array
from hashlib import sha256
from itertools import pairwise
from pathlib import Path
from struct import unpack_from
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
        tf_args = ["-r", f"/tf:={namespace}/tf", "-r", f"/tf_static:={namespace}/tf_static"]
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
                    assert all(pixel(x, y) not in (3, 4) for y in (-0.2, 0.0, 0.2)), (x, row)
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
                    assert all(pixel(x, y) not in (3, 4) for y in (-0.2, 0.0, 0.2)), (x, row)
            live_pixels = check_raster(row)
            assert 4 not in live_pixels, "single origin created stable evidence"
            request = SerializePoseGraph.Request(filename=prefix)
            assert service(SerializePoseGraph, "serialize_map", request).result == 0
            digest, evidence, saved_pixels = fixed_cut(prefix)
            assert (digest, evidence) == (row["anchor_digest"], row["evidence_revision"])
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
                assert (digest, evidence) == (row["anchor_digest"], row["evidence_revision"])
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
            print("INFERRED_TAIL_VERIFIED", {"restored": saved is not None, "cut": hit}, flush=True)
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
                assert [r["registered"] for r in rows] == [True, False, False, False, True], rows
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
            wait_for(lambda: any(r["kind"] == "restore" for r in observations), "restored graph")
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
            assert (digest, evidence) == (rows[-1]["anchor_digest"], rows[-1]["evidence_revision"])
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
        run(str(Path(scratch) / "second-origin"), None, wall_episode=True, second_view=True)


if __name__ == "__main__":
    main(str(Path(sys.argv[1]).resolve()))
