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
from pathlib import Path
from struct import unpack_from
from uuid import uuid4


def fixed_cut(prefix):
    payload, graph, data, pixels = [
        Path(prefix + ext).read_bytes() for ext in (".fixed", ".posegraph", ".data", ".fixed-grid")
    ]
    assert all((payload, graph, data, pixels))
    receipt = b"".join(sha256(content).digest() for content in (payload, graph, data, pixels))
    assert Path(prefix + ".fixed-proof").read_bytes() == receipt
    magic, version, size, _ = unpack_from("<8sIQQ", payload)
    assert (magic, version, size) == (b"MVFIXED\0", 1, len(payload))
    offset = 28
    fields = []
    for _ in range(2):
        (length,) = unpack_from("<I", payload, offset)
        offset += 4
        fields.append(payload[offset : offset + length].decode())
        offset += length
    _, _, _, left, bottom, right, top, _, evidence, _, _ = unpack_from("<ddd4q4Q", payload, offset)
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
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    def run(prefix, saved, legacy=False):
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

        def transform(parent, child, stamp, x):
            message = TransformStamped()
            message.header.frame_id, message.child_frame_id = parent, child
            message.header.stamp = stamp
            message.transform.translation.x = x
            message.transform.rotation.w = 1.0
            return message

        def service(service_type, name, request):
            client = node.create_client(service_type, f"{namespace}/slam_toolbox/{name}")
            assert client.wait_for_service(timeout_sec=6.0), name
            pending = client.call_async(request)
            wait_for(pending.done, name)
            return pending.result()

        def send_scan(x):
            msg = LaserScan()
            msg.header.frame_id = "probe_laser"
            msg.header.stamp = node.get_clock().now().to_msg()
            stamp = stamp_ns(msg.header.stamp)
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
                msg.ranges.append(min(a, b))
            scanner.publish(msg)
            spin_for(0.20)
            dynamic_tf.sendTransform(transform("odom", "base_link", msg.header.stamp, x))
            wait_for(
                lambda: any(row.get("stamp_ns") == stamp for row in observations),
                f"stable observation for {stamp}",
            )
            row = next(entry for entry in observations if entry.get("stamp_ns") == stamp)
            assert row["beam_count"] == row["hit_count"] == 360, row
            assert row["geometry"] == "profile_missing", row
            spin_for(0.31)
            return row

        def check_raster(row):
            stamp = row["raster_stamp_ns"]
            wait_for(
                lambda: any(stamp_ns(grid.header.stamp) == stamp for grid in rasters),
                f"stable raster for {stamp}",
            )
            grid = next(grid for grid in rasters if stamp_ns(grid.header.stamp) == stamp)
            assert grid.info.width > 1 and 0 in grid.data
            return array("b", grid.data).tobytes()

        def check_tf(rows):
            expected = {row["stamp_ns"] + 500_000_000 for row in rows}
            wait_for(lambda: expected.issubset(transforms), "map-to-odom TF from all scans")

        try:
            static_tf.sendTransform(
                transform("base_link", "probe_laser", node.get_clock().now().to_msg(), 0.15)
            )
            wait_for(scanner.get_subscription_count, "SDK scan reader")
            assert any(
                endpoint.node_name == "slam_toolbox" and endpoint.node_namespace == namespace
                for endpoint in node.get_subscriptions_info_by_topic(parameters["scan_topic"])
            )
            if saved is None:
                rows = [send_scan(x) for x in (0.0, 0.01, 0.19, 0.20, 0.8)]
                assert [r["registered"] for r in rows] == [True, False, False, False, True], rows
                assert [r["anchor_count"] for r in rows] == [1, 1, 1, 1, 2], rows
                assert [r["anchor_id"] for r in rows] == [0, 0, 0, 0, 1], rows
                assert [r["graph_sequence"] for r in rows] == [1, 1, 1, 1, 2], rows
                assert len({r["anchor_digest"] for r in rows[:4]}) == 1
                assert rows[4]["anchor_digest"] != rows[0]["anchor_digest"]
                assert [r["evidence_revision"] for r in rows] == [1, 2, 3, 4, 5], rows
                assert poses == {rows[0]["stamp_ns"], rows[4]["stamp_ns"]}, poses
                check_tf(rows)
                pixels = check_raster(rows[-1])
                request = SerializePoseGraph.Request(filename=prefix)
                assert service(SerializePoseGraph, "serialize_map", request).result == 0
                digest, evidence, saved_pixels = fixed_cut(prefix)
                assert (digest, evidence, saved_pixels) == (rows[-1]["anchor_digest"], 5, pixels)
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
            assert restored["evidence_revision"] == saved["evidence_revision"] == 5, restored
            assert check_raster(restored) == fixed_cut(prefix)[2]
            rows = [send_scan(x) for x in (0.0, 0.01, 0.015, 0.02)]
            assert [r["registered"] for r in rows] == [True, False, False, False], rows
            assert all(r["anchor_id"] == 2 and r["anchor_count"] == 3 for r in rows), rows
            assert [r["evidence_revision"] for r in rows] == [6, 7, 8, 9], rows
            assert poses == {rows[0]["stamp_ns"]}
            check_tf(rows)
            pixels = check_raster(rows[-1])
            request = SerializePoseGraph.Request(filename=prefix + "-resumed")
            assert service(SerializePoseGraph, "serialize_map", request).result == 0
            assert fixed_cut(prefix + "-resumed") == (rows[-1]["anchor_digest"], 9, pixels)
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


if __name__ == "__main__":
    main(str(Path(sys.argv[1]).resolve()))
