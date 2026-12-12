"""Manually measure and store stationary IMU Z bias without vehicle control."""

import argparse
import json
import math
import sqlite3
import time
from dataclasses import asdict, dataclass
from pathlib import Path

from minimal_vehicle.database import Database, database_path
from minimal_vehicle.imu_calibration import Calibration, StationaryCapture, save_calibration


@dataclass(frozen=True)
class CaptureConfig:
    """Local subscription identity and the shared database destination."""

    robot_id: str
    odom_topic: str
    raw_topic: str
    output_path: Path
    expected_frame_id: str | None
    legacy_profile: Path | None

    # 从车辆配置解析话题和存储路径，区分实车数据库与旧标定文件。
    @classmethod
    def read(cls, path: Path) -> "CaptureConfig":
        """Resolve optional calibration settings relative to the existing vehicle JSON."""
        path = path.resolve()
        config = json.loads(path.read_text(encoding="utf-8"))
        options = config.get("imu_calibration", {})
        if not isinstance(options, dict):
            raise ValueError("imu_calibration must be an object")
        robot_id, odom_topic = config["robot_id"], config["odom_topic"]
        raw_topic = options.get("raw_topic", "/imu/data_raw")
        frame_id = options.get("expected_frame_id")
        for value in (robot_id, odom_topic, raw_topic):
            if not isinstance(value, str) or not value.strip():
                raise ValueError("robot_id, odom_topic and raw_topic must be nonempty strings")
        if frame_id is not None and (not isinstance(frame_id, str) or not frame_id.strip()):
            raise ValueError("expected_frame_id must be a nonempty string")
        # //Compatible: output_path names the legacy import source only.
        output = path.parent / options.get("output_path", path.name + ".imu-calibration.json")
        protected = [
            path,
            path.parent / config.get("driving_settings_path", path.name + ".driving.json"),
        ]
        if output.resolve() in [item.resolve() for item in protected]:
            raise ValueError(
                "calibration output must differ from vehicle config and driving settings"
            )
        return cls(
            robot_id,
            odom_topic,
            raw_topic,
            database_path(config, path.parent),
            frame_id,
            None if config.get("kind") == "real" else output,
        )

    # 打开数据库并在存在旧配置时导入标定及任务历史。
    def prepare_database(self) -> Database:
        """Import at a persistence boundary; parsing config remains read-only."""
        from minimal_vehicle.data_import import import_legacy

        database = Database(self.output_path)
        if self.legacy_profile is None:
            return database
        import_legacy(
            database,
            robot_id=self.robot_id,
            source_topic=self.raw_topic,
            calibration=self.legacy_profile,
            jobs=Path(str(self.legacy_profile.resolve()) + ".jobs.json"),
        )
        return database


# 校验秒和纳秒字段后合并为 ROS 纳秒时间戳。
def _stamp_ns(message) -> int:
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError("invalid sensor timestamp")
    return stamp.sec * 1_000_000_000 + stamp.nanosec


# 在限时窗口内订阅里程计与 IMU，结束时销毁节点并关闭 ROS 上下文。
def capture(config: CaptureConfig, duration: float) -> Calibration:
    """Subscribe in the current ROS domain; imports occur only for an actual capture."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node("minimal_vehicle_imu_calibrate")
        started = time.monotonic()
        measurement = StationaryCapture(
            robot_id=config.robot_id,
            source_topic=config.raw_topic,
            duration=duration,
            started=started,
            expected_frame_id=config.expected_frame_id,
        )

        # 将轮速、转速及消息时间和本地接收时间交给静止检查。
        def odometry(message):
            twist = message.twist.twist
            measurement.observe_odometry(
                stamp_ns=_stamp_ns(message),
                linear=twist.linear.x,
                angular=twist.angular.z,
                received=time.monotonic(),
            )

        # 提交 IMU 坐标系、时间和 Z 轴角速度样本。
        def imu(message):
            measurement.observe_imu(
                stamp_ns=_stamp_ns(message),
                frame_id=message.header.frame_id,
                gyro_z=message.angular_velocity.z,
                received=time.monotonic(),
            )

        node.create_subscription(Odometry, config.odom_topic, odometry, qos_profile_sensor_data)
        node.create_subscription(Imu, config.raw_topic, imu, qos_profile_sensor_data)
        deadline = measurement.started + duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
            deadline = measurement.started + duration
        if not rclpy.ok():
            raise ValueError("ROS stopped before calibration completed")
        return measurement.finish(received=time.monotonic())
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


# 执行一次测量并保存合格结果，输出尚未应用到运行中车辆的标定信息。
def main() -> None:
    """Measure once and store; the saved result is not applied to the running vehicle."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument(
        "--duration", type=float, default=30.0, help="manual sampling seconds (default: 30)"
    )
    args = parser.parse_args()
    try:
        if not math.isfinite(args.duration) or args.duration <= 0:
            raise ValueError("duration must be finite and positive")
        config = CaptureConfig.read(args.config)
        config.prepare_database()
        print(
            "Keep vehicle and support surface stationary; measuring only, with no control output.",
            flush=True,
        )
        from minimal_vehicle.imu_job_storage import profile_lock

        # //Compatible: retain the CLI's duration and output; share the web transaction lock.
        target = config.output_path.resolve()
        with profile_lock(target):
            record = capture(config, args.duration)
            save_calibration(target, record)
    except (OSError, sqlite3.Error, ValueError, TypeError, KeyError, ImportError) as exc:
        parser.exit(1, f"calibration failed: {exc}\n")
    except KeyboardInterrupt:
        parser.exit(130, "calibration cancelled; previous profile retained\n")
    print(
        json.dumps(
            {"profile_path": str(config.output_path), "applied": False, **asdict(record)},
            allow_nan=False,
        )
    )


if __name__ == "__main__":
    main()
