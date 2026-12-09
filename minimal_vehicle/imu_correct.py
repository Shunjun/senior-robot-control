"""Publish fixed-bias Z gyro measurements with the old orientation marked unavailable."""

import argparse
import copy
import math
import re
import sqlite3
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

from minimal_vehicle.imu_calibrate import CaptureConfig
from minimal_vehicle.imu_calibration import Calibration, latest_calibration

if TYPE_CHECKING:
    from sensor_msgs.msg import Imu

CORRECTED_TOPIC = "/minimal_vehicle/imu_corrected"


def absolute_topic(topic: str) -> str:
    """Resolve a root-node topic and reject ambiguous or invalid ROS name segments."""
    name = topic if topic.startswith("/") else "/" + topic
    if any(not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_]*", part) for part in name[1:].split("/")):
        raise ValueError("IMU source must be a valid root-relative ROS topic")
    return name


@dataclass(frozen=True)
class Correction:
    """One validated, immutable calibration snapshot for a root-namespace source."""

    config: CaptureConfig
    record: Calibration

    @classmethod
    def read(cls, path: Path) -> "Correction":
        """Fail before ROS startup if the profile cannot serve this configured vehicle."""
        config = CaptureConfig.read(path)
        if absolute_topic(config.raw_topic) == CORRECTED_TOPIC:
            raise ValueError("corrected IMU output must differ from the raw source topic")
        config.prepare_database()
        record = latest_calibration(config.output_path, robot_id=config.robot_id)
        if (record.robot_id, record.source_topic) != (config.robot_id, config.raw_topic):
            raise ValueError("calibration vehicle/topic mismatch; recalibration required")
        if config.expected_frame_id is not None and record.frame_id != config.expected_frame_id:
            raise ValueError("calibration frame does not match configured expected frame")
        return cls(config, record)

    def transform(self, message: "Imu") -> "Imu":
        """Return an independent message; every source frame must match the saved IMU."""
        if message.header.frame_id != self.record.frame_id:
            raise ValueError("IMU frame does not match calibration frame")
        rate = message.angular_velocity.z - self.record.bias_z_rad_s
        if not math.isfinite(message.angular_velocity.z) or not math.isfinite(rate):
            raise ValueError("corrected IMU Z rate must be finite")
        result = copy.deepcopy(message)
        result.angular_velocity.z = rate
        result.orientation_covariance[0] = -1.0
        return result


def run(correction: Correction) -> None:
    """Bridge sensor input to a reliable output accepted by Humble EKF subscribers."""
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node(
            "minimal_vehicle_imu_correct", namespace="/", use_global_arguments=False
        )
        publisher = node.create_publisher(
            Imu, CORRECTED_TOPIC, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        )

        def receive(message):
            publisher.publish(correction.transform(message))

        node.create_subscription(
            Imu, absolute_topic(correction.config.raw_topic), receive, qos_profile_sensor_data
        )
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main() -> None:
    """Load the stored measurement once, then publish corrected IMU messages."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    args = parser.parse_args()
    try:
        run(Correction.read(args.config))
    except KeyboardInterrupt:
        pass
    except (OSError, sqlite3.Error, ValueError, TypeError, KeyError, ImportError) as exc:
        parser.exit(1, f"IMU correction failed: {exc}\n")


if __name__ == "__main__":
    main()
