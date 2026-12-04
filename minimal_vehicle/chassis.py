"""Launch the default vendor chassis, optionally with the project's calibrated IMU input."""

import argparse
import sys
from pathlib import Path
from typing import TYPE_CHECKING

from minimal_vehicle.imu_correct import CORRECTED_TOPIC, Correction

if TYPE_CHECKING:
    from launch import LaunchDescription


def build_launch_description(
    vendor_share: Path,
    *,
    config_path: Path | None = None,
    calibrated: bool = False,
) -> tuple["LaunchDescription", list[str]]:
    """Build one default chassis tree; validate an opted-in profile before launch actions."""
    if calibrated:
        if config_path is None:
            raise ValueError("--config is required with --calibrated-imu")
        Correction.read(config_path)

    from launch import LaunchDescription
    from launch.actions import (
        EmitEvent,
        ExecuteProcess,
        IncludeLaunchDescription,
        RegisterEventHandler,
    )
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import Node

    launch_dir = vendor_share / "launch"

    def include(filename):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_dir / filename)))

    failures: list[str] = []
    if not calibrated:
        return LaunchDescription([include("turn_on_wheeltec_robot.launch.py")]), failures

    assert config_path is not None
    corrector = ExecuteProcess(
        cmd=[
            sys.executable,
            "-m",
            "minimal_vehicle.imu_correct",
            "--config",
            str(config_path.resolve()),
        ],
        output="screen",
    )
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[
            str(vendor_share / "config" / "ekf.yaml"),
            {
                "imu0": CORRECTED_TOPIC,
                "imu0_config": [False] * 11 + [True, False, False, False],
            },
        ],
        remappings=[("/odometry/filtered", "/odom_combined")],
        output="screen",
    )

    def stop_on_exit(label):
        def exited(event, context):
            if context.is_shutdown:
                return []
            reason = f"{label} exited unexpectedly (code {event.returncode})"
            failures.append(reason)
            return [EmitEvent(event=Shutdown(reason=reason))]

        return exited

    return LaunchDescription(
        [
            RegisterEventHandler(
                OnProcessExit(target_action=corrector, on_exit=stop_on_exit("IMU correction"))
            ),
            RegisterEventHandler(OnProcessExit(target_action=ekf, on_exit=stop_on_exit("EKF"))),
            include("base_serial.launch.py"),
            include("robot_mode_description.launch.py"),
            corrector,
            ekf,
        ]
    ), failures


def main() -> None:
    """Use the installed vendor defaults; opt in explicitly to the single corrected EKF."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--calibrated-imu", action="store_true")
    args = parser.parse_args()
    try:
        if args.calibrated_imu:
            if args.config is None:
                raise ValueError("--config is required with --calibrated-imu")
            Correction.read(args.config)
        from ament_index_python.packages import get_package_share_directory
        from launch import LaunchService

        description, failures = build_launch_description(
            Path(get_package_share_directory("turn_on_wheeltec_robot")),
            config_path=args.config,
            calibrated=args.calibrated_imu,
        )
        service = LaunchService(argv=[])
        service.include_launch_description(description)
        result = service.run()
        if failures:
            parser.exit(1, "; ".join(failures) + "\n")
        if result:
            parser.exit(result)
    except (OSError, ValueError, TypeError, KeyError, ImportError) as exc:
        parser.exit(1, f"chassis startup failed: {exc}\n")


if __name__ == "__main__":
    main()
