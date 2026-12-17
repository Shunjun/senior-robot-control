"""Launch serial and installation TF. The supervisor owns localization."""

import argparse
import json
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from launch import LaunchDescription


def build_launch_description(
    vendor_share: Path,
    *,
    config_path: Path,
) -> tuple["LaunchDescription", list[str]]:
    from launch import LaunchDescription
    from launch.actions import (
        EmitEvent,
        IncludeLaunchDescription,
        RegisterEventHandler,
    )
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch.launch_description_sources import PythonLaunchDescriptionSource

    launch_dir = vendor_share / "launch"
    car_mode = json.loads(config_path.read_bytes()).get("car_mode")
    # //Compatible: profiles without a model use the vendor YAML in both launches.
    arguments = {"car_mode": car_mode} if car_mode is not None else {}

    def include(filename):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / filename)),
            launch_arguments=arguments.items(),
        )

    failures: list[str] = []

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
            RegisterEventHandler(OnProcessExit(on_exit=stop_on_exit("Chassis launch process"))),
            include("base_serial.launch.py"),
            include("robot_mode_description.launch.py"),
        ]
    ), failures


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    args = parser.parse_args()
    try:
        from ament_index_python.packages import get_package_share_directory
        from launch import LaunchService

        description, failures = build_launch_description(
            Path(get_package_share_directory("turn_on_wheeltec_robot")),
            config_path=args.config,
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
