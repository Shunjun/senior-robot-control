"""Launch one vendor chassis and EKF with default-preserving C++ IMU correction."""

import argparse
from pathlib import Path
from typing import TYPE_CHECKING

CORRECTED_TOPIC = "/minimal_vehicle/imu_corrected"

if TYPE_CHECKING:
    from launch import LaunchDescription


# 组合厂商串口和模型启动项，保留 EKF 参数并将 IMU 输入改为校正话题。
def build_launch_description(
    vendor_share: Path,
    *,
    config_path: Path,
) -> tuple["LaunchDescription", list[str]]:
    """Keep installed wheel/TF/EKF parameters; replace only the IMU input topic."""
    from launch import LaunchDescription
    from launch.actions import (
        EmitEvent,
        IncludeLaunchDescription,
        RegisterEventHandler,
    )
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import Node

    launch_dir = vendor_share / "launch"

    # 从厂商启动目录加载指定的 Python 启动文件。
    def include(filename):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / filename)),
        )

    failures: list[str] = []
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[
            str(vendor_share / "config" / "ekf.yaml"),
            {
                "imu0": CORRECTED_TOPIC,
            },
        ],
        remappings=[("/odometry/filtered", "/odom_combined")],
        output="screen",
    )

    # 为指定进程生成带名称的退出回调。
    def stop_on_exit(label):
        # 正常关闭期间忽略退出事件，否则记录退出码并请求整体关闭。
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
            ekf,
        ]
    ), failures


# 定位厂商资源并运行启动服务，将异常退出和启动错误反馈给调用方。
def main() -> None:
    """Use the installed vendor fusion parameters throughout calibration and application."""
    parser = argparse.ArgumentParser(description=__doc__)
    # //Compatible: existing supervisor passes this path; only Agent reads calibration.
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
