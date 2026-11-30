"""Check real shared DTO construction, including exact negative locations/categories."""

from __future__ import annotations

import argparse
import importlib
import importlib.util
import json
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "tests" / "typing"
SOURCE_ROOTS = (
    ".",
    "contracts/src",
    "senior_control/src",
    "cloud/src",
    "ros2/src/senior_sensor_ingress",
    "ros2/src/senior_localization",
    "ros2/src/senior_mapping",
    "ros2/src/senior_motion_control",
    "ros2/src/senior_motion_estimation",
    "ros2/src/senior_navigation",
    "ros2/src/senior_perception",
    "ros2/src/senior_robot",
)
PORTABLE_TARGETS = (
    "ros2/src/senior_localization/senior_localization/live_mapping_reference.py",
    "ros2/src/senior_mapping/senior_mapping/backend_messages.py",
    "ros2/src/senior_mapping/senior_mapping/catalog_api.py",
    "ros2/src/senior_mapping/senior_mapping/messages.py",
    "ros2/src/senior_mapping/senior_mapping/runtime.py",
    "ros2/src/senior_motion_control/senior_motion_control/manual_control.py",
    "ros2/src/senior_motion_control/senior_motion_control/report_projection.py",
    "ros2/src/senior_motion_estimation/senior_motion_estimation/reference_messages.py",
    "ros2/src/senior_perception/senior_perception/learning_client.py",
    "ros2/src/senior_perception/senior_perception/learning_service.py",
    "ros2/src/senior_perception/senior_perception/learning_wire.py",
    "ros2/src/senior_robot/senior_robot/real_runtime.py",
    "senior_control/src/vehicle_manager/agent/local_clients.py",
    "senior_control/src/vehicle_manager/cli.py",
    "senior_control/src/vehicle_manager/deployment.py",
    "senior_control/src/vehicle_manager/media/camera_demand.py",
    "senior_control/src/vehicle_manager/media/camera_lease.py",
    "senior_control/src/vehicle_manager/observability.py",
    "senior_control/src/vehicle_manager/operator_actions.py",
    "senior_control/src/vehicle_manager/performance/monitor.py",
    "senior_control/src/vehicle_manager/platform_ports.py",
    "senior_control/src/vehicle_manager/service.py",
    "vehicle_core/diagnostics.py",
    "vehicle_core/launch_recovery.py",
    "vehicle_core/lifecycle_events.py",
    "vehicle_core/navigation_messages.py",
    "vehicle_core/operator_messages.py",
    "vehicle_core/process_resources.py",
    "vehicle_core/service_messages.py",
)
ROS_OWNER_TARGETS = (
    "ros2/src/senior_localization/senior_localization/hardware_reference.py",
    "ros2/src/senior_localization/senior_localization/live_mapping_reference.py",
    "ros2/src/senior_mapping/senior_mapping/backend_messages.py",
    "ros2/src/senior_mapping/senior_mapping/catalog_api.py",
    "ros2/src/senior_mapping/senior_mapping/messages.py",
    "ros2/src/senior_mapping/senior_mapping/native_session.py",
    "ros2/src/senior_mapping/senior_mapping/navigation_bridge.py",
    "ros2/src/senior_mapping/senior_mapping/ros_runtime.py",
    "ros2/src/senior_mapping/senior_mapping/runtime.py",
    "ros2/src/senior_mapping/senior_mapping/workspace.py",
    "ros2/src/senior_motion_control/senior_motion_control/command_node.py",
    "ros2/src/senior_motion_control/senior_motion_control/manual_control.py",
    "ros2/src/senior_motion_control/senior_motion_control/motion_core_output.py",
    "ros2/src/senior_motion_control/senior_motion_control/report_projection.py",
    "ros2/src/senior_motion_control/senior_motion_control/runtime_reports.py",
    "ros2/src/senior_motion_control/senior_motion_control/safety_node.py",
    "ros2/src/senior_motion_control/senior_motion_control/vehicle_diagnostics.py",
    "ros2/src/senior_motion_estimation/senior_motion_estimation/motion_observation_adapter.py",
    "ros2/src/senior_motion_estimation/senior_motion_estimation/reference_messages.py",
    "ros2/src/senior_navigation/senior_navigation/navigation_adapter.py",
    "ros2/src/senior_perception/senior_perception/learning_client.py",
    "ros2/src/senior_perception/senior_perception/learning_service.py",
    "ros2/src/senior_perception/senior_perception/learning_wire.py",
    "ros2/src/senior_robot/senior_robot/agent_adapter.py",
    "ros2/src/senior_robot/senior_robot/real_runtime.py",
    "senior_control/src/vehicle_manager/agent/local_clients.py",
    "senior_control/src/vehicle_manager/cli.py",
    "senior_control/src/vehicle_manager/deployment.py",
    "senior_control/src/vehicle_manager/media/camera_demand.py",
    "senior_control/src/vehicle_manager/media/camera_lease.py",
    "senior_control/src/vehicle_manager/observability.py",
    "senior_control/src/vehicle_manager/operator_actions.py",
    "senior_control/src/vehicle_manager/performance/monitor.py",
    "senior_control/src/vehicle_manager/platform_ports.py",
    "senior_control/src/vehicle_manager/service.py",
    "vehicle_core/diagnostics.py",
    "vehicle_core/launch_recovery.py",
    "vehicle_core/lifecycle_events.py",
    "vehicle_core/navigation_messages.py",
    "vehicle_core/operator_messages.py",
    "vehicle_core/process_resources.py",
    "vehicle_core/service_messages.py",
)

NEGATIVES = (
    "negative_missing_version.py",
    "negative_wrong_field.py",
    "negative_wrong_return.py",
    "negative_wrong_request_payload.py",
    "negative_wrong_response_data.py",
)
DIAGNOSTIC = re.compile(r"^(.+?):(\d+):(?:\d+:)? error: (.+)  \[([a-z-]+)\]$")
EXPECTATION = re.compile(r"# expect: ([a-z-]+)$")


def check() -> int:
    provenance(("ros2/src/senior_motion_control/senior_motion_control/runtime_reports.py",))
    expected: set[tuple[str, int, str]] = set()
    for name in NEGATIVES:
        count = 0
        path = FIXTURES / name
        for number, line in enumerate(path.read_text().splitlines(), 1):
            match = EXPECTATION.search(line)
            if match:
                expected.add((str(path.relative_to(ROOT)), number, match[1]))
                count += 1
        if not count:
            raise RuntimeError(f"{name} must declare a diagnostic location")
    environment = source_environment()
    targets = ["contracts/src/senior_contracts", "tests/typing/positive_producer_consumer.py"]
    targets.extend(f"tests/typing/{name}" for name in NEGATIVES)
    command = [
        sys.executable,
        "-m",
        "mypy",
        "--config-file",
        str(ROOT / "pyproject.toml"),
        "--no-namespace-packages",
        "--follow-imports=silent",
        "--no-incremental",
        "--show-error-codes",
        "--no-error-summary",
        "--no-pretty",
        "--no-color-output",
        *targets,
    ]
    result = subprocess.run(command, cwd=ROOT, env=environment, capture_output=True, text=True)
    observed: set[tuple[str, int, str]] = set()
    unexpected: list[str] = []
    for line in (result.stdout + result.stderr).splitlines():
        match = DIAGNOSTIC.match(line)
        if match:
            filename = Path(match[1])
            if filename.is_absolute():
                filename = filename.relative_to(ROOT)
            diagnostic = (str(filename), int(match[2]), match[4])
            if diagnostic in expected and diagnostic not in observed:
                observed.add(diagnostic)
            else:
                unexpected.append(line)
        elif ": note:" not in line and line.strip():
            unexpected.append(line)
    missing = expected - observed
    if result.returncode != 1 or missing or unexpected:
        print(result.stdout + result.stderr, end="")
        print(f"FAIL: mypy exit={result.returncode}; missing={sorted(missing)}")
        for line in unexpected:
            print(f"unexpected: {line}")
        return 1
    for filename, line, code in sorted(observed):
        print(f"expected diagnostic: {filename}:{line}: [{code}]")
    print(
        "PASS: shared contracts and positive fixture have zero errors; "
        f"all five negatives ({len(expected)} diagnostics) match their exact lines and categories."
    )
    return 0


def source_environment() -> dict[str, str]:
    """Prefer this checkout while retaining a sourced ROS overlay for SDK imports."""
    environment = dict(os.environ)
    paths = os.pathsep.join(str(ROOT / path) for path in SOURCE_ROOTS)
    environment["PYTHONPATH"] = paths + os.pathsep + environment.get("PYTHONPATH", "")
    environment["MYPYPATH"] = paths
    return environment


def provenance(targets: tuple[str, ...]) -> None:
    """Fail if an explicit target would resolve from another editable checkout."""
    sys.path[:0] = [str(ROOT / path) for path in SOURCE_ROOTS]
    print(f"source_root={ROOT}; python={sys.executable}", flush=True)
    for target in targets:
        path = (ROOT / target).resolve(strict=True)
        parts = Path(target).parts
        if parts[0] == "vehicle_core":
            module = ".".join(Path(target).with_suffix("").parts)
        elif parts[0] == "senior_control":
            module = ".".join(Path(target).with_suffix("").parts[2:])
        else:
            module = ".".join(Path(target).with_suffix("").parts[3:])
        spec = importlib.util.find_spec(module)
        if spec is None or spec.origin is None or Path(spec.origin).resolve() != path:
            raise RuntimeError(f"{module} resolved outside target: {spec}")
        print(f"explicit_target={target}; module={module}; source={path}", flush=True)


def owners(targets: tuple[str, ...]) -> int:
    provenance(targets)
    command = [
        sys.executable,
        "-m",
        "mypy",
        "--config-file",
        str(ROOT / "pyproject.toml"),
        "--no-incremental",
        "--no-namespace-packages",
        "--follow-imports=silent",
        "--show-error-codes",
        "--no-color-output",
        "--verbose",
        *targets,
    ]
    print("mypy_argv=" + json.dumps(command), flush=True)
    # Return the raw strict result. Historical errors never become a successful check.
    return subprocess.run(command, cwd=ROOT, env=source_environment()).returncode


def ros_sdk(install: Path) -> int:
    """Import every same-source generated interface and its real typesupport, without Nodes."""
    from rclpy.type_support import check_for_type_support

    prefix = install.resolve(strict=True)
    cmake = ROOT / "ros2/src/senior_interfaces/CMakeLists.txt"
    interfaces = re.findall(r'"(msg|srv)/([A-Za-z0-9_]+)\.(?:msg|srv)"', cmake.read_text())
    if sum(kind == "msg" for kind, _ in interfaces) != 26:
        raise RuntimeError("senior_interfaces message inventory changed from 26")
    if sum(kind == "srv" for kind, _ in interfaces) != 8:
        raise RuntimeError("senior_interfaces service inventory changed from 8")
    sha = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    print(f"source_sha={sha}; idl_source={cmake}; install={prefix}", flush=True)
    for name in (
        "rclpy",
        "ament_index_python",
        "geometry_msgs.msg",
        "nav_msgs.msg",
        "sensor_msgs.msg",
        "std_msgs.msg",
        "diagnostic_msgs.msg",
        "lifecycle_msgs.msg",
        "lifecycle_msgs.srv",
        "nav2_msgs.action",
        "tf2_ros",
    ):
        sdk = importlib.import_module(name)
        print(f"sdk={name}; source={sdk.__file__}", flush=True)
    for kind, name in interfaces:
        module = importlib.import_module(f"senior_interfaces.{kind}")
        interface = getattr(module, name)
        generated = importlib.import_module(interface.__module__)
        location = Path(generated.__file__).resolve()
        if not location.is_relative_to(prefix):
            raise RuntimeError(f"{name} uses foreign generated source: {location}")
        check_for_type_support(interface)
        print(f"interface={kind}/{name}; generated={location}; typesupport=loaded", flush=True)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode", choices=("fixtures", "portable", "ros-owners", "ros-sdk"), default="fixtures"
    )
    parser.add_argument("--ros-install", type=Path)
    args = parser.parse_args()
    if args.mode == "portable":
        return owners(PORTABLE_TARGETS)
    if args.mode == "ros-owners":
        return owners(ROS_OWNER_TARGETS)
    if args.mode == "ros-sdk":
        if args.ros_install is None:
            parser.error("--ros-install is required for ros-sdk")
        return ros_sdk(args.ros_install)
    return check()


if __name__ == "__main__":
    raise SystemExit(main())
