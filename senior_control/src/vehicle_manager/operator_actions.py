"""Fixed operator actions; Shell owns syntax and interactive input.

The installed platform supplies actual per-invocation effects. This module never
imports the legacy SDK or selects a second database/runtime owner.
"""

import sys
from dataclasses import replace
from pathlib import Path
from typing import TextIO

from vehicle_core.operator_messages import (
    DOCKER_OPERATOR_REQUEST,
    DeploymentArtifact,
    DockerPairRequest,
    DockerReadRequest,
    DockerRollbackRequest,
    DockerStatusRequest,
    OperatorMetadata,
)
from vehicle_manager import cli
from vehicle_manager.platform_ports import DockerOperatorPorts, OperatorPorts


def main(arguments: list[str], *, ports: OperatorPorts, secret_input: TextIO = sys.stdin) -> int:
    """Private positional action protocol, deliberately not an operator argparse."""
    if len(arguments) != 7:
        print("Invalid normalized operator request.", file=sys.stderr)
        return 2
    action, selection, path, headless, dry_run, cloud_url, name = arguments
    if (
        action
        not in {
            "start",
            "stop",
            "status",
            "doctor",
            "deploy",
            "pair",
            "pair-preflight",
            "log-route",
        }
        or selection not in {"profile", "control-dir"}
        or headless not in {"true", "false"}
        or dry_run not in {"true", "false"}
        or not path
    ):
        print("Invalid normalized operator request.", file=sys.stderr)
        return 2
    if action == "pair":
        # The old _pair callback binds its own getpass; use the same canonical
        # implementation with this invocation's stdin effect instead.
        ports = replace(ports, getpass=lambda _: read_pair_code(secret_input))
        pair_ports = ports
        ports = replace(
            ports, pair=lambda profile, url, name: cli._pair(profile, url, name, ports=pair_ports)
        )
    return cli.execute(
        action,
        profile_path=Path(path) if selection == "profile" else None,
        control_dir=Path(path) if selection == "control-dir" else None,
        headless=headless,
        dry_run=dry_run == "true",
        cloud_url=cloud_url,
        name=name,
        native_only=True,
        ports=ports,
    )


def docker_action(
    *,
    ports: OperatorPorts,
    runtime_ports: DockerOperatorPorts | None = None,
    source: TextIO = sys.stdin,
) -> int:
    """One fixed request from Shell, using original container runtime owners.

    Host systemd stays in Shell. The mapped filesystem is written only by the
    original atomic install owner; receipts fence rollback to those exact files.
    """
    import json
    import re
    import stat

    from vehicle_manager import deployment, vehicle_runtime
    from vehicle_manager.profile import load_profile

    try:
        request = DOCKER_OPERATOR_REQUEST.validate_json(source.readline())
        action = request.action
        root = Path(request.host_root)
        mapped = Path(request.runtime_root)
        inspection = request.inspection
        container = request.container
        docker = request.docker
        if (
            not isinstance(container, str)
            or not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]{0,127}", container)
            or not Path(docker).is_absolute()
            or inspection.state is None
            or not inspection.state.running
            or deployment.container_directory(root, inspection.mounts) != mapped
        ):
            raise ValueError("invalid running-container binding")
        profile = load_profile(mapped / "config.json", control_dir=root)
        if profile.kind != "real":
            raise ValueError("Docker simulation is not supported")
        if profile.container not in {None, container}:
            raise ValueError("selected container differs from configuration")
        profile = profile.model_copy(update={"container": container})
        unit = cli._unit(root / "config.json")
        runtime = deployment.runtime_profile(profile, mapped)
        contents = ""
        if action in {"unit", "preview", "install", "start-check"}:
            # //Compatible: former injected port shapes remain accepted; no legacy callbacks run.
            deployment._validate_paths(
                profile, mapped, max_path=runtime_ports.max_path if runtime_ports else 100
            )
            contents = deployment.render_service(
                profile,
                str(mapped.stat().st_uid),
                container_root=mapped,
                docker_executable=docker,
                start_container=False,
            )
        if action == "metadata":
            print(OperatorMetadata(unit=unit, user=False).model_dump_json())
        elif action == "unit":
            print(contents, end="")
        elif action == "preview":
            vehicle_runtime.validate(runtime)
            print(f"Environment: {root / 'agent.env'}")
            print(f"Service: {root / unit} (linked by systemd on the host)")
            print(f"Runtime data directory: {mapped}")
            print(contents)
        elif isinstance(request, DockerReadRequest) and action == "install":
            # The host checks Linux/root and link ownership before this request.
            # Re-check the mounted original directory/credentials, preserving UID.
            if not vehicle_runtime.host_stopped(request.properties):
                raise ValueError("host service shutdown has not been confirmed")
            if (
                mapped / unit
            ).exists() and "ProjectLink=true" not in request.properties.splitlines():
                raise ValueError("unlinked deployment artifacts require recovery")
            deployment.private_directory(mapped)
            vehicle_runtime.validate(runtime)
            vehicle_runtime.check_environment(runtime)
            vehicle_runtime.stopped(runtime)
            from vehicle_manager.agent.pairing import read_credentials

            read_credentials(mapped / "device.json")
            if (mapped / "device.json").stat().st_uid != mapped.stat().st_uid:
                raise ValueError("credentials and control directory must have the same owner")
            files = deployment.install_artifacts(
                mapped,
                unit,
                deployment.environment(profile, mapped),
                contents,
                install_once=ports.install_once,
                profile=profile,
                runtime_root=mapped,
                docker_executable=docker,
                confirm_stopped=lambda legacy: vehicle_runtime.stopped(
                    runtime, require_legacy=legacy
                ),
            )
            try:
                print(
                    json.dumps(
                        [
                            DeploymentArtifact(
                                name=str(file.relative_to(mapped)),
                                device=file.stat().st_dev,
                                inode=file.stat().st_ino,
                            ).model_dump(mode="json")
                            for file in files
                        ]
                    )
                )
            except BaseException:
                deployment.rollback_artifacts(files)
                raise
        elif isinstance(request, DockerRollbackRequest):
            receipt = request.receipt
            names = {entry.name for entry in receipt}
            if runtime.database is None:
                raise ValueError("deployment rollback requires a database")
            migration = {
                "agent.env",
                unit,
                "config.json",
                str(runtime.database.relative_to(mapped)),
            }
            if len(receipt) != len(names) or names not in (
                {"agent.env", unit},
                {"agent.env", unit, "config.json"},
                migration,
            ):
                raise ValueError("invalid deployment receipt")
            for entry in reversed(receipt):
                file = mapped / entry.name
                info = file.lstat()
                if not stat.S_ISREG(info.st_mode) or (info.st_dev, info.st_ino) != (
                    entry.device,
                    entry.inode,
                ):
                    raise ValueError("deployment artifact changed; refusing rollback")
            deployment.rollback_artifacts([mapped / entry.name for entry in receipt])
        elif isinstance(request, DockerReadRequest) and action == "start-check":
            vehicle_runtime.validate(runtime)
            if "ActiveState=active" not in request.properties.splitlines():
                try:
                    vehicle_runtime.stopped(runtime)
                except ValueError as error:
                    print(error, file=sys.stderr)
                    return 1
        elif action in {"pair", "pair-preflight", "doctor", "status"}:
            if isinstance(request, DockerPairRequest):
                url, name = request.cloud_url, request.name
                if action == "pair-preflight":
                    cli.validate_pair(runtime, url, name, ports=ports)
                else:
                    pair_ports = replace(ports, getpass=lambda _: read_pair_code(source))
                    cli._pair(runtime, url, name, ports=pair_ports)
                    print("Device paired.")
            elif action == "doctor":
                deployment.private_directory(mapped)
                from vehicle_manager.agent.pairing import read_credentials

                read_credentials(runtime.credentials)
                vehicle_runtime.validate(runtime)
                vehicle_runtime.check_environment(runtime)
                print(
                    "Existing configuration and identity verified; hardware and cloud unverified."
                )
            elif isinstance(request, DockerStatusRequest):
                return vehicle_runtime.status(unit, runtime, properties=request.properties)

        else:
            raise ValueError("unknown Docker operator action")
        return 0
    except (OSError, ValueError, KeyError, TypeError, EOFError, KeyboardInterrupt):
        print(
            "Docker action failed. Check the running container, private bind mount and profile.",
            file=sys.stderr,
        )
        return 1


def read_pair_code(source: TextIO) -> str:
    line = source.readline()
    if not line:
        raise EOFError
    return line.removesuffix("\n")
