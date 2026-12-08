"""Directory selection, deployment boundaries and container process ownership."""

import json
import tempfile
from pathlib import Path

import pytest
import vehicle_manager.operator_cli as cli
from vehicle_manager import cli as cli_owner


@pytest.fixture
def control_dir():
    with tempfile.TemporaryDirectory(prefix="senior-cli-") as directory:
        yield Path(directory).resolve()


def configure(root, **fields):
    config = {
        "kind": "real",
        "project_dir": "/opt/robot",
        "cloud_url": "wss://example.test/ws/agent",
        "minimal_vehicle_config": str(root / "vehicle-data/vehicle.json"),
        "minimal_vehicle_lidar_overlay": str(root / "vehicle-data/overlay"),
    }
    data = root / "vehicle-data"
    data.mkdir(exist_ok=True)
    overlay = data / "overlay"
    overlay.mkdir(exist_ok=True)
    (overlay / "local_setup.bash").write_text(":")
    (overlay / "live-n10plus.yaml").write_text("existing overlay")
    (data / "vehicle.json").write_text(
        json.dumps(
            {
                "agent_url": "wss://example.test/ws/agent",
                "robot_id": "unit-a",
                "scan_topic": "/fixture/scan",
                "twist_topic": "/fixture/cmd_vel",
                "scan_sectors": {
                    "yaw_offset_rad": 0,
                    "front_half_angle_rad": 0.3,
                    "rear_half_angle_rad": 0.3,
                },
                "driving": {
                    "low_linear_mps": 0.1,
                    "high_linear_mps": 0.2,
                    "low_angular_rps": 0.2,
                    "high_angular_rps": 0.4,
                    "reverse_linear_mps": 0.1,
                },
            }
        )
    )
    credential = root / "device.json"
    if not credential.exists():
        credential.write_text('{"robot_id":"unit-a","device_token":"private-token"}')
        credential.chmod(0o600)
    config.update(fields)
    (root / "config.json").write_text(json.dumps(config))
    return root / "config.json"


def test_default_directory_reads_config_and_derives_data_paths(control_dir, monkeypatch):
    monkeypatch.setenv("HOME", str(control_dir))
    root = control_dir / "senior-control"
    root.mkdir(mode=0o700)
    configure(root)
    seen = []

    def doctor(profile):
        seen.append(profile)
        return 0

    monkeypatch.setattr(cli, "_doctor", doctor)
    assert cli.main(["doctor"]) == 0
    assert seen[0].credentials == root / "device.json"
    assert seen[0].database == root / "agent.db"
    assert seen[0].socket == root / "agent.sock"


def test_explicit_directory_does_not_read_default_home(control_dir, monkeypatch):
    configure(control_dir)
    monkeypatch.setenv("HOME", "/nonexistent")
    monkeypatch.setattr(cli, "_doctor", lambda p: 0 if p.control_dir == control_dir else 1)
    assert cli.main(["doctor", "--control-dir", str(control_dir)]) == 0


def test_directory_profile_rejects_scattered_data_paths(control_dir, monkeypatch):
    configure(control_dir, database="/elsewhere/agent.db")
    monkeypatch.setattr(cli, "_doctor", lambda _: pytest.fail("accepted scattered data"))
    assert cli.main(["doctor", "--control-dir", str(control_dir)]) == 1


def test_container_flag_defaults_to_ros2(control_dir, monkeypatch):
    configure(control_dir)
    seen = []
    monkeypatch.setattr(cli, "_deploy", lambda p, path, **kw: seen.append(p) or 0)
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--container", "--dry-run"]) == 0
    assert seen[0].container == "ros2"
    assert (
        cli.main(["deploy", "--control-dir", str(control_dir), "--container", "other", "--dry-run"])
        == 0
    )
    assert seen[1].container == "other"


def test_profile_and_directory_cannot_be_selected_together(control_dir):
    config = configure(control_dir)
    with pytest.raises(SystemExit) as error:
        cli.main(["doctor", "--control-dir", str(control_dir), "--profile", str(config)])
    assert error.value.code == 2


def test_native_plan_uses_one_root_and_project_venv(control_dir):
    from vehicle_manager.deployment import render_service

    config = configure(control_dir)
    profile = cli.load_profile(config, control_dir=control_dir)
    unit = render_service(profile, "wheeltec", container_root=None)
    assert "/opt/robot/.venv/bin/python" in unit
    assert "/deploy/vehicle-runtime.sh run --config" in unit
    assert "senior_robot.service_runtime" not in unit
    assert "KillMode=mixed" in unit
    assert "Restart=on-failure" not in unit
    assert "TimeoutStopSec=55" in unit
    assert f"ReadWritePaths={control_dir}" in unit
    assert "ProtectHome=read-only" in unit
    assert "/etc/senior-control" not in unit
    assert "/var/lib/senior-control" not in unit
    assert "docker exec" not in unit


def test_docker_plan_passes_host_env_file_and_stops_only_agent(control_dir):
    from vehicle_manager.deployment import environment, render_service

    config = configure(control_dir, container="ros2")
    profile = cli.load_profile(config, control_dir=control_dir)
    unit = render_service(profile, "wheeltec", container_root=Path("/state/senior-control"))
    assert f"--env-file {control_dir}/agent.env" in unit
    assert "/opt/robot/.venv/bin/python" in unit
    assert "/deploy/vehicle-runtime.sh run --config" in unit
    assert "senior_robot.service_runtime" not in unit
    assert "/deploy/vehicle-supervise.py stop --live-dir" in unit
    assert "docker stop" not in unit
    assert "docker kill" not in unit
    env = environment(profile, Path("/state/senior-control"))
    assert "private-token" not in env
    assert "SENIOR_AGENT_SOCKET" not in env
    assert "--credentials /state/senior-control/device.json" in unit


def test_container_mapping_uses_deepest_bind_and_refuses_unshared_root(control_dir):
    from vehicle_manager.deployment import container_directory

    mounts = [
        {"Type": "bind", "Source": str(control_dir.parent), "Destination": "/shared", "RW": True},
        {"Type": "bind", "Source": str(control_dir), "Destination": "/state", "RW": True},
    ]
    assert container_directory(control_dir, mounts) == Path("/state")
    with pytest.raises(ValueError, match="bind"):
        container_directory(Path("/not/shared"), mounts)
    mounts[1]["RW"] = False
    with pytest.raises(ValueError, match="writable"):
        container_directory(control_dir, mounts)


def test_dry_run_prints_plan_without_writing_or_starting(control_dir, monkeypatch, capsys):
    configure(control_dir)
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("mutated system"))
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--dry-run"]) == 0
    text = capsys.readouterr().out
    assert "/opt/robot/.venv/bin/python" in text
    assert str(control_dir / "agent.env") in text
    assert sorted(p.name for p in control_dir.iterdir()) == [
        "config.json",
        "device.json",
        "vehicle-data",
    ]


def test_invalid_container_name_is_rejected_before_external_commands(control_dir, monkeypatch):
    configure(control_dir)
    monkeypatch.setattr(
        cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("ran external command")
    )
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--container", "bad/name"]) != 0


def test_native_deploy_writes_only_into_control_root_and_links_unit(control_dir, monkeypatch):
    import os
    from types import SimpleNamespace

    project = control_dir / "project"
    python = project / ".venv/bin/python"
    python.parent.mkdir(parents=True)
    python.write_text("#!/bin/sh\nexit 0\n")
    python.chmod(0o700)
    configure(control_dir, project_dir=str(project))
    credential = control_dir / "device.json"
    credential.write_text('{"robot_id":"unit-a","device_token":"private-token"}')
    credential.chmod(0o600)
    unit_root = control_dir / "systemd"
    unit_root.mkdir()
    calls = []

    def systemctl(argv, **kwargs):
        calls.append(argv)
        if argv[:2] == ["systemctl", "is-enabled"]:
            return SimpleNamespace(returncode=1, stdout="disabled")
        if argv[:2] == ["systemctl", "show"]:
            return SimpleNamespace(
                returncode=0, stdout="ActiveState=inactive\nMainPID=0\nControlPID=0"
            )
        return SimpleNamespace(returncode=0, stdout="")

    monkeypatch.setattr(cli, "UNIT_ROOT", unit_root)
    monkeypatch.setattr(cli_owner.sys, "platform", "linux")
    monkeypatch.setattr(cli_owner.os, "geteuid", lambda: 0)
    monkeypatch.setattr(cli_owner.subprocess, "run", systemctl)
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 0
    services = list(control_dir.glob("*.service"))
    assert len(services) == 1
    assert ["systemctl", "link", str(services[0])] in calls
    assert calls[-1] == ["systemctl", "daemon-reload"]
    assert all("start" not in call for call in calls)
    assert f"User={os.getuid()}" in services[0].read_text()
    assert (control_dir / "agent.env").stat().st_mode & 0o777 == 0o600
    assert "private-token" not in (control_dir / "agent.env").read_text()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert credential.read_text().endswith('"private-token"}')


def test_docker_dry_run_maps_runtime_paths_without_starting_container(
    control_dir, monkeypatch, capsys
):
    from types import SimpleNamespace

    configure(control_dir)
    calls = []

    def docker(argv, **kwargs):
        calls.append(argv)
        if argv[:2] != ["docker", "inspect"]:
            assert "vehicle_manager.minimal_runtime" in argv
            return SimpleNamespace(returncode=0, stdout="")
        return SimpleNamespace(
            stdout=json.dumps(
                [
                    {
                        "State": {"Running": True},
                        "Mounts": [
                            {
                                "Type": "bind",
                                "Source": str(control_dir),
                                "Destination": "/runtime",
                                "RW": True,
                            }
                        ],
                    }
                ]
            ),
            returncode=0,
        )

    monkeypatch.setattr(cli_owner.subprocess, "run", docker)
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--container", "--dry-run"]) == 0
    assert len(calls) == 2
    assert "--credentials /runtime/device.json" in capsys.readouterr().out
    assert sorted(p.name for p in control_dir.iterdir()) == [
        "config.json",
        "device.json",
        "vehicle-data",
    ]


def test_simulation_worker_reads_unified_configuration(control_dir, monkeypatch):
    import vehicle_manager.simulation_runtime as simulation_cli

    setup = control_dir / "setup.bash"
    setup.write_text("")
    config = configure(control_dir, kind="simulation", ros_setup=str(setup), ros_domain=88)
    credential = control_dir / "device.json"
    credential.write_text('{"robot_id":"unit-a","device_token":"secret"}')
    credential.chmod(0o600)
    seen = []

    async def supervise(profile, credentials, *, headless):
        seen.append(profile)
        return 0

    monkeypatch.setattr(simulation_cli, "supervise", supervise)
    assert simulation_cli.main(config) == 0
    assert seen[0].socket == control_dir / "agent.sock"
    assert seen[0].database == control_dir / "agent.db"


def owned_installation(root, monkeypatch):
    """Real filesystem artifacts; replace only host effects, never runtime validation."""
    from types import SimpleNamespace

    from vehicle_manager import deployment

    project = root / "project"
    python = project / ".venv/bin/python"
    python.parent.mkdir(parents=True)
    python.write_text("#!/bin/sh\nexit 0\n")
    python.chmod(0o700)
    path = configure(root, project_dir=str(project))
    profile = cli.load_profile(path, control_dir=root)
    unit = cli._unit(path)
    units = root / "systemd"
    units.mkdir()
    (root / unit).write_text(
        deployment._legacy_render_service(profile, str(root.stat().st_uid), container_root=None)
    )
    (root / unit).chmod(0o644)
    (root / "agent.env").write_text(deployment._legacy_environment(profile, root))
    (root / "agent.env").chmod(0o600)
    (units / unit).symlink_to(root / unit)
    (root / "module-recovery.json").write_text(
        '{"version":2,"restarts":[],"resources":[],"unconfirmed_cleanup":[]}'
    )
    calls = []

    def effects(argv, **kwargs):
        calls.append((argv, kwargs))
        if argv[:2] == ["systemctl", "is-enabled"]:
            return SimpleNamespace(returncode=1, stdout="disabled")
        if argv[:2] == ["systemctl", "show"]:
            return SimpleNamespace(
                returncode=0, stdout="ActiveState=inactive\nMainPID=0\nControlPID=0"
            )
        return SimpleNamespace(returncode=0, stdout="")

    monkeypatch.setattr(cli, "UNIT_ROOT", units)
    monkeypatch.setattr(cli_owner, "UNIT_ROOT", units)
    monkeypatch.setattr(cli_owner.sys, "platform", "linux")
    monkeypatch.setattr(cli_owner.os, "geteuid", lambda: 0)
    monkeypatch.setattr(cli_owner.subprocess, "run", effects)
    return profile, unit, units, calls


def test_owned_stopped_upgrade_retains_identity_data_and_previous_files(control_dir, monkeypatch):
    import sqlite3

    profile, unit, units, calls = owned_installation(control_dir, monkeypatch)
    config = profile.minimal_vehicle_config
    values = json.loads(config.read_text())
    values.update(
        odom_topic="/fixture/odom",
        mapping={
            "storage_path": "maps",
            "map_frame": "fixture_map",
            "odom_frame": "fixture_odom",
            "base_frame": "fixture_base",
        },
        imu_calibration={"output_path": "vehicle-imu.json"},
    )
    config.write_text(json.dumps(values))
    maps = config.parent / "maps"
    maps.mkdir()
    database = maps / "maps.sqlite3"
    with sqlite3.connect(database) as connection:
        connection.execute("CREATE TABLE existing_map (evidence TEXT)")
        connection.execute("INSERT INTO existing_map VALUES ('preserve existing checkpoint')")
    driving = config.parent / "vehicle.json.driving.json"
    driving.write_text(json.dumps({"version": 11, "driving": values["driving"]}))
    calibration = config.parent / "vehicle-imu.json"
    calibration.write_text('{"existing_calibration":"preserve"}')
    jobs = config.parent / "vehicle-imu.json.jobs.json"
    jobs.write_text('{"existing_jobs":"preserve"}')
    protected = [
        profile.credentials,
        control_dir / "config.json",
        profile.minimal_vehicle_config,
        control_dir / "module-recovery.json",
        database,
        driving,
        calibration,
        jobs,
    ]
    before = {path: path.read_bytes() for path in protected}
    previous = (control_dir / unit).read_bytes()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 0
    assert (units / unit).resolve() == control_dir / unit
    assert "/deploy/vehicle-runtime.sh run" in (units / unit).read_text()
    assert (control_dir / (unit + ".previous")).read_bytes() == previous
    assert all(path.read_bytes() == contents for path, contents in before.items())
    assert all("start" not in argv for argv, _ in calls)
    # Recovery evidence is never overwritten by a second attempt.
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1


@pytest.mark.parametrize(
    "damage", ["unit", "environment", "link", "ledger", "ledger_missing", "socket", "backup"]
)
def test_upgrade_refuses_unknown_or_unconfirmed_ownership(control_dir, monkeypatch, damage):
    _, unit, units, calls = owned_installation(control_dir, monkeypatch)
    if damage == "unit":
        with (control_dir / unit).open("a") as handle:
            handle.write("# foreign change\n")
    elif damage == "environment":
        (control_dir / "agent.env").write_text("OTHER_CONFIG=true\n")
    elif damage == "link":
        (units / unit).unlink()
        (units / unit).write_text("foreign service\n")
    elif damage == "ledger":
        (control_dir / "module-recovery.json").write_text(
            '{"version":2,"resources":[],"unconfirmed_cleanup":["motion_receiver"]}'
        )
    elif damage == "ledger_missing":
        (control_dir / "module-recovery.json").unlink()
    elif damage == "socket":
        (control_dir / "service.sock").touch()
    else:
        (control_dir / (unit + ".previous")).write_text("unreviewed evidence")
    before = {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert before == {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
    assert all(argv[:2] != ["systemctl", "daemon-reload"] for argv, _ in calls)


def test_upgrade_reload_failure_restores_old_files_without_restarting(control_dir, monkeypatch):
    import subprocess

    _, unit, units, calls = owned_installation(control_dir, monkeypatch)
    old_unit = (units / unit).read_bytes()
    old_env = (control_dir / "agent.env").read_bytes()
    original = cli_owner.subprocess.run

    def fail_reload(argv, **kwargs):
        if argv == ["systemctl", "daemon-reload"]:
            raise subprocess.CalledProcessError(1, argv)
        return original(argv, **kwargs)

    monkeypatch.setattr(cli_owner.subprocess, "run", fail_reload)
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert (units / unit).read_bytes() == old_unit
    assert (control_dir / "agent.env").read_bytes() == old_env
    assert (control_dir / (unit + ".previous")).read_bytes() == old_unit
    assert all("start" not in argv for argv, _ in calls)


@pytest.mark.parametrize("enabled,active", [("enabled", "inactive"), ("disabled", "active")])
def test_cli_takeover_refuses_installed_static_owner(control_dir, monkeypatch, enabled, active):
    from types import SimpleNamespace

    _, unit, _, _ = owned_installation(control_dir, monkeypatch)

    def effects(argv, **kwargs):
        if argv[:2] == ["systemctl", "is-enabled"]:
            return SimpleNamespace(returncode=0, stdout=enabled)
        if argv[:2] == ["systemctl", "show"]:
            return SimpleNamespace(
                returncode=0, stdout=f"ActiveState={active}\nMainPID=0\nControlPID=0"
            )
        if argv[0] == "/bin/bash":
            return SimpleNamespace(returncode=0)
        pytest.fail("unexpected host mutation")

    monkeypatch.setattr(cli_owner.subprocess, "run", effects)
    old = (control_dir / unit).read_bytes()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert (control_dir / unit).read_bytes() == old


def test_missing_explicit_minimal_fields_never_falls_back_to_legacy(
    control_dir, monkeypatch, capsys
):
    path = configure(control_dir)
    values = json.loads(path.read_text())
    values.pop("minimal_vehicle_config")
    path.write_text(json.dumps(values))
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("external effect"))
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--dry-run"]) == 1
    assert "minimal_vehicle_config" in capsys.readouterr().err
    assert not list(control_dir.glob("*.service"))


def test_minimal_status_does_not_trust_legacy_journal_or_ipc(control_dir, capsys):
    from vehicle_manager import minimal_runtime

    path = configure(control_dir)
    profile = cli.load_profile(path, control_dir=control_dir)
    assert minimal_runtime.status("test.service", profile, properties="ActiveState=active") == 0
    output = capsys.readouterr().out
    assert "Runtime: unverified" in output
    assert "Cloud: unverified" in output
    assert "ROS IPC: unavailable" in output


def test_dry_run_existing_installation_is_entirely_read_only(control_dir, monkeypatch, capsys):
    _, _, _, _ = owned_installation(control_dir, monkeypatch)
    before = {
        path: (path.read_bytes(), path.stat().st_mtime_ns)
        for path in control_dir.rglob("*")
        if path.is_file()
    }
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("external effect"))
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--dry-run"]) == 0
    assert before == {
        path: (path.read_bytes(), path.stat().st_mtime_ns)
        for path in control_dir.rglob("*")
        if path.is_file()
    }
    assert "private-token" not in capsys.readouterr().out


def test_docker_owned_upgrade_and_inode_fenced_rollback(control_dir, monkeypatch, capsys):
    from io import StringIO

    from vehicle_manager import deployment, minimal_runtime, operator_actions
    from vehicle_manager.platform_ports import DockerOperatorPorts

    profile, unit, _, _ = owned_installation(control_dir, monkeypatch)
    profile = profile.model_copy(update={"container": "ros2"})
    old = deployment._legacy_render_service(
        profile,
        str(control_dir.stat().st_uid),
        container_root=control_dir,
        docker_executable="/test/host/docker",
        start_container=False,
    )
    (control_dir / unit).write_text(old)
    monkeypatch.setattr(minimal_runtime, "check_environment", lambda _: None)
    runtime_ports = DockerOperatorPorts(
        runtime_profile=lambda _: profile,
        validate_runtime=lambda _: None,
        probe=lambda _: None,
        max_path=100,
    )
    request = {
        "action": "install",
        "host_root": str(control_dir),
        "runtime_root": str(control_dir),
        "container": "ros2",
        "docker": "/test/host/docker",
        "inspection": {
            "State": {"Running": True},
            "Mounts": [
                {
                    "Type": "bind",
                    "Source": str(control_dir),
                    "Destination": str(control_dir),
                    "RW": True,
                }
            ],
        },
        "properties": "ActiveState=inactive\nMainPID=0\nControlPID=0\nProjectLink=true",
    }
    before = profile.credentials.read_bytes()
    assert (
        operator_actions.docker_action(
            ports=cli._ports(),
            runtime_ports=runtime_ports,
            source=StringIO(json.dumps(request) + "\n"),
        )
        == 0
    )
    receipt = json.loads(capsys.readouterr().out)
    assert {entry["name"] for entry in receipt} == {unit, "agent.env"}
    current = (control_dir / unit).read_text()
    assert (
        f"ExecStart=/test/host/docker exec --env-file {control_dir}/agent.env ros2 /bin/bash"
        in current
    )
    assert "ExecStartPre=" not in current and "Restart=on-failure" not in current
    assert "/deploy/vehicle-supervise.py stop --live-dir" in current
    assert profile.credentials.read_bytes() == before
    request.update(action="rollback", receipt=receipt)
    # Replacement changes the inode: rollback must not remove either current artifact.
    replacement = control_dir / "changed"
    replacement.write_text(current)
    replacement.replace(control_dir / unit)
    assert (
        operator_actions.docker_action(
            ports=cli._ports(),
            runtime_ports=runtime_ports,
            source=StringIO(json.dumps(request) + "\n"),
        )
        == 1
    )
    assert (control_dir / "agent.env").read_text() == deployment.environment(profile, control_dir)
    info = (control_dir / unit).stat()
    for entry in receipt:
        if entry["name"] == unit:
            entry.update(device=info.st_dev, inode=info.st_ino)
    assert (
        operator_actions.docker_action(
            ports=cli._ports(),
            runtime_ports=runtime_ports,
            source=StringIO(json.dumps(request) + "\n"),
        )
        == 0
    )
    assert (control_dir / unit).read_text() == old
    assert profile.credentials.read_bytes() == before


def test_real_start_uses_exact_installed_plan_and_stop_waits_for_receipt(control_dir, monkeypatch):
    from vehicle_manager import deployment

    profile, unit, units, calls = owned_installation(control_dir, monkeypatch)
    (control_dir / unit).write_text(
        deployment.render_service(profile, str(control_dir.stat().st_uid), container_root=None)
    )
    assert cli.main(["start", "--control-dir", str(control_dir)]) == 0
    assert any(argv == ["systemctl", "start", unit] for argv, _ in calls)
    assert cli.main(["stop", "--control-dir", str(control_dir)]) == 0
    assert any(
        argv == ["systemctl", "stop", unit] and options["timeout"] == 60 for argv, options in calls
    )
    # Foreign direct installation is never started merely because its text matches.
    text = (units / unit).read_text()
    (units / unit).unlink()
    (units / unit).write_text(text)
    calls.clear()
    assert cli.main(["start", "--control-dir", str(control_dir)]) == 1
    assert not any(argv == ["systemctl", "start", unit] for argv, _ in calls)


@pytest.mark.parametrize("command", ["deploy", "start", "stop", "status", "log-route", "doctor"])
@pytest.mark.parametrize("filename", ["real.json", "config.json"])
def test_explicit_real_profile_is_rejected_without_effects(
    control_dir, monkeypatch, capsys, command, filename
):
    from vehicle_manager import operator_actions

    source = configure(control_dir)
    values = json.loads(source.read_text())
    values["credentials"] = str(control_dir / "device.json")
    selected = control_dir / filename
    selected.write_text(json.dumps(values))
    before = {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("external effect"))
    monkeypatch.setattr(cli, "_deploy", lambda *a, **k: pytest.fail("deployment fallback"))
    monkeypatch.setattr(cli, "_doctor", lambda *a: pytest.fail("doctor fallback"))
    assert (
        operator_actions.main(
            [command, "profile", str(selected), "true", "true", "", ""], ports=cli._ports()
        )
        == 1
    )
    assert "require --control-dir" in capsys.readouterr().err
    assert before == {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}


@pytest.mark.parametrize("old_state,enabled", [("active", "disabled"), ("inactive", "enabled")])
@pytest.mark.parametrize("suffix", ["legacy-profile", "0123456789abcdef"])
def test_control_directory_takeover_refuses_retired_profile_unit(
    control_dir, monkeypatch, old_state, enabled, suffix
):
    from types import SimpleNamespace

    _, unit, units, calls = owned_installation(control_dir, monkeypatch)
    retired = f"senior-agent-{suffix}.service"
    (units / retired).write_text("unrecognized old service; manual handover required")
    original = cli_owner.subprocess.run

    def effects(argv, **kwargs):
        if argv[-1] == retired:
            if argv[1] == "is-enabled":
                return SimpleNamespace(returncode=0, stdout=enabled)
            return SimpleNamespace(
                returncode=0, stdout=f"ActiveState={old_state}\nMainPID=0\nControlPID=0"
            )
        return original(argv, **kwargs)

    monkeypatch.setattr(cli_owner.subprocess, "run", effects)
    before = (control_dir / unit).read_bytes()
    assert cli.main(["deploy", "--control-dir", str(control_dir)]) == 1
    assert (control_dir / unit).read_bytes() == before
    assert not any(argv[:2] == ["systemctl", "daemon-reload"] for argv, _ in calls)
    assert (units / retired).read_text().startswith("unrecognized old service")


@pytest.mark.parametrize(
    "invalid", ["identity", "driving", "sectors", "domain", "overlay", "native"]
)
def test_preview_rejects_invalid_existing_vehicle_without_guessing_values(
    control_dir, monkeypatch, invalid
):
    selected = configure(control_dir)
    profile = cli.load_profile(selected, control_dir=control_dir)
    config = profile.minimal_vehicle_config
    values = json.loads(config.read_text())
    if invalid == "identity":
        values["robot_id"] = "another-vehicle"
    elif invalid == "driving":
        values["driving"].pop("reverse_linear_mps")
    elif invalid == "sectors":
        values["scan_sectors"]["front_half_angle_rad"] = 0
    elif invalid == "domain":
        data = json.loads(selected.read_text())
        data["ros_domain"] = 233
        selected.write_text(json.dumps(data))
    elif invalid == "native":
        (config.parent / "maps").mkdir()
        values["mapping"] = {
            "storage_path": "maps",
            "map_frame": "fixture_map",
            "odom_frame": "fixture_odom",
            "base_frame": "fixture_base",
            "native_executable": "ambiguous-relative-executable",
        }
    else:
        (profile.minimal_vehicle_lidar_overlay / "live-n10plus.yaml").unlink()
    config.write_text(json.dumps(values))
    before = {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
    monkeypatch.setattr(cli_owner.subprocess, "run", lambda *a, **k: pytest.fail("external effect"))
    assert cli.main(["deploy", "--control-dir", str(control_dir), "--dry-run"]) == 1
    assert before == {path: path.read_bytes() for path in control_dir.rglob("*") if path.is_file()}
