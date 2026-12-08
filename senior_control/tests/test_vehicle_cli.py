import json
from io import StringIO
from pathlib import Path

import pytest
import vehicle_manager.operator_cli as cli
from vehicle_manager import cli as cli_owner
from vehicle_manager import operator_actions
from vehicle_manager import simulation as simulation_owner


@pytest.fixture
def default_profile(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    profile = tmp_path / "senior-control" / "config.json"
    profile.parent.mkdir()
    profile.write_text(json.dumps({"kind": "simulation"}))
    return profile


def test_doctor_defaults_to_simulation_profile(default_profile, monkeypatch):
    monkeypatch.setattr(cli, "_doctor", lambda profile: 0 if profile.kind == "simulation" else 1)
    assert cli.main(["doctor"]) == 0


def test_explicit_profile_overrides_simulation_default(default_profile, tmp_path, monkeypatch):
    profile = tmp_path / "simulation.json"
    profile.write_text(json.dumps({"kind": "simulation", "credentials": "/test/credentials.json"}))
    monkeypatch.setattr(
        cli,
        "_doctor",
        lambda profile: 0 if profile.credentials == Path("/test/credentials.json") else 1,
    )
    assert cli.main(["doctor", "--profile", str(profile)]) == 0


def test_default_directory_can_select_real_profile(default_profile, monkeypatch):
    default_profile.write_text(json.dumps({"kind": "real"}))
    monkeypatch.setattr(cli, "_doctor", lambda profile: 0 if profile.kind == "real" else 1)
    assert cli.main(["doctor"]) == 0


@pytest.mark.parametrize("command", ["start", "stop", "status"])
def test_lifecycle_uses_default_simulation_profile(default_profile, monkeypatch, command):
    import vehicle_manager.simulation_runtime as simulation_cli

    def lifecycle(action, path, profile):
        assert (action, path, profile.kind) == (command, default_profile, "simulation")
        return 0

    monkeypatch.setattr(simulation_cli, "lifecycle", lifecycle)
    assert cli.main([command]) == 0
    assert (
        operator_actions.main(
            [command, "profile", str(default_profile), "true", "false", "", ""],
            ports=cli._ports(),
        )
        == 0
    )


def test_deploy_rejects_simulation_profile(default_profile, monkeypatch):
    monkeypatch.setattr(cli, "_install_once", lambda *_: pytest.fail("installed a service"))
    assert cli.main(["deploy"]) == 1
    assert cli.main(["deploy", "--profile", str(default_profile)]) == 1


def test_pair_preserves_existing_credentials(tmp_path: Path, monkeypatch, capsys) -> None:
    credential = tmp_path / "credential.json"
    credential.write_text("existing secret")
    profile = tmp_path / "profile.json"
    profile.write_text(json.dumps({"kind": "simulation", "credentials": str(credential)}))
    monkeypatch.setattr(cli, "getpass", lambda _: (_ for _ in ()).throw(AssertionError()))

    assert (
        cli.main(
            [
                "pair",
                "--profile",
                str(profile),
                "--cloud-url",
                "https://example.test",
                "--name",
                "test",
            ]
        )
        == 1
    )
    assert credential.read_text() == "existing secret"
    assert "existing secret" not in capsys.readouterr().err


def test_pair_prompts_and_uses_tls(tmp_path: Path, monkeypatch) -> None:
    credential = tmp_path / "credential.json"
    profile = tmp_path / "profile.json"
    profile.write_text(json.dumps({"kind": "real", "credentials": str(credential)}))
    monkeypatch.setattr(cli, "getpass", lambda _: "one-time code")

    async def pair(url: str, code: str, name: str, path: Path) -> str:
        assert (url, code, name, path) == (
            "wss://example.test",
            "one-time code",
            "test",
            credential,
        )
        return "robot-a"

    monkeypatch.setattr(cli, "pair_device", pair)
    assert (
        cli.main(
            [
                "pair",
                "--profile",
                str(profile),
                "--cloud-url",
                "https://example.test",
                "--name",
                "test",
            ]
        )
        == 0
    )

    assert (
        operator_actions.main(
            ["pair", "profile", str(profile), "true", "false", "https://example.test", "test"],
            ports=cli._ports(),
            secret_input=StringIO("one-time code\n"),
        )
        == 0
    )


def test_doctor_reports_missing_build_without_writing(tmp_path: Path, capsys) -> None:
    credential = tmp_path / "credential.json"
    credential.write_text('{"robot_id":"robot-a","device_token":"secret"}')
    credential.chmod(0o600)
    profile = tmp_path / "profile.json"
    profile.write_text(
        json.dumps(
            {
                "kind": "simulation",
                "credentials": str(credential),
                "ros_setup": str(tmp_path / "install" / "setup.bash"),
                "database": str(tmp_path / "robot.db"),
                "socket": str(tmp_path / "robot.sock"),
            }
        )
    )
    assert cli.main(["doctor", "--profile", str(profile)]) == 1
    output = capsys.readouterr().out
    assert "ROS build" in output
    assert "secret" not in output
    assert sorted(p.name for p in tmp_path.iterdir()) == ["credential.json", "profile.json"]


def test_retired_real_profile_preview_is_rejected_without_mutation(tmp_path, monkeypatch, capsys):
    from test_control_directory_cli import configure

    control = tmp_path / "state"
    control.mkdir(mode=0o700)
    configure(control)
    values = json.loads((control / "config.json").read_text())
    values["credentials"] = str(control / "device.json")
    profile = tmp_path / "unit-a.json"
    profile.write_text(json.dumps(values))
    before = {file: file.read_bytes() for file in tmp_path.rglob("*") if file.is_file()}

    def unexpected(*args, **kwargs):
        raise AssertionError("dry run invoked a system mutation")

    monkeypatch.setattr(cli_owner.subprocess, "run", unexpected)
    assert cli.main(["deploy", "--profile", str(profile), "--dry-run"]) == 1
    assert "require --control-dir" in capsys.readouterr().err
    assert before == {file: file.read_bytes() for file in tmp_path.rglob("*") if file.is_file()}


def _simulation_profile(tmp_path):
    from vehicle_manager.agent.pairing import Credentials

    profile = cli.VehicleProfile(
        kind="simulation",
        credentials=tmp_path / "credentials.json",
        ros_setup=tmp_path / "setup.bash",
        database=tmp_path / "state.db",
        socket=tmp_path / "adapter.sock",
        cloud_url="wss://example.test/ws/agent",
        ros_domain=73,
    )
    return profile, Credentials(robot_id="robot-a", device_token="secret")


async def test_failed_start_reaps_only_owned_processes(tmp_path, monkeypatch):
    import vehicle_manager.simulation_runtime as simulation_cli

    owned_ros = object()
    stopped = []

    async def spawn(*args, **kwargs):
        if "simulation_motion.launch.py" in args:
            assert args[:4] == ("ros2", "launch", "senior_sim", "simulation_motion.launch.py")
            return owned_ros
        raise OSError("agent failed to spawn")

    async def verify(*args):
        pass

    async def cleanup(process, timeout):
        stopped.append(process)

    from vehicle_manager import simulation

    monkeypatch.setattr(simulation.asyncio, "create_subprocess_exec", spawn)
    monkeypatch.setattr(simulation_cli, "_wait_for_adapter", verify)
    monkeypatch.setattr(simulation_cli, "_stop", cleanup)
    profile, credentials = _simulation_profile(tmp_path)
    import pytest

    with pytest.raises(OSError, match="agent failed"):
        await simulation_cli.supervise(profile, credentials)
    assert stopped == []  # Agent failed before any ROS child was created.


async def test_opt_in_video_shares_one_private_slot_and_cleans_after_failed_start(
    tmp_path,
    monkeypatch,
):
    import pytest
    import vehicle_manager.simulation_runtime as simulation_cli

    slots = []

    async def spawn(*args, **kwargs):
        slot = Path(kwargs["env"]["SENIOR_SIMULATION_VIDEO_FRAME"])
        slots.append(slot)
        assert slot.parent.stat().st_mode & 0o777 == 0o700
        if "simulation_motion.launch.py" in args:
            assert args[:4] == ("ros2", "launch", "senior_sim", "simulation_motion.launch.py")
            assert f"video_frame_path:={slot}" in args
            assert "video_enabled:=true" in args
            return object()
        raise OSError("agent failed")

    async def verify(*args):
        pass

    async def cleanup(process, timeout):
        pass

    from vehicle_manager import simulation

    monkeypatch.setattr(simulation.asyncio, "create_subprocess_exec", spawn)
    monkeypatch.setattr(simulation_cli, "_wait_for_adapter", verify)
    monkeypatch.setattr(simulation_cli, "_stop", cleanup)
    profile, credentials = _simulation_profile(tmp_path)
    with pytest.raises(OSError, match="agent failed"):
        await simulation_cli.supervise(profile.model_copy(update={"video": True}), credentials)
    assert len(slots) == 1
    assert not slots[0].parent.exists()


@pytest.mark.parametrize("headless", ["true", "false"])
def test_start_accepts_explicit_headless(default_profile, monkeypatch, headless):
    import vehicle_manager.simulation_runtime as simulation_cli

    def lifecycle(action, path, profile, *, headless=True):
        assert (action, path) == ("start", default_profile)
        assert headless is (requested == "true")
        return 0

    requested = headless
    monkeypatch.setattr(simulation_cli, "lifecycle", lifecycle)
    assert cli.main(["start", "--headless", requested]) == 0


def test_start_rejects_invalid_headless(default_profile):
    with pytest.raises(SystemExit) as error:
        cli.main(["start", "--headless", "maybe"])
    assert error.value.code == 2


@pytest.mark.parametrize("headless", [True, False])
def test_simulation_service_receives_runtime_mode_and_desktop(tmp_path, monkeypatch, headless):
    from types import SimpleNamespace

    import vehicle_manager.simulation_runtime as simulation_cli

    calls = []
    monkeypatch.setattr(simulation_owner.sys, "platform", "linux")
    monkeypatch.setenv("DISPLAY", ":7")
    monkeypatch.setenv("XAUTHORITY", "/tmp/desktop auth")
    monkeypatch.setenv("XDG_RUNTIME_DIR", "/run/user/1000")

    def run(argv, **kwargs):
        calls.append(argv)
        return SimpleNamespace(returncode=1 if "is-active" in argv else 0)

    monkeypatch.setattr(simulation_owner.subprocess, "run", run)
    profile, _ = _simulation_profile(tmp_path)
    assert (
        simulation_cli.lifecycle("start", tmp_path / "profile.json", profile, headless=headless)
        == 0
    )
    assert len(calls) == 2
    service = calls[1]
    assert service[-2:] == ["--headless", str(headless).lower()]
    if headless:
        assert not any(arg.startswith("--setenv=") for arg in service)
    else:
        assert "--setenv=DISPLAY=:7" in service
        assert "--setenv=XAUTHORITY=/tmp/desktop auth" in service
        assert "--setenv=XDG_RUNTIME_DIR=/run/user/1000" in service
        assert service.index("--setenv=DISPLAY=:7") < service.index("--")


def test_windowed_start_requires_display_without_starting_service(tmp_path, monkeypatch, capsys):
    from types import SimpleNamespace

    import vehicle_manager.simulation_runtime as simulation_cli

    calls = []
    monkeypatch.setattr(simulation_owner.sys, "platform", "linux")
    monkeypatch.delenv("DISPLAY", raising=False)

    def run(argv, **kwargs):
        calls.append(argv)
        return SimpleNamespace(returncode=1)

    monkeypatch.setattr(simulation_owner.subprocess, "run", run)
    profile, _ = _simulation_profile(tmp_path)
    assert (
        simulation_cli.lifecycle("start", tmp_path / "profile.json", profile, headless=False) == 1
    )
    assert len(calls) == 1 and "is-active" in calls[0]
    assert "DISPLAY" in capsys.readouterr().err


def test_windowed_start_does_not_duplicate_running_simulation(tmp_path, monkeypatch):
    from types import SimpleNamespace

    import vehicle_manager.simulation_runtime as simulation_cli

    calls = []
    monkeypatch.setattr(simulation_owner.sys, "platform", "linux")
    monkeypatch.delenv("DISPLAY", raising=False)

    def run(argv, **kwargs):
        calls.append(argv)
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(simulation_owner.subprocess, "run", run)
    profile, _ = _simulation_profile(tmp_path)
    assert (
        simulation_cli.lifecycle("start", tmp_path / "profile.json", profile, headless=False) == 0
    )
    assert len(calls) == 1 and "is-active" in calls[0]


@pytest.mark.parametrize("headless", [True, False])
async def test_simulation_launch_uses_requested_window_mode(tmp_path, monkeypatch, headless):
    import senior_robot.service_runtime as docker_start_helper
    import vehicle_manager.simulation_runtime as simulation_cli
    from test_runtime_fault_isolation import Child

    calls = []
    monkeypatch.setenv("DISPLAY", ":7")

    async def spawn(*args, **kwargs):
        calls.append((args, kwargs))
        return Child("fixture")

    async def verify(*args):
        args[-1].set()

    async def cleanup(*args):
        pass

    from vehicle_manager import simulation

    monkeypatch.setattr(simulation.asyncio, "create_subprocess_exec", spawn)
    monkeypatch.setattr(simulation_cli, "_wait_for_adapter", verify)
    monkeypatch.setattr(simulation_cli, "_stop", cleanup)
    monkeypatch.setattr(docker_start_helper, "_terminate_motion_stack", cleanup)
    profile, credentials = _simulation_profile(tmp_path)
    assert await simulation_cli.supervise(profile, credentials, headless=headless) == 0
    assert len(calls) == 2
    argv, options = calls[1]
    assert f"headless:={str(headless).lower()}" in argv
    assert ("xvfb-run" in argv) is headless
    assert options["env"]["DISPLAY"] == ":7"


async def test_status_probe_preserves_legacy_adapter_identity(tmp_path, monkeypatch):
    import vehicle_manager.simulation_runtime as simulation_cli

    profile, credentials = _simulation_profile(tmp_path)

    class Client:
        def __init__(self, path):
            pass

        async def request(self, *args, **kwargs):
            return {"ok": True}

        async def close(self):
            pass

    monkeypatch.setattr(simulation_cli, "read_credentials", lambda _: credentials)
    monkeypatch.setattr(simulation_cli, "IpcClient", Client)
    assert await simulation_cli._probe(profile) is True


@pytest.fixture
def short_socket_root(monkeypatch):
    import errno
    import stat
    from tempfile import TemporaryDirectory
    from types import SimpleNamespace

    original_lstat = Path.lstat
    original_socket = simulation_owner.socket.socket

    # The local test environment prohibits AF_UNIX bind. Preserve real inode races while
    # modeling socket metadata and connect results, without starting a listener.
    def socket_lstat(path, *args, **kwargs):
        info = original_lstat(path, *args, **kwargs)
        if path.suffix == ".sock" and stat.S_ISREG(info.st_mode):
            return SimpleNamespace(
                st_mode=stat.S_IFSOCK | 0o600,
                st_uid=info.st_uid,
                st_dev=info.st_dev,
                st_ino=info.st_ino,
            )
        return info

    class Probe:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def setblocking(self, value):
            assert value is False

        def connect_ex(self, address):
            return errno.ECONNREFUSED

    monkeypatch.setattr(Path, "lstat", socket_lstat)
    monkeypatch.setattr(
        simulation_owner.socket,
        "socket",
        lambda *args, **kwargs: (
            original_socket(*args, **kwargs) if "fileno" in kwargs or len(args) > 3 else Probe()
        ),
    )
    with TemporaryDirectory(prefix="sim-socket-", dir="/tmp") as directory:
        yield Path(directory)


def _stale_test_socket(path):
    path.touch()


def test_stale_socket_is_removed_and_missing_path_is_allowed(short_socket_root):
    import vehicle_manager.simulation_runtime as simulation_cli

    path = short_socket_root / "adapter.sock"
    simulation_cli._remove_stale_socket(path)
    _stale_test_socket(path)
    simulation_cli._remove_stale_socket(path)
    assert not path.exists()


def test_live_socket_is_preserved(short_socket_root, monkeypatch):
    import vehicle_manager.simulation_runtime as simulation_cli

    path = short_socket_root / "adapter.sock"
    _stale_test_socket(path)
    probe = simulation_owner.socket.socket()
    monkeypatch.setattr(probe, "connect_ex", lambda _: 0)
    monkeypatch.setattr(simulation_owner.socket, "socket", lambda *args: probe)
    identity = path.lstat()
    with pytest.raises(ValueError, match="live or cannot"):
        simulation_cli._remove_stale_socket(path)
    assert path.lstat().st_ino == identity.st_ino


@pytest.mark.parametrize("kind", ["regular", "symlink", "foreign_owner"])
def test_stale_cleanup_rejects_unowned_or_non_socket_paths(
    short_socket_root,
    monkeypatch,
    kind,
):
    import vehicle_manager.simulation_runtime as simulation_cli

    path = short_socket_root / "adapter.sock"
    if kind == "regular":
        path = short_socket_root / "adapter.txt"
        path.write_text("preserve me")
    elif kind == "symlink":
        target = short_socket_root / "target.sock"
        _stale_test_socket(target)
        path.symlink_to(target)
    else:
        _stale_test_socket(path)
        actual_uid = path.lstat().st_uid
        monkeypatch.setattr(simulation_owner.os, "getuid", lambda: actual_uid + 1)
    original = path.lstat()
    with pytest.raises(ValueError, match="not an owned socket"):
        simulation_cli._remove_stale_socket(path)
    assert path.lstat().st_ino == original.st_ino


@pytest.mark.parametrize("outcome", ["permission", "timeout", "pending", "again", "missing"])
def test_stale_cleanup_preserves_uncertain_socket(short_socket_root, monkeypatch, outcome):
    import errno

    import vehicle_manager.simulation_runtime as simulation_cli

    path = short_socket_root / "adapter.sock"
    _stale_test_socket(path)
    original = path.lstat()
    errors = {
        "permission": errno.EACCES,
        "timeout": errno.ETIMEDOUT,
        "pending": errno.EINPROGRESS,
        "again": errno.EAGAIN,
        "missing": errno.ENOENT,
    }

    class Probe:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def setblocking(self, value):
            assert value is False

        def connect_ex(self, address):
            assert address == str(path)
            return errors[outcome]

    monkeypatch.setattr(simulation_owner.socket, "socket", lambda *args: Probe())
    with pytest.raises(ValueError, match="cannot be safely checked"):
        simulation_cli._remove_stale_socket(path)
    assert path.lstat().st_ino == original.st_ino


def test_stale_cleanup_preserves_socket_replaced_during_probe(short_socket_root, monkeypatch):
    import errno

    import vehicle_manager.simulation_runtime as simulation_cli

    path = short_socket_root / "adapter.sock"
    replacement = short_socket_root / "replacement.sock"
    _stale_test_socket(path)
    _stale_test_socket(replacement)
    replacement_identity = replacement.lstat()

    class Probe:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def setblocking(self, value):
            pass

        def connect_ex(self, address):
            replacement.replace(path)
            return errno.ECONNREFUSED

    monkeypatch.setattr(simulation_owner.socket, "socket", lambda *args: Probe())
    with pytest.raises(ValueError, match="changed during stale check"):
        simulation_cli._remove_stale_socket(path)
    assert path.lstat().st_ino == replacement_identity.st_ino


@pytest.mark.parametrize("lock_failure", [False, True])
def test_main_only_cleans_stale_socket_after_both_locks(
    short_socket_root,
    monkeypatch,
    lock_failure,
):
    import os

    import vehicle_manager.simulation_runtime as simulation_cli

    profile, credentials = _simulation_profile(short_socket_root)
    path = short_socket_root / "simulation.json"
    path.write_text(profile.model_dump_json())
    _stale_test_socket(profile.socket)
    events = []
    original_open = os.open
    original_cleanup = simulation_cli._remove_stale_socket

    def open_lock(lock_path, flags, mode=0o777, *, dir_fd=None):
        if str(lock_path).startswith("/tmp/senior-simulator-ros-"):
            lock_path = short_socket_root / "domain.lock"
        return original_open(lock_path, flags, mode, dir_fd=dir_fd)

    def lock(fd, operation):
        events.append("lock")
        if lock_failure and len(events) == 2:
            raise BlockingIOError("test lock is busy")

    def cleanup(socket_path):
        assert events == ["lock", "lock"]
        events.append("cleanup")
        original_cleanup(socket_path)

    async def supervise(*args, **kwargs):
        events.append("supervise")
        assert not profile.socket.exists()
        return 0

    monkeypatch.setattr(simulation_cli, "validate_simulation_profile", lambda _: None)
    monkeypatch.setattr(simulation_cli, "read_credentials", lambda _: credentials)
    monkeypatch.setattr(simulation_owner.os, "open", open_lock)
    monkeypatch.setattr(simulation_owner.fcntl, "flock", lock)
    monkeypatch.setattr(simulation_cli, "_remove_stale_socket", cleanup)
    monkeypatch.setattr(simulation_cli, "supervise", supervise)
    assert simulation_cli.main(path) == (1 if lock_failure else 0)
    assert events == (
        ["lock", "lock"] if lock_failure else ["lock", "lock", "cleanup", "supervise"]
    )
    assert profile.socket.exists() is lock_failure
