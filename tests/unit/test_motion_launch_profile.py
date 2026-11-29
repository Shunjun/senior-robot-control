"""Environment profile uses the common numeric schema, without control special cases."""

import json
from pathlib import Path

import pytest
import yaml
from senior_motion_control.hardware_profile import HardwareMotionProfile


@pytest.fixture(autouse=True)
def navigation_share(monkeypatch):
    """Portable filesystem boundary; this does not exercise the ROS package index."""
    from senior_navigation import parameters

    share = Path("ros2/src/senior_navigation").resolve()
    monkeypatch.setattr(parameters, "_package_share", lambda: share)
    return share


def test_hardware_uses_requested_linear_rates():
    values = json.loads(Path("config/hardware-motion.json").read_text())
    profile = HardwareMotionProfile.model_validate(values)
    assert profile.accel == 0.5
    assert profile.decel == 0.8
    assert profile.reaction_linear_accel == 0.5


def test_standard_simulation_uses_shared_core_profile():
    path = Path("ros2/src/senior_sim/config/motion_profile.json")
    values = json.loads(path.read_text())
    profile = HardwareMotionProfile.model_validate(values)
    assert profile.wheel_topic == "/wheel/odom"
    assert profile.imu_topic == "/imu/data"
    assert profile.cap == 25 / 18
    assert profile.accel == 0.5
    assert profile.decel == 0.8
    assert profile.reaction_linear_accel == 0.5
    assert profile.yaw_accel == 0.5
    assert profile.lag_ms == 200
    assert profile.max_age_ms == 1000


def test_one_navigation_overlay_keeps_static_and_binds_both_live_roles(tmp_path):
    import yaml
    from senior_navigation.parameters import prepare_navigation_parameters, read_navigation_contract

    base = Path("ros2/src/senior_navigation/config/nav2.yaml")
    kwargs = dict(
        output=tmp_path / "nav.yaml",
        contract_directory=tmp_path,
        run_nonce="run",
        host_boot_id="host",
        global_instance="global",
        local_instance="local",
    )
    static = prepare_navigation_parameters(base, mode="static", **kwargs)
    data = yaml.safe_load(static.read_text())
    assert data["local_costmap"]["local_costmap"]["ros__parameters"]["plugins"] == [
        "obstacle_layer",
        "inflation_layer",
    ]
    assert read_navigation_contract(static)["mode"] == "static"
    live = prepare_navigation_parameters(base, mode="live", **kwargs)
    data = yaml.safe_load(live.read_text())
    for role in ("global", "local"):
        params = data[role + "_costmap"][role + "_costmap"]["ros__parameters"]
        assert params["plugins"] == ["static_layer", "current_scan_layer", "inflation_layer"]
        assert params["current_scan_layer"]["role"] == role
        assert params["current_scan_layer"]["contract_directory"] == str(tmp_path)
        assert params["current_scan_layer"]["role_instance_permit"] == role
        assert params["update_frequency"] >= 5
        assert "obstacle_layer" not in params
    assert read_navigation_contract(live)["run_nonce"] == "run"
    from senior_navigation.parameters import rotate_role_permit

    old_receipt = tmp_path / "local-coverage.json"
    old_receipt.write_text("old instance")
    permit = rotate_role_permit(live, "local")
    assert permit != "local" and not old_receipt.exists()
    rotated = yaml.safe_load(live.read_text())
    assert read_navigation_contract(live)["local_instance_permit"] == permit
    assert (
        rotated["local_costmap"]["local_costmap"]["ros__parameters"]["current_scan_layer"][
            "role_instance_permit"
        ]
        == permit
    )
    assert read_navigation_contract(live)["global_instance_permit"] == "global"


async def test_hardware_supervision_holds_one_overlay_until_children_settle(tmp_path, monkeypatch):
    from senior_robot import service_runtime
    from vehicle_manager.profile import VehicleProfile

    profile = VehicleProfile(
        kind="real",
        credentials=tmp_path / "device.json",
        navigation_parameters=Path("ros2/src/senior_navigation/config/nav2.yaml"),
    )
    observed = []
    monkeypatch.setattr(service_runtime, "_host_boot_id", lambda: "test-linux-boot")
    monkeypatch.setattr(
        service_runtime._platform, "_adapter_command", lambda p, _: [str(p.navigation_parameters)]
    )
    monkeypatch.setattr(
        service_runtime._platform, "_motion_command", lambda p, _: [str(p.navigation_parameters)]
    )

    async def supervise(root, command, environment, *, profile, ports):
        adapter, planner = ports.adapter_command(profile, "r"), ports.motion_command(profile, "r")
        assert adapter == planner
        overlay = Path(adapter[0])
        assert overlay.is_file() and overlay.parent.stat().st_mode & 0o777 == 0o700
        data = yaml.safe_load(overlay.read_text())
        contract = data["/**"]["ros__parameters"]["navigation_contract"]
        assert contract["mode"] == "live"
        assert contract["host_boot_id"] == "test-linux-boot"
        assert contract["contract_directory"] == str(overlay.parent)
        assert len(contract["run_nonce"]) == 32
        assert contract["global_instance_permit"] != contract["local_instance_permit"]
        for role in ("global", "local"):
            params = data[role + "_costmap"][role + "_costmap"]["ros__parameters"]
            assert params["plugins"] == ["static_layer", "current_scan_layer", "inflation_layer"]
            layer = params["current_scan_layer"]
            for key in ("mode", "host_boot_id", "contract_directory", "run_nonce"):
                assert layer[key] == contract[key]
            assert layer["role"] == role
            assert layer["role_instance_permit"] == contract[role + "_instance_permit"]
        observed.append(overlay)
        return 7

    monkeypatch.setattr(service_runtime._canonical, "supervise", supervise)
    assert await service_runtime.supervise(tmp_path, [], {}, profile=profile) == 7
    assert not observed[0].exists()
    assert profile.navigation_parameters == Path("ros2/src/senior_navigation/config/nav2.yaml")


def test_navigation_resources_resolve_from_install_share_outside_cwd(
    tmp_path, monkeypatch, navigation_share
):
    import shutil

    from senior_navigation.parameters import prepare_navigation_parameters, read_navigation_contract

    share = tmp_path / "install" / "senior_navigation" / "share" / "senior_navigation"
    for directory in ("config", "behavior_trees"):
        shutil.copytree(navigation_share / directory, share / directory)
    monkeypatch.setattr("senior_navigation.parameters._package_share", lambda: share)
    unrelated = tmp_path / "unrelated"
    unrelated.mkdir()
    monkeypatch.chdir(unrelated)
    output = prepare_navigation_parameters(
        share / "config" / "nav2.yaml",
        output=tmp_path / "nav.yaml",
        mode="live",
        contract_directory=tmp_path,
        run_nonce="run",
        host_boot_id="host",
        global_instance="global",
        local_instance="local",
    )
    data = yaml.safe_load(output.read_text())
    planner = data["planner_server"]["ros__parameters"]["GridBased"]
    bt = data["bt_navigator"]["ros__parameters"]
    assert planner["lattice_filepath"] == str(share / "config" / "lattice_diff.json")
    assert bt["default_nav_to_pose_bt_xml"] == str(share / "behavior_trees" / "navigate.xml")
    assert bt["navigate_to_pose"]["default_nav_to_pose_bt_xml"] == bt["default_nav_to_pose_bt_xml"]
    assert bt["default_nav_through_poses_bt_xml"] == str(
        share / "behavior_trees" / "navigate_through_poses.xml"
    )
    for path in (
        planner["lattice_filepath"],
        bt["default_nav_to_pose_bt_xml"],
        bt["default_nav_through_poses_bt_xml"],
    ):
        assert Path(path).is_absolute() and Path(path).is_file()
    contract = read_navigation_contract(output)
    assert contract == dict(
        mode="live",
        contract_directory=str(tmp_path),
        run_nonce="run",
        host_boot_id="host",
        global_instance_permit="global",
        local_instance_permit="local",
    )


@pytest.mark.parametrize("absolute_lattice", [True, False])
def test_navigation_resources_preserve_custom_absolute_and_resolve_relative(
    tmp_path, monkeypatch, absolute_lattice
):
    from senior_navigation.parameters import prepare_navigation_parameters

    data = yaml.safe_load(Path("ros2/src/senior_navigation/config/nav2.yaml").read_text())
    absolute = tmp_path / "operator.xml"
    absolute.write_text("<root/>")
    relative = tmp_path / "operator-lattice.json"
    relative.write_text("{}")
    bt = data["bt_navigator"]["ros__parameters"]
    bt["default_nav_to_pose_bt_xml"] = str(absolute)
    bt["default_nav_through_poses_bt_xml"] = str(absolute)
    bt["navigate_to_pose"]["default_nav_to_pose_bt_xml"] = str(absolute)
    data["planner_server"]["ros__parameters"]["GridBased"]["lattice_filepath"] = (
        str(relative) if absolute_lattice else relative.name
    )
    base = tmp_path / "operator.yaml"
    base.write_text(yaml.safe_dump(data))
    monkeypatch.chdir(tmp_path.parent)
    output = prepare_navigation_parameters(
        base,
        output=tmp_path / "nav.yaml",
        mode="live",
        contract_directory=tmp_path,
        run_nonce="run",
        host_boot_id="host",
        global_instance="g",
        local_instance="l",
    )
    result = yaml.safe_load(output.read_text())
    bt = result["bt_navigator"]["ros__parameters"]
    assert bt["default_nav_to_pose_bt_xml"] == str(absolute)
    assert bt["default_nav_through_poses_bt_xml"] == str(absolute)
    assert bt["navigate_to_pose"]["default_nav_to_pose_bt_xml"] == str(absolute)
    assert result["planner_server"]["ros__parameters"]["GridBased"]["lattice_filepath"] == str(
        relative
    )


def test_live_overlay_overrides_node_maximum_and_preserves_static_settings(tmp_path):
    import yaml
    from senior_navigation.parameters import prepare_navigation_parameters

    data = yaml.safe_load(Path("ros2/src/senior_navigation/config/nav2.yaml").read_text())
    for role in ("global", "local"):
        p = data[role + "_costmap"][role + "_costmap"]["ros__parameters"]
        p.update(use_maximum=True, footprint_padding=0.07)
        p["static_layer"] = dict(plugin="nav2_costmap_2d::StaticLayer", lethal_cost_threshold=98)
    base = tmp_path / "base.yaml"
    base.write_text(yaml.safe_dump(data))
    output = prepare_navigation_parameters(
        base,
        output=tmp_path / "live.yaml",
        mode="live",
        contract_directory=tmp_path,
        run_nonce="run",
        host_boot_id="host",
        global_instance="g",
        local_instance="l",
    )
    live = yaml.safe_load(output.read_text())
    for role in ("global", "local"):
        before = data[role + "_costmap"][role + "_costmap"]["ros__parameters"]
        p = live[role + "_costmap"][role + "_costmap"]["ros__parameters"]
        assert p["use_maximum"] is False
        assert "use_maximum" not in p["static_layer"]
        assert p["static_layer"]["lethal_cost_threshold"] == 98
        assert p["footprint_padding"] == 0.07
        assert p.get("footprint") == before.get("footprint")
