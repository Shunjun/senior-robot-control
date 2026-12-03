"""Explicit actions for the installed senior_4wd_dl hardware; no process supervision."""

import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from pydantic import BaseModel, ConfigDict, StrictBool, TypeAdapter

from senior_robot.vendor_launch import restart_prefix

RosScalar = str | bool | int | float
RosParameter = RosScalar | list[str] | list[bool] | list[int] | list[float]
_ROS_PARAMETERS = TypeAdapter(dict[str, RosParameter], config=ConfigDict(allow_inf_nan=False))
Transform = tuple[float, float, float, float, float, float]


class _BaseSettings(BaseModel):
    car_mode: str = ""
    ranger_avoid_flag: StrictBool
    ultrasonic_avoid: StrictBool


class _ImuSettings(BaseModel):
    imu_mode: str = ""


class _CaptureSettings(BaseModel):
    camera_mode: str


class _SerialLidar(BaseModel):
    lidar_port: str
    angle_disable_min: list[int]
    angle_disable_max: list[int]


class _LidarSettings(BaseModel):
    lidar_type: str = ""
    x10: _SerialLidar


class _Transforms(BaseModel):
    model_config = ConfigDict(allow_inf_nan=False)
    base_to_link: Transform
    base_to_gyro: Transform
    base_to_laser: Transform
    base_to_radar: Transform


class _Models(BaseModel):
    senior_4wd_dl: _Transforms


class _RobotModel(BaseModel):
    robot_model: _Models


def _yaml(path: Path) -> object:
    value: object = yaml.safe_load(path.read_text())
    return value


def _value(context: LaunchContext, name: str, default: str = "") -> str:
    value: object = LaunchConfiguration(name, default=default).perform(context)
    if not isinstance(value, str):
        raise TypeError(f"{name}: launch configuration must resolve to a string")
    return value


def _boolean(value: str, field: str) -> bool:
    if value.lower() not in {"true", "false"}:
        raise ValueError(f"{field}: expected true or false")
    return value.lower() == "true"


def _ros_parameters(path: Path, node_path: tuple[str, ...]) -> dict[str, RosParameter]:
    value = _yaml(path)
    for field in node_path:
        if not isinstance(value, dict) or field not in value:
            raise ValueError(f"{path}: missing {'.'.join(node_path)}")
        value = value[field]
    return _ROS_PARAMETERS.validate_python(value, strict=True)


def motion_hardware_nodes(context: LaunchContext) -> list[Node]:
    """Read and validate the whole selection before constructing its long-lived actions."""
    vendor = Path(get_package_share_directory("turn_on_wheeltec_robot"))
    defaults = str(vendor / "config/wheeltec_param.yaml")
    base = _BaseSettings.model_validate(
        _yaml(Path(_value(context, "wheeltec_param_yaml", defaults)))
    )
    imu = _ImuSettings.model_validate(_yaml(Path(_value(context, "imu_mode_yaml", defaults))))
    lidar = _LidarSettings.model_validate(_yaml(Path(_value(context, "lidar_type_yaml", defaults))))
    for key, selected, expected in (
        ("car_mode", base.car_mode, "senior_4wd_dl"),
        ("imu_mode", imu.imu_mode, "stm32"),
        ("lidar_type", lidar.lidar_type, "ls_N10Plus_uart"),
    ):
        if (_value(context, key) or selected) != expected:
            raise ValueError(f"{key}: this launch supports only {expected}")
    if base.ultrasonic_avoid:
        raise ValueError("ultrasonic_avoid: this vehicle launch requires false")
    ranger = _value(context, "ranger_avoid_flag")
    ranger_enabled = _boolean(ranger, "ranger_avoid_flag") if ranger else base.ranger_avoid_flag
    transforms = _RobotModel.model_validate(
        _yaml(Path(_value(context, "robot_model_yaml", str(vendor / "config/robot_model.yaml"))))
    ).robot_model.senior_4wd_dl
    state_publisher = _boolean(
        _value(context, "start_state_publisher", "true"), "start_state_publisher"
    )
    urdf = (
        Path(get_package_share_directory("wheeltec_robot_urdf")) / "urdf/senior_4wd_dl_robot.urdf"
    )
    robot_description = ""
    if state_publisher:
        if not urdf.is_file():
            raise ValueError(f"robot_description: missing {urdf}")
        robot_description = urdf.read_text(encoding="utf-8")
    ekf = (
        "carto"
        if _boolean(_value(context, "carto_slam", "false"), "carto_slam")
        else "nav"
        if _boolean(_value(context, "robot_nav", "false"), "robot_nav")
        else ""
    )
    ekf_path = vendor / "config" / (f"ekf_{ekf}.yaml" if ekf else "ekf.yaml")
    if not ekf_path.is_file():
        raise ValueError(f"ekf: missing {ekf_path}")
    lidar_parameters = _ros_parameters(
        Path(get_package_share_directory("lslidar_driver")) / "config/lslidar_x10.yaml",
        ("x10", "lslidar_driver_node", "ros__parameters"),
    )
    lidar_parameters.update(
        lidar_model="N10Plus",
        serial_port=lidar.x10.lidar_port,
        angle_disable_min=lidar.x10.angle_disable_min,
        angle_disable_max=lidar.x10.angle_disable_max,
    )
    prefix = restart_prefix()
    nodes = [
        Node(
            package="turn_on_wheeltec_robot",
            executable="wheeltec_robot_node",
            prefix=prefix,
            output="screen",
            remappings=[],
            parameters=[
                {
                    "usart_port_name": "/dev/wheeltec_controller",
                    "serial_baud_rate": 115200,
                    "robot_frame_id": "base_footprint",
                    "odom_frame_id": "odom_combined",
                    "cmd_vel": "cmd_vel",
                    "akm_cmd_vel": "none",
                    "product_number": 0,
                    "odom_x_scale": 1.0,
                    "odom_y_scale": 1.0,
                    "odom_z_scale_positive": 1.0,
                    "odom_z_scale_negative": 1.0,
                    "car_mode": "senior_4wd_dl",
                    "ranger_avoid_flag": ranger_enabled,
                    "ultrasonic_avoid": False,
                }
            ],
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            prefix=prefix,
            name=f"{ekf}_ekf_filter_node" if ekf else "ekf_filter_node",
            parameters=[ekf_path],
            remappings=[("/odometry/filtered", "odom_combined")],
        ),
    ]
    if state_publisher:
        nodes.extend(
            [
                Node(
                    package="robot_state_publisher",
                    executable="robot_state_publisher",
                    name="robot_state_publisher",
                    prefix=prefix,
                    parameters=[
                        {
                            "robot_description": ParameterValue(robot_description, value_type=str),
                        }
                    ],
                ),
                Node(
                    package="joint_state_publisher",
                    executable="joint_state_publisher",
                    name="joint_state_publisher",
                    prefix=prefix,
                ),
            ]
        )
    for name, child, transform in (
        ("base_to_link", "base_link", transforms.base_to_link),
        ("base_to_gyro", "gyro_link", transforms.base_to_gyro),
        ("base_to_laser", "laser", transforms.base_to_laser),
        ("base_to_radar", "radar", transforms.base_to_radar),
    ):
        arguments = [
            part
            for flag, value in zip(
                ("--x", "--y", "--z", "--yaw", "--pitch", "--roll"), transform, strict=True
            )
            for part in (flag, str(value))
        ]
        nodes.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name=name,
                prefix=prefix,
                arguments=[*arguments, "--frame-id", "base_footprint", "--child-frame-id", child],
            )
        )
    nodes.append(
        Node(
            package="lslidar_driver",
            executable="lslidar_driver_node",
            name="lslidar_driver_node",
            namespace="x10",
            prefix=prefix,
            parameters=[lidar_parameters],
            output="screen",
        )
    )
    return nodes


def _capture_override(value: str, default: RosScalar, name: str) -> RosScalar:
    """Decode only the existing scalar launch arguments, preserving literal strings."""
    # //Compatible: the former XML's public scalar overrides keep their original types.
    if isinstance(default, bool):
        return _boolean(value, name)
    if isinstance(default, int):
        try:
            return int(value)
        except ValueError as exc:
            raise ValueError(f"{name}: expected an integer") from exc
    if isinstance(default, float):
        try:
            result = float(value)
        except ValueError as exc:
            raise ValueError(f"{name}: expected a finite number") from exc
        if not math.isfinite(result):
            raise ValueError(f"{name}: expected a finite number")
        return result
    return value


def astra_capture_node(context: LaunchContext) -> Node:
    """Construct capture only when requested; SDK calibration and internal TF stay installed."""
    vendor = Path(get_package_share_directory("turn_on_wheeltec_robot"))
    settings = _CaptureSettings.model_validate(_yaml(vendor / "config/wheeltec_param.yaml"))
    if settings.camera_mode != "astra":
        raise ValueError("camera_mode: this capture launch supports only astra")
    defaults = _ros_parameters(
        Path(get_package_share_directory("senior_robot")) / "config/astra_capture.yaml",
        ("/**", "ros__parameters"),
    )
    values: dict[str, RosScalar] = {}
    for name, default in defaults.items():
        if not isinstance(default, (str, bool, int, float)):
            raise ValueError(f"astra_capture.{name}: expected a scalar default")
        values[name] = _capture_override(_value(context, name, str(default)), default, name)
    camera_name = values.get("camera_name")
    if not isinstance(camera_name, str) or not camera_name:
        raise ValueError("camera_name: expected a nonempty string")
    return Node(
        package="astra_camera",
        executable="astra_camera_node",
        name="camera",
        namespace=camera_name,
        output="screen",
        # Explicit types prevent launch's YAML inference from changing hex IDs or empty URLs.
        parameters=[
            {name: ParameterValue(value, value_type=type(value)) for name, value in values.items()}
        ],
        remappings=[
            (f"/{camera_name}/depth/color/points", f"/{camera_name}/depth_registered/points")
        ],
    )
