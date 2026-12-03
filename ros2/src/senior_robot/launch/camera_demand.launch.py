"""Project-owned capture actions and independently requested image processors."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from senior_robot.hardware_launch import astra_capture_node

from vehicle_core.ros_wiring import TOPICS


def camera_actions(context):
    component = LaunchConfiguration("component").perform(context)
    if component == "capture":
        return [astra_capture_node(context)]
    if component in {"jpeg", "depth_compressed"}:
        stream = "color" if component == "jpeg" else "depth"
        limited = getattr(TOPICS, f"senior_camera_{stream}_compression_input")
        limiter = Node(
            package="senior_sensor_ingress",
            executable="camera_rate_limit",
            name=f"limit_{stream}_compression",
            parameters=[{"input_topic": f"/camera/{stream}/image_raw", "output_topic": limited}],
        )
    if component == "jpeg":
        output = "/camera/color/image_raw/compressed"
        return [
            limiter,
            Node(
                package="image_transport",
                executable="republish",
                name="republish_color_compressed",
                arguments=["raw", "compressed"],
                remappings=[("in", limited), ("out/compressed", output)],
                parameters=[{"format": "jpeg", "jpeg_quality": 85}],
            ),
        ]
    if component == "depth_compressed":
        return [
            limiter,
            Node(
                package="image_transport",
                executable="republish",
                name="republish_depth_compressed",
                arguments=["raw", "compressedDepth"],
                remappings=[
                    ("in", limited),
                    ("out/compressedDepth", "/camera/depth/image_raw/compressedDepth"),
                ],
                output="screen",
            ),
        ]
    raise ValueError(f"unsupported camera component: {component}")


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("component", default_value="capture"),
            OpaqueFunction(function=camera_actions),
        ]
    )
