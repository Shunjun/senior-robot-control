"""Nav2 for the differential chassis. This launch does not start a simulator.

The controller output is private to this launch. motion_output remains the only
/cmd_vel publisher. The behavior tree has no rotation before the path.
"""

import secrets
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def _legacy_parameters(use_sim_time):
    share = FindPackageShare("senior_navigation")
    return RewrittenYaml(
        source_file=LaunchConfiguration("parameters"),
        root_key="",
        param_rewrites={
            "lattice_filepath": PathJoinSubstitution([share, "config", "lattice_diff.json"]),
            "default_nav_to_pose_bt_xml": PathJoinSubstitution(
                [share, "behavior_trees", "navigate.xml"]
            ),
            # //Compatible: Humble activates the through-poses navigator as well.
            "default_nav_through_poses_bt_xml": PathJoinSubstitution(
                [share, "behavior_trees", "navigate_through_poses.xml"]
            ),
            "use_sim_time": use_sim_time,
        },
        convert_types=True,
    )


def _members(context):
    use_sim_time = LaunchConfiguration("use_sim_time")
    external_controller = LaunchConfiguration("external_controller")
    vehicle_run = LaunchConfiguration("vehicle_run", default="").perform(context)
    if vehicle_run:
        from senior_navigation.parameters import vehicle_velocity_topic

        topic = vehicle_velocity_topic(vehicle_run)
        params = LaunchConfiguration("parameters")
        # One process group per map. Never respawn a single stale costmap.
        owner = {"prefix": "", "on_exit": Shutdown(reason="vehicle navigation member exited")}
    else:
        from vehicle_core.launch_recovery import lifecycle_owner_prefix

        topic = f"/control/navigation/run_{secrets.token_hex(16)}/cmd_vel"
        params = _legacy_parameters(use_sim_time)
        owner = {"prefix": lifecycle_owner_prefix()}
    remappings = [("cmd_vel", topic), ("/cmd_vel", topic)]
    lifecycle = [
        "controller_server",
        "planner_server",
        "bt_navigator",
    ]
    servers = [
        Node(
            condition=UnlessCondition(external_controller),
            package="nav2_controller",
            executable="controller_server",
            **owner,
            sigterm_timeout="2.5",
            sigkill_timeout="0.5",
            name="controller_server",
            output="screen",
            parameters=[params],
            remappings=remappings,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            **owner,
            sigterm_timeout="2.5",
            sigkill_timeout="0.5",
            name="planner_server",
            output="screen",
            parameters=[params],
            remappings=remappings,
        ),
        Node(
            condition=UnlessCondition(external_controller),
            package="nav2_bt_navigator",
            executable="bt_navigator",
            **owner,
            sigterm_timeout="2.5",
            sigkill_timeout="0.5",
            name="bt_navigator",
            output="screen",
            parameters=[params],
            remappings=remappings,
        ),
    ]
    managers = [
        Node(
            condition=IfCondition(external_controller),
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            **owner,
            sigterm_timeout="2.5",
            sigkill_timeout="0.5",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "attempt_respawn_reconnection": False,
                    "node_names": ["planner_server"],
                }
            ],
        ),
        Node(
            condition=UnlessCondition(external_controller),
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            **owner,
            sigterm_timeout="2.5",
            sigkill_timeout="0.5",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "autostart": True,
                    "attempt_respawn_reconnection": False,
                    "node_names": lifecycle,
                }
            ],
        ),
    ]
    if vehicle_run:
        return [*servers, *managers]
    adapters = [
        Node(
            condition=UnlessCondition(external_controller),
            package="senior_navigation",
            executable="navigation_adapter",
            **owner,
            sigterm_timeout="2.5",
            sigkill_timeout="0.5",
            name="navigation_adapter",
            output="screen",
            parameters=[params],
        ),
    ]
    return context.locals.senior_lifecycle_recovery.bind([*servers, *managers, *adapters])


def _entry_actions(context):
    from vehicle_core.launch_recovery import lifecycle_group_command

    if context.get_locals_as_dict().get("senior_lifecycle_recovery") is not None:
        return _members(context)
    external = IfCondition(LaunchConfiguration("external_controller")).evaluate(context)
    simulated = IfCondition(LaunchConfiguration("use_sim_time")).evaluate(context)
    arguments = {
        "use_sim_time": "true" if simulated else "false",
        "external_controller": "true" if external else "false",
        "parameters": LaunchConfiguration("parameters").perform(context),
    }
    return [
        ExecuteProcess(
            cmd=lifecycle_group_command(
                str(Path(__file__).resolve()),
                arguments,
            ),
            prefix="",
            output="screen",
            sigterm_timeout="9.0",
            sigkill_timeout="1.0",
        )
    ]


def _entry(context):
    if LaunchConfiguration("vehicle_run", default="").perform(context):
        if IfCondition(LaunchConfiguration("external_controller")).evaluate(context):
            raise ValueError("vehicle navigation requires the internal controller")
        return _members(context)
    from vehicle_core.lifecycle_events import resource_handlers

    actions = _entry_actions(context)
    # The outer lifecycle owner is the registered root; its descendants are
    # discovered only beneath that birth-verified PID, never by executable name.
    if context.get_locals_as_dict().get("senior_lifecycle_recovery") is not None:
        return actions
    return [*resource_handlers("navigation", actions), *actions]


def generate_launch_description():
    share = FindPackageShare("senior_navigation")
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "parameters", default_value=PathJoinSubstitution([share, "config", "nav2.yaml"])
            ),
            DeclareLaunchArgument("external_controller", default_value="false"),
            DeclareLaunchArgument("vehicle_run", default_value=""),
            OpaqueFunction(function=_entry),
        ]
    )
