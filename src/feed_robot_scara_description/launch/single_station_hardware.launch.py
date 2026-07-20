"""Launch upper_arm_1 hardware workflow with explicit real-I/O gates.

Defaults are intentionally no-I/O.  Gazebo is never started from this launch.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _make_bridge(context, *_unused):
    config = LaunchConfiguration("config").perform(context)
    mock = _as_bool(LaunchConfiguration("mock").perform(context))
    real_io = _as_bool(LaunchConfiguration("real_io").perform(context))
    real_motion = _as_bool(LaunchConfiguration("real_motion").perform(context))
    operator_confirmed = _as_bool(
        LaunchConfiguration("operator_confirmed").perform(context)
    )
    safe_stop_preflight = _as_bool(
        LaunchConfiguration("safe_stop_preflight").perform(context)
    )
    parked_joints_confirmed = _as_bool(
        LaunchConfiguration("parked_joints_confirmed").perform(context)
    )
    if mock and (
        real_io or real_motion or operator_confirmed or safe_stop_preflight
        or parked_joints_confirmed
    ):
        raise RuntimeError("mock:=true cannot be combined with real_io/real_motion")
    arguments = ["--config", config, "--mock" if mock else "--no-mock"]
    if real_io:
        arguments.append("--allow-real-io")
    if real_motion:
        arguments.append("--allow-real-motion")
    if operator_confirmed:
        arguments.append("--operator-confirmed")
    if safe_stop_preflight:
        arguments.append("--allow-safe-stop-preflight")
    if parked_joints_confirmed:
        arguments.append("--assumed-parked-joints-confirmed")
    return [
        Node(
            package="feed_robot_scara_description",
            executable="upper_arm1_hardware_bridge.py",
            arguments=arguments,
            output="screen",
        )
    ]


def generate_launch_description():
    description_pkg = get_package_share_directory("feed_robot_scara_description")
    moveit_pkg = get_package_share_directory("feed_robot_scara_moveit_config")
    config = LaunchConfiguration("config")
    robot_description = {
        "robot_description": ParameterValue(
            Command(
                ["xacro ", os.path.join(description_pkg, "urdf", "feed_robot_scene.urdf.xacro")]
            ),
            value_type=str,
        )
    }
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_pkg, "launch", "move_group.launch.py")),
        launch_arguments={"allow_trajectory_execution": "false"}.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config", default_value="config/single_station_hardware.yaml"
            ),
            DeclareLaunchArgument(
                "mock",
                default_value="false",
                description="Use in-memory devices for safe RViz/plan-only preview.",
            ),
            DeclareLaunchArgument(
                "real_io",
                default_value="false",
                description="Open CAN/RS485 only for read-only health feedback; no motion authorization.",
            ),
            DeclareLaunchArgument(
                "real_motion",
                default_value="false",
                description="Permit explicit home/action motion only with the execution YAML and all runtime gates.",
            ),
            DeclareLaunchArgument(
                "operator_confirmed",
                default_value="false",
                description="Confirm physical checklist completion before real motion is even armable.",
            ),
            DeclareLaunchArgument(
                "safe_stop_preflight",
                default_value="false",
                description=(
                    "Permit only an explicitly called RS04 type-4 stop/type-2-feedback "
                    "preflight; it may release holding torque and does not enable motion."
                ),
            ),
            DeclareLaunchArgument(
                "parked_joints_confirmed",
                default_value="false",
                description=(
                    "Confirm that every non-measured arm/base axis is physically parked at "
                    "the selected YAML's assumed_parked_joint_positions values."
                ),
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz for visual supervision; set false for headless checks.",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[robot_description],
                output="screen",
            ),
            move_group,
            OpaqueFunction(function=_make_bridge),
            Node(
                package="feed_robot_scara_description",
                executable="station_task_manager.py",
                arguments=["--config", config, "--no-auto-start"],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", os.path.join(description_pkg, "rviz", "display.rviz")],
                condition=IfCondition(LaunchConfiguration("use_rviz")),
                output="screen",
            ),
        ]
    )
