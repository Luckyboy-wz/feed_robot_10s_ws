import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_path = get_package_share_directory("feed_robot_scara_description")
    package_share_parent = os.path.dirname(pkg_path)
    gazebo_ros_prefix = get_package_prefix("gazebo_ros")
    xacro_file = os.path.join(pkg_path, "urdf", "feed_robot_scene.urdf.xacro")
    world_file = os.path.join(pkg_path, "worlds", "feed_robot_empty.world")
    spawn_entity_executable = os.path.join(
        gazebo_ros_prefix,
        "lib",
        "gazebo_ros",
        "spawn_entity.py",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", xacro_file, " gazebo_static:=true root_link:=gazebo_world"]),
            value_type=str,
        )
    }

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
        output="screen",
    )

    gzserver_process = ExecuteProcess(
        cmd=[
            "gzserver",
            "--verbose",
            "-s",
            "libgazebo_ros_init.so",
            "-s",
            "libgazebo_ros_factory.so",
            world_file,
        ],
        output="screen",
    )

    gzclient_process = ExecuteProcess(
        cmd=["gzclient"],
        output="screen",
    )

    spawn_entity_process = ExecuteProcess(
        cmd=[
            "/usr/bin/python3",
            spawn_entity_executable,
            "-entity",
            "feed_robot_scene",
            "-topic",
            "robot_description",
            "-x",
            "0",
            "-y",
            "0",
            "-z",
            "0",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", package_share_parent),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            robot_state_publisher_node,
            gzserver_process,
            TimerAction(period=5.0, actions=[spawn_entity_process]),
            TimerAction(period=7.0, actions=[gzclient_process]),
        ]
    )
