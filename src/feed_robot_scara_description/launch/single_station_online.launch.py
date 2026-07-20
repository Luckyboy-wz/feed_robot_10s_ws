"""Launch the Gazebo-first online upper_arm_1 single-station task."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description_pkg = get_package_share_directory("feed_robot_scara_description")
    moveit_pkg = get_package_share_directory("feed_robot_scara_moveit_config")
    config = LaunchConfiguration("config")
    target_delay = LaunchConfiguration("target_delay")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_pkg, "launch", "gazebo_rviz_control.launch.py")
        )
    )
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_pkg, "launch", "move_group.launch.py")),
        launch_arguments={"allow_trajectory_execution": "false"}.items(),
    )
    target = Node(
        package="feed_robot_scara_description",
        executable="virtual_single_station_target.py",
        arguments=["--config", config],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    manager = Node(
        package="feed_robot_scara_description",
        executable="station_task_manager.py",
        arguments=["--config", config],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value="config/single_station_test.yaml"),
            DeclareLaunchArgument("target_delay", default_value="15.0"),
            # Gazebo RViz is provided by the included existing launch.  Keep this
            # argument for a stable user-facing launch interface.
            DeclareLaunchArgument("use_rviz", default_value="true"),
            gazebo,
            move_group,
            manager,
            TimerAction(period=target_delay, actions=[target]),
        ]
    )
