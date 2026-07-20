import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory("feed_robot_scara_description")
    gazebo_control_launch = os.path.join(pkg_path, "launch", "gazebo_control.launch.py")
    rviz_config = os.path.join(pkg_path, "rviz", "gazebo_control.rviz")

    gazebo_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_control_launch),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription(
        [
            gazebo_control,
            TimerAction(period=14.0, actions=[rviz_node]),
        ]
    )
