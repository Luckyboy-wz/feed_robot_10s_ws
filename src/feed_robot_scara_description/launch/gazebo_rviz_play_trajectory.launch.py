import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory("feed_robot_scara_description")
    gazebo_rviz_launch = os.path.join(pkg_path, "launch", "gazebo_rviz_control.launch.py")

    trajectory = LaunchConfiguration("trajectory")
    segments = LaunchConfiguration("segments")
    play_delay = LaunchConfiguration("play_delay")
    speed_scale = LaunchConfiguration("speed_scale")
    auto_play = LaunchConfiguration("auto_play")
    prepend_current_state = LaunchConfiguration("prepend_current_state")

    gazebo_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_rviz_launch),
    )

    play_full_trajectory = Node(
        package="feed_robot_scara_description",
        executable="execute_saved_trajectory.py",
        arguments=[
            "--mode",
            "action",
            "--trajectory",
            trajectory,
            "--speed-scale",
            speed_scale,
            "--zero-header-stamp",
            "--prepend-current-state",
        ],
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    auto_play,
                    "' == 'true' and '",
                    segments,
                    "' == '' and '",
                    prepend_current_state,
                    "' == 'true'",
                ]
            )
        ),
    )

    play_full_trajectory_without_prepend = Node(
        package="feed_robot_scara_description",
        executable="execute_saved_trajectory.py",
        arguments=[
            "--mode",
            "action",
            "--trajectory",
            trajectory,
            "--speed-scale",
            speed_scale,
            "--zero-header-stamp",
        ],
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    auto_play,
                    "' == 'true' and '",
                    segments,
                    "' == '' and '",
                    prepend_current_state,
                    "' == 'false'",
                ]
            )
        ),
    )

    play_selected_segments = Node(
        package="feed_robot_scara_description",
        executable="execute_saved_trajectory.py",
        arguments=[
            "--mode",
            "action",
            "--trajectory",
            trajectory,
            "--segments",
            segments,
            "--speed-scale",
            speed_scale,
            "--zero-header-stamp",
            "--prepend-current-state",
        ],
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    auto_play,
                    "' == 'true' and '",
                    segments,
                    "' != '' and '",
                    prepend_current_state,
                    "' == 'true'",
                ]
            )
        ),
    )

    play_selected_segments_without_prepend = Node(
        package="feed_robot_scara_description",
        executable="execute_saved_trajectory.py",
        arguments=[
            "--mode",
            "action",
            "--trajectory",
            trajectory,
            "--segments",
            segments,
            "--speed-scale",
            speed_scale,
            "--zero-header-stamp",
        ],
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    auto_play,
                    "' == 'true' and '",
                    segments,
                    "' != '' and '",
                    prepend_current_state,
                    "' == 'false'",
                ]
            )
        ),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "trajectory",
                default_value="output/left_cage_sequence_trajectory.yaml",
                description="Saved trajectory YAML to play into Gazebo.",
            ),
            DeclareLaunchArgument(
                "segments",
                default_value="",
                description="Optional segment filter, for example 6 or 3-7. Empty plays all segments.",
            ),
            DeclareLaunchArgument(
                "play_delay",
                default_value="22.0",
                description="Seconds to wait before starting trajectory playback.",
            ),
            DeclareLaunchArgument(
                "speed_scale",
                default_value="1.0",
                description="Trajectory speed scale passed to execute_saved_trajectory.py.",
            ),
            DeclareLaunchArgument(
                "auto_play",
                default_value="true",
                description="Set false to launch Gazebo/RViz without automatically playing the trajectory.",
            ),
            DeclareLaunchArgument(
                "prepend_current_state",
                default_value="true",
                description="Prepend current joint states before playback for stable jump-in previews.",
            ),
            gazebo_rviz,
            TimerAction(
                period=play_delay,
                actions=[
                    play_full_trajectory,
                    play_full_trajectory_without_prepend,
                    play_selected_segments,
                    play_selected_segments_without_prepend,
                ],
            ),
        ]
    )
