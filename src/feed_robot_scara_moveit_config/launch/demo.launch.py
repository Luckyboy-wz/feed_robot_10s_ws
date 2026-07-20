from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "feed_robot_scene",
        package_name="feed_robot_scara_moveit_config",
    ).to_moveit_configs()

    package_path = moveit_config.package_path
    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument("use_rviz", default_value="true"))
    ld.add_action(DeclareLaunchArgument("use_joint_state_gui", default_value="true"))

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(package_path / "launch/static_virtual_joint_tfs.launch.py")
            )
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package_path / "launch/rsp.launch.py"))
        )
    )

    ld.add_action(
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            parameters=[moveit_config.robot_description],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_joint_state_gui")),
        )
    )

    ld.add_action(
        Node(
            package="feed_robot_scara_description",
            executable="publish_home_joint_state.py",
            arguments=["--duration", "300.0"],
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("use_joint_state_gui")),
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(package_path / "launch/move_group.launch.py")
            ),
            launch_arguments={"allow_trajectory_execution": "false"}.items(),
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(package_path / "launch/moveit_rviz.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )

    return ld
