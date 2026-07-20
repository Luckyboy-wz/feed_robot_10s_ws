from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    moveit_pkg = get_package_share_directory("feed_robot_scara_moveit_config")
    moveit_demo = f"{moveit_pkg}/launch/demo.launch.py"

    use_rviz = LaunchConfiguration("use_rviz")
    use_virtual_camera = LaunchConfiguration("use_virtual_camera")
    run_validator = LaunchConfiguration("run_validator")
    run_planner = LaunchConfiguration("run_planner")
    target_source = LaunchConfiguration("target_source")
    target_topic = LaunchConfiguration("target_topic")
    camera_wait_timeout = LaunchConfiguration("camera_wait_timeout")
    validator_delay = LaunchConfiguration("validator_delay")
    planner_delay = LaunchConfiguration("planner_delay")
    save_trajectory = LaunchConfiguration("save_trajectory")

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("use_virtual_camera", default_value="true"),
            DeclareLaunchArgument("run_validator", default_value="true"),
            DeclareLaunchArgument("run_planner", default_value="false"),
            DeclareLaunchArgument("target_source", default_value="topic"),
            DeclareLaunchArgument("target_topic", default_value="/feed_target_centers"),
            DeclareLaunchArgument("camera_wait_timeout", default_value="10.0"),
            DeclareLaunchArgument("validator_delay", default_value="2.0"),
            DeclareLaunchArgument("planner_delay", default_value="4.0"),
            DeclareLaunchArgument(
                "save_trajectory",
                default_value="output/left_cage_sequence_trajectory.yaml",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(moveit_demo),
                launch_arguments={
                    "use_rviz": use_rviz,
                    "use_joint_state_gui": "false",
                }.items(),
            ),
            Node(
                package="feed_robot_scara_description",
                executable="virtual_feed_target_camera.py",
                arguments=["--topic", target_topic],
                output="screen",
                condition=IfCondition(use_virtual_camera),
            ),
            TimerAction(
                period=validator_delay,
                actions=[
                    Node(
                        package="feed_robot_scara_description",
                        executable="validate_feed_target_centers.py",
                        arguments=[
                            "--once",
                            "--topic",
                            target_topic,
                            "--wait-timeout",
                            camera_wait_timeout,
                        ],
                        output="screen",
                        condition=IfCondition(run_validator),
                    )
                ],
            ),
            TimerAction(
                period=planner_delay,
                actions=[
                    Node(
                        package="feed_robot_scara_description",
                        executable="plan_left_cage_sequence.py",
                        arguments=[
                            "--target-source",
                            target_source,
                            "--target-topic",
                            target_topic,
                            "--target-wait-timeout",
                            camera_wait_timeout,
                            "--save-trajectory",
                            save_trajectory,
                            "--return-home",
                        ],
                        output="screen",
                        condition=IfCondition(run_planner),
                    )
                ],
            ),
        ]
    )
