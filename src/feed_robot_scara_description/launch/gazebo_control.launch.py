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
    controller_manager_prefix = get_package_prefix("controller_manager")
    xacro_file = os.path.join(pkg_path, "urdf", "feed_robot_scene.urdf.xacro")
    world_file = os.path.join(pkg_path, "worlds", "feed_robot_empty.world")
    spawn_entity_executable = os.path.join(
        gazebo_ros_prefix,
        "lib",
        "gazebo_ros",
        "spawn_entity.py",
    )
    spawner_executable = os.path.join(
        controller_manager_prefix,
        "lib",
        "controller_manager",
        "spawner",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")

    def quiet_cmd(parts, log_path):
        return ["bash", "-lc", ["exec ", *parts, " >> ", log_path, " 2>&1"]]

    robot_description = {
        "robot_description": ParameterValue(
            Command(
                [
                    "xacro ",
                    xacro_file,
                    # Match MoveIt's planning frame.  A different root-link
                    # name leaves static cage collision links in an
                    # unresolvable TF frame during online planning.
                    " gazebo_control:=true root_link:=world",
                ]
            ),
            value_type=str,
        )
    }

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
        arguments=["--ros-args", "--log-level", "warn"],
        output="log",
    )

    gzserver_process = ExecuteProcess(
        cmd=quiet_cmd(
            [
                "gzserver ",
                "-s libgazebo_ros_init.so ",
                "-s libgazebo_ros_factory.so ",
                world_file,
            ],
            "/tmp/feed_robot_gzserver.log",
        ),
        output="log",
    )

    gzclient_process = ExecuteProcess(
        cmd=quiet_cmd(["gzclient"], "/tmp/feed_robot_gzclient.log"),
        output="log",
    )

    spawn_entity_process = ExecuteProcess(
        cmd=quiet_cmd(
            [
                "/usr/bin/python3 ",
                spawn_entity_executable,
                " -entity feed_robot_scene -topic robot_description -x ",
                spawn_x,
                " -y ",
                spawn_y,
                " -z ",
                spawn_z,
            ],
            "/tmp/feed_robot_spawn_entity.log",
        ),
        output="log",
    )

    joint_state_broadcaster_spawner = ExecuteProcess(
        cmd=quiet_cmd(
            [
                "/usr/bin/python3 ",
                spawner_executable,
                " joint_state_broadcaster --controller-manager /controller_manager",
            ],
            "/tmp/feed_robot_joint_state_broadcaster.log",
        ),
        output="log",
    )

    trajectory_controller_spawner = ExecuteProcess(
        cmd=quiet_cmd(
            [
                "/usr/bin/python3 ",
                spawner_executable,
                " all_feed_arms_with_base_controller --controller-manager /controller_manager",
            ],
            "/tmp/feed_robot_trajectory_controller.log",
        ),
        output="log",
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", package_share_parent),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("spawn_x", default_value="-0.45"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_z", default_value="0.0"),
            robot_state_publisher_node,
            gzserver_process,
            TimerAction(period=5.0, actions=[spawn_entity_process]),
            TimerAction(period=8.0, actions=[joint_state_broadcaster_spawner]),
            TimerAction(period=10.0, actions=[trajectory_controller_spawner]),
            TimerAction(period=12.0, actions=[gzclient_process]),
        ]
    )
