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
    gazebo_control_launch = os.path.join(pkg_path, "launch", "gazebo_control.launch.py")

    trajectory = LaunchConfiguration("trajectory")
    segments = LaunchConfiguration("segments")
    speed_scale = LaunchConfiguration("speed_scale")
    hardware_rate = LaunchConfiguration("hardware_rate")
    can_port = LaunchConfiguration("can_port")
    frame_gap = LaunchConfiguration("frame_gap")
    log_every = LaunchConfiguration("log_every")
    hardware_delay = LaunchConfiguration("hardware_delay")
    gazebo_play_delay = LaunchConfiguration("gazebo_play_delay")
    run_hardware = LaunchConfiguration("run_hardware")
    repeat = LaunchConfiguration("repeat")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_control_launch),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    can_driver = Node(
        package="feed_robot_scara_description",
        executable="rs04_usbcan_serial_driver.py",
        arguments=[
            "--port",
            can_port,
            "--enable-bus",
            "--frame-gap",
            frame_gap,
            "--log-every",
            log_every,
        ],
        output="screen",
        condition=IfCondition(run_hardware),
    )

    hardware_full = Node(
        package="feed_robot_scara_description",
        executable="play_upper_arm1_smooth_hardware.py",
        arguments=[
            "--full",
            "--trajectory",
            trajectory,
            "--point-policy",
            "segment_endpoint_hold",
            "--speed-scale",
            speed_scale,
            "--rate",
            hardware_rate,
            "--publisher-warmup",
            "0.5",
        ],
        output="screen",
        condition=IfCondition(
            PythonExpression(["'", run_hardware, "' == 'true' and '", segments, "' == ''"])
        ),
    )

    hardware_segments = Node(
        package="feed_robot_scara_description",
        executable="play_upper_arm1_smooth_hardware.py",
        arguments=[
            "--segments",
            segments,
            "--trajectory",
            trajectory,
            "--point-policy",
            "segment_endpoint_hold",
            "--speed-scale",
            speed_scale,
            "--rate",
            hardware_rate,
            "--publisher-warmup",
            "0.5",
        ],
        output="screen",
        condition=IfCondition(
            PythonExpression(["'", run_hardware, "' == 'true' and '", segments, "' != ''"])
        ),
    )

    gazebo_full = Node(
        package="feed_robot_scara_description",
        executable="execute_saved_trajectory.py",
        arguments=[
            "--mode",
            "action",
            "--trajectory",
            trajectory,
            "--speed-scale",
            speed_scale,
            "--repeat",
            repeat,
            "--zero-header-stamp",
            "--prepend-current-state",
        ],
        output="screen",
        condition=IfCondition(PythonExpression(["'", segments, "' == ''"])),
    )

    gazebo_segments = Node(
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
            "--repeat",
            repeat,
            "--zero-header-stamp",
            "--prepend-current-state",
        ],
        output="screen",
        condition=IfCondition(PythonExpression(["'", segments, "' != ''"])),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "trajectory",
                default_value="output/left_cage_sequence_trajectory.yaml",
                description="Saved trajectory YAML to play in Gazebo.",
            ),
            DeclareLaunchArgument(
                "segments",
                default_value="",
                description="Optional segment filter. Empty means full saved trajectory.",
            ),
            DeclareLaunchArgument(
                "speed_scale",
                default_value="0.7",
                description="Speed scale for both Gazebo and hardware playback.",
            ),
            DeclareLaunchArgument(
                "hardware_rate",
                default_value="5",
                description="Endpoint-hold refresh rate for hardware CSP commands.",
            ),
            DeclareLaunchArgument(
                "can_port",
                default_value="/dev/ttyUSB0",
                description="Vendor USB-CAN serial adapter port.",
            ),
            DeclareLaunchArgument(
                "frame_gap",
                default_value="0.005",
                description="Delay between USB-CAN serial frames.",
            ),
            DeclareLaunchArgument(
                "log_every",
                default_value="50",
                description="Print one USB-CAN TX log every N frames.",
            ),
            DeclareLaunchArgument(
                "hardware_delay",
                default_value="18.0",
                description="Seconds to wait before starting hardware playback.",
            ),
            DeclareLaunchArgument(
                "gazebo_play_delay",
                default_value="22.0",
                description="Seconds to wait before starting Gazebo trajectory playback.",
            ),
            DeclareLaunchArgument(
                "run_hardware",
                default_value="false",
                description=(
                    "Unsafe legacy option: starts USB-CAN I/O. It is disabled by default; "
                    "use the dedicated hardware bridge instead."
                ),
            ),
            DeclareLaunchArgument(
                "repeat",
                default_value="1",
                description="Number of times to repeat the Gazebo trajectory playback.",
            ),
            gazebo,
            can_driver,
            TimerAction(period=hardware_delay, actions=[hardware_full, hardware_segments]),
            TimerAction(period=gazebo_play_delay, actions=[gazebo_full, gazebo_segments]),
        ]
    )
