#!/usr/bin/python3

import argparse
import json
from pathlib import Path
import struct
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class SavedTrajectoryExecutor(Node):
    def __init__(self, args):
        super().__init__("execute_saved_trajectory")
        self.args = args
        self.data = self.load_trajectory(args.trajectory)
        self.selected_segments = self.select_segments(self.data["segments"], args.segments)
        self.joint_state_pub = None
        self.trajectory_pub = None
        self.action_client = None
        self.current_joint_positions = {}
        self.current_state_sub = None
        self.csp_gain_pub = None
        self.csp_gain_status_sub = None
        self.csp_gain_status_by_token = {}
        self.hardware_config = None
        self.hardware_joint_filter = self.parse_hardware_joint_filter(args.hardware_joints)
        self.action_joint_filter = self.parse_hardware_joint_filter(args.action_joints)
        self.rs485_pub = None
        self.can_pub = None
        self.can_status_sub = None
        self.can_status_by_token = {}
        self.initialized_can_joints = set()

        if args.mode == "joint_states":
            self.joint_state_pub = self.create_publisher(JointState, args.joint_states_topic, 100)
        elif args.mode == "topic":
            self.trajectory_pub = self.create_publisher(
                JointTrajectory,
                args.trajectory_topic,
                100,
            )
        elif args.mode == "action":
            self.action_client = ActionClient(self, FollowJointTrajectory, args.action_name)
            if args.prepend_current_state:
                self.current_state_sub = self.create_subscription(
                    JointState,
                    args.joint_states_topic,
                    self.on_joint_state,
                    10,
                )
            if args.csp_gains or args.interactive_csp_gains:
                self.csp_gain_pub = self.create_publisher(String, args.csp_gain_topic, 10)
                self.csp_gain_status_sub = self.create_subscription(
                    String, args.csp_gain_status_topic, self.on_csp_gain_status, 10
                )
        elif args.mode == "hardware":
            self.hardware_config = self.load_hardware_config(args.hardware_config)
            rs485_topic = self.hardware_config["rs485"]["topic"]
            can_topic = self.hardware_config["can"]["topic"]
            self.rs485_pub = self.create_publisher(String, rs485_topic, 100)
            self.can_pub = self.create_publisher(String, can_topic, 100)
            self.can_status_sub = self.create_subscription(
                String,
                args.hardware_can_status_topic,
                self.on_can_status,
                10,
            )

    def load_trajectory(self, path):
        trajectory_path = Path(path).expanduser()
        if not trajectory_path.exists():
            raise RuntimeError(f"Trajectory file does not exist: {trajectory_path}")

        with trajectory_path.open("r", encoding="utf-8") as stream:
            data = yaml.safe_load(stream)

        if data.get("format") != "feed_robot_left_cage_sequence_trajectory_v1":
            raise RuntimeError(f"Unsupported trajectory format: {data.get('format')!r}")
        if not data.get("segments"):
            raise RuntimeError("Trajectory file has no segments")
        return data

    def load_hardware_config(self, path):
        config_path = Path(path).expanduser()
        if not config_path.is_absolute():
            if not config_path.exists():
                package_share = Path(get_package_share_directory("feed_robot_scara_description"))
                config_path = package_share / path
        if not config_path.exists():
            raise RuntimeError(f"Hardware config does not exist: {config_path}")

        with config_path.open("r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        if config.get("format") != "feed_robot_hardware_interface_v1":
            raise RuntimeError(f"Unsupported hardware config format: {config.get('format')!r}")
        for bus in ("rs485", "can"):
            if bus not in config or "topic" not in config[bus] or "joints" not in config[bus]:
                raise RuntimeError(f"Hardware config is missing {bus}.topic or {bus}.joints")
        return config

    def execute(self):
        self.get_logger().info(
            f"Executing {len(self.selected_segments)} trajectory segments in {self.args.mode} mode"
        )
        if self.args.dry_run:
            self.print_summary()
            return
        if self.args.mode == "action" and self.args.interactive_csp_gains:
            self.execute_interactive_csp_tuning()
            return
        if self.args.mode == "action" and (
            self.args.csp_gains or self.args.interactive_csp_gains
        ):
            self.apply_csp_gains()

        for repeat_index in range(self.args.repeat):
            if self.args.repeat > 1:
                self.get_logger().info(
                    f"Trajectory repeat {repeat_index + 1}/{self.args.repeat}"
                )
            if self.args.mode == "joint_states":
                self.execute_joint_states()
            elif self.args.mode == "topic":
                self.execute_topic()
            elif self.args.mode == "action":
                self.execute_action()
            elif self.args.mode == "hardware":
                self.execute_hardware()
            if repeat_index + 1 < self.args.repeat:
                time.sleep(self.args.repeat_pause)

    def execute_interactive_csp_tuning(self):
        cycle = 1
        while True:
            self.get_logger().info(f"Interactive CSP tuning cycle {cycle}")
            self.apply_csp_gains()
            self.execute_action()
            cycle += 1

    def on_joint_state(self, msg):
        for name, position in zip(msg.name, msg.position):
            self.current_joint_positions[name] = position

    def on_can_status(self, msg):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        token = payload.get("token")
        if token:
            self.can_status_by_token[str(token)] = payload

    def on_csp_gain_status(self, msg):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        token = payload.get("token")
        if token:
            self.csp_gain_status_by_token[str(token)] = payload

    def print_summary(self):
        for segment in self.selected_segments:
            points = segment.get("points", [])
            duration = points[-1]["time_from_start"] if points else 0.0
            self.get_logger().info(
                f"Segment {segment['index']}: {segment['name']} "
                f"({len(points)} points, {duration:.3f}s)"
            )

    def execute_joint_states(self):
        self.get_logger().info(f"Publishing preview states on {self.args.joint_states_topic}")
        for segment in self.selected_segments:
            self.execute_segment_as_joint_states(segment)
            self.pause_between_segments()
        self.get_logger().info("Joint-state preview finished")

    def execute_segment_as_joint_states(self, segment):
        joint_names = segment["joint_names"]
        points = segment["points"]
        if not points:
            return

        self.get_logger().info(f"Preview segment {segment['index']}: {segment['name']}")
        previous_t = 0.0
        for point in points:
            t = point["time_from_start"] / self.args.speed_scale
            time.sleep(max(0.0, t - previous_t))
            previous_t = t

            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(joint_names)
            msg.position = list(point["positions"])
            self.joint_state_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.0)

    def execute_topic(self):
        self.get_logger().info(f"Publishing trajectories on {self.args.trajectory_topic}")
        time.sleep(self.args.publisher_warmup)
        for segment in self.selected_segments:
            trajectory = self.make_joint_trajectory(segment)
            self.get_logger().info(f"Publish segment {segment['index']}: {segment['name']}")
            self.trajectory_pub.publish(trajectory)
            self.wait_for_segment(trajectory)
            self.pause_between_segments()
        self.get_logger().info("Topic trajectory execution finished")

    def execute_action(self):
        self.get_logger().info(f"Waiting for action server {self.args.action_name}")
        if not self.action_client.wait_for_server(timeout_sec=self.args.wait_timeout):
            raise RuntimeError(f"Action server is not available: {self.args.action_name}")

        if self.args.action_combine_segments:
            trajectory = self.make_combined_action_trajectory()
            self.send_action_goal(trajectory, "combined selected segments")
            self.get_logger().info("Action trajectory execution finished")
            return

        for segment in self.selected_segments:
            trajectory = self.make_joint_trajectory(segment)
            self.send_action_goal(trajectory, f"segment {segment['index']}: {segment['name']}")
            self.pause_between_segments()
        self.get_logger().info("Action trajectory execution finished")

    def send_action_goal(self, trajectory, label):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        goal.goal_time_tolerance = self.seconds_to_duration(self.args.goal_time_tolerance)

        self.get_logger().info(f"Send {label}")
        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"Controller rejected {label}")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        if result is None or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            error_code = None if result is None else result.result.error_code
            error_text = "" if result is None else result.result.error_string
            raise RuntimeError(f"{label} failed: code={error_code}, {error_text}")

    def apply_csp_gains(self):
        if self.args.interactive_csp_gains:
            try:
                defaults = [float(value.strip()) for value in self.args.csp_gain_defaults.split(",")]
            except ValueError as exc:
                raise RuntimeError("--csp-gain-defaults must contain three numbers") from exc
            if len(defaults) != 3:
                raise RuntimeError("--csp-gain-defaults must contain spd_kp,spd_ki,loc_kp")
            labels = ("spd_kp", "spd_ki", "loc_kp")
            values = []
            print("输入本轮 ID2 CSP 参数；直接回车保留方括号中的值。")
            for label, default in zip(labels, defaults):
                entered = input(f"{label} [{default:g}]: ").strip()
                try:
                    value = default if not entered else float(entered)
                except ValueError as exc:
                    raise RuntimeError(f"{label} 必须是数字") from exc
                if value < 0.0:
                    raise RuntimeError(f"{label} 不能小于 0")
                values.append(value)
            self.args.csp_gains = ",".join(str(value) for value in values)
            self.args.csp_gain_defaults = self.args.csp_gains
        try:
            values = [float(value.strip()) for value in self.args.csp_gains.split(",")]
            can_ids = [int(value.strip(), 0) for value in self.args.csp_gain_can_ids.split(",")]
        except ValueError as exc:
            raise RuntimeError("CSP gain values and CAN IDs must be numeric") from exc
        if len(values) != 3 or not can_ids or any(value < 0.0 for value in values):
            raise RuntimeError("--csp-gains requires spd_kp,spd_ki,loc_kp and a CAN ID")
        token = f"csp_gain_{time.monotonic_ns()}"
        command = {
            "token": token,
            "can_ids": can_ids,
            "spd_kp": values[0],
            "spd_ki": values[1],
            "loc_kp": values[2],
        }
        self.get_logger().info(f"Write CSP gains to {can_ids}: {values}")
        time.sleep(self.args.csp_gain_warmup)
        msg = String()
        msg.data = json.dumps(command, separators=(",", ":"))
        self.csp_gain_pub.publish(msg)
        deadline = time.monotonic() + self.args.csp_gain_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            status = self.csp_gain_status_by_token.pop(token, None)
            if status is not None:
                if not status.get("ok", False):
                    raise RuntimeError("CSP gain write failed: " + status.get("message", "unknown"))
                time.sleep(self.args.csp_gain_settle)
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError("Timed out waiting for CSP gain write confirmation")

    def execute_hardware(self):
        rs485_topic = self.hardware_config["rs485"]["topic"]
        can_topic = self.hardware_config["can"]["topic"]
        self.get_logger().info(
            f"Publishing hardware commands: RS485 -> {rs485_topic}, CAN -> {can_topic}"
        )
        if self.hardware_joint_filter:
            self.get_logger().info(
                "Hardware joint filter: " + ", ".join(sorted(self.hardware_joint_filter))
            )
        self.validate_hardware_mapping()
        self.initialized_can_joints.clear()
        time.sleep(self.args.publisher_warmup)
        self.preflight_hardware_can()

        for segment in self.selected_segments:
            self.get_logger().info(f"Hardware segment {segment['index']}: {segment['name']}")
            self.execute_segment_as_hardware(segment)
            self.wait_for_hardware_pp_joints(segment)
            self.publish_hardware_feedback(segment)
            self.pause_between_segments()
        self.get_logger().info("Hardware command publishing finished")

    def preflight_hardware_can(self):
        if not self.args.hardware_can_setup_once or not self.selected_segments:
            return

        segment = self.selected_segments[0]
        points = segment.get("points", [])
        if not points:
            return
        point = points[0]
        velocities = point.get("velocities", [])
        commands = []
        for joint_index, (joint_name, position) in enumerate(
            zip(segment["joint_names"], point["positions"])
        ):
            if self.hardware_joint_filter and joint_name not in self.hardware_joint_filter:
                continue
            mapping = self.get_hardware_joint_mapping(joint_name)
            if mapping is None:
                continue
            bus, joint_config = mapping
            mode = joint_config.get("mode", "private_csp_position")
            if bus != "can" or mode != "private_csp_position":
                continue
            velocity = velocities[joint_index] if joint_index < len(velocities) else None
            command_bus, payload = self.make_hardware_joint_command(
                joint_name,
                position,
                velocity,
                mapping,
            )
            if command_bus == "can":
                commands.append(payload)

        if not commands:
            return

        token = f"can_preflight_{time.monotonic_ns()}"
        stamp = self.get_clock().now().to_msg()
        self.can_pub.publish(
            self.make_hardware_message(
                segment,
                -1,
                stamp,
                commands,
                completion_token=token,
                completion_event="can_preflight_complete",
            )
        )
        self.get_logger().info(
            f"Waiting for CAN preflight setup before trajectory timing ({len(commands)} joints)"
        )
        deadline = time.monotonic() + self.args.hardware_can_preflight_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            status = self.can_status_by_token.pop(token, None)
            if status is not None:
                if not bool(status.get("ok", False)):
                    raise RuntimeError(
                        "CAN preflight setup failed: "
                        + json.dumps(status, ensure_ascii=False)
                    )
                self.get_logger().info("CAN preflight setup completed")
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError(
            f"CAN preflight setup timed out after {self.args.hardware_can_preflight_timeout:.2f}s"
        )

    def validate_hardware_mapping(self):
        mapped = set(self.hardware_config["rs485"]["joints"])
        mapped.update(self.hardware_config["can"]["joints"])
        trajectory_joints = set()
        for segment in self.selected_segments:
            trajectory_joints.update(segment["joint_names"])
        if self.hardware_joint_filter:
            trajectory_joints.intersection_update(self.hardware_joint_filter)
        missing = sorted(trajectory_joints - mapped)
        if missing:
            raise RuntimeError("Hardware config has no mapping for joints: " + ", ".join(missing))

    def execute_segment_as_hardware(self, segment):
        joint_names = segment["joint_names"]
        segment_duration = 0.0
        if segment["points"]:
            segment_duration = float(segment["points"][-1]["time_from_start"]) / self.args.speed_scale
        points = self.select_hardware_points(segment["points"])
        final_positions = segment["points"][-1]["positions"] if segment["points"] else []
        first_sample_index = points[0][0] if points else None
        last_sample_index = points[-1][0] if points else None
        last_pp_command_time = {}
        segment_start = time.monotonic()
        published_points = 0
        max_lag = 0.0
        for point_index, point in points:
            t = point["time_from_start"] / self.args.speed_scale
            lag = self.sleep_until(segment_start + t)
            max_lag = max(max_lag, lag)

            rs485_commands = []
            can_commands = []
            velocities = point.get("velocities", [])
            for joint_index, (joint_name, position) in enumerate(zip(joint_names, point["positions"])):
                if self.hardware_joint_filter and joint_name not in self.hardware_joint_filter:
                    continue
                mapping = self.get_hardware_joint_mapping(joint_name)
                if mapping is None:
                    continue
                bus, joint_config = mapping
                pp_policy = self.pp_command_policy(joint_config)
                if pp_policy == "segment_start_endpoint":
                    if point_index != first_sample_index:
                        continue
                    if joint_index >= len(final_positions):
                        continue
                    position = final_positions[joint_index]
                    velocity = 0.0
                elif pp_policy == "sampled":
                    should_send = self.should_send_sampled_pp_command(
                        joint_name,
                        joint_config,
                        t,
                        point_index == first_sample_index,
                        point_index == last_sample_index,
                        last_pp_command_time,
                    )
                    if not should_send:
                        continue
                    velocity = 0.0
                else:
                    velocity = velocities[joint_index] if joint_index < len(velocities) else None
                command = self.make_hardware_joint_command(
                    joint_name,
                    position,
                    velocity,
                    mapping,
                )
                if command is None:
                    continue
                command_bus, payload = command
                if command_bus == "rs485":
                    rs485_commands.append(payload)
                elif command_bus == "can":
                    can_commands.append(payload)

            stamp = self.get_clock().now().to_msg()
            if rs485_commands:
                self.rs485_pub.publish(
                    self.make_hardware_message(segment, point_index, stamp, rs485_commands)
                )
            if can_commands:
                self.can_pub.publish(
                    self.make_hardware_message(segment, point_index, stamp, can_commands)
                )
                published_points += 1
            rclpy.spin_once(self, timeout_sec=0.0)
        if published_points:
            self.get_logger().info(
                f"Hardware segment {segment['index']} published {published_points} CAN points "
                f"(max timing lag {max_lag * 1000.0:.1f} ms)"
            )
        if self.args.hardware_point_policy == "segment_endpoint":
            self.sleep_until(segment_start + segment_duration)

    def get_hardware_joint_mapping(self, joint_name):
        for bus in ("rs485", "can"):
            joint_config = self.hardware_config[bus]["joints"].get(joint_name)
            if joint_config is not None:
                return bus, joint_config
        return None

    @staticmethod
    def pp_command_policy(joint_config):
        if joint_config.get("mode") != "private_pp_position":
            return ""
        policy = joint_config.get("pp_command_policy", "segment_start_endpoint")
        if policy in ("segment_start_endpoint", "start_endpoint", "endpoint_start"):
            return "segment_start_endpoint"
        if policy in ("sampled", "low_rate", "rate_limited"):
            return "sampled"
        return ""

    def should_send_sampled_pp_command(
        self,
        joint_name,
        joint_config,
        sample_time,
        is_first_sample,
        is_last_sample,
        last_pp_command_time,
    ):
        if is_first_sample or is_last_sample:
            last_pp_command_time[joint_name] = sample_time
            return True

        rate_hz = float(joint_config.get("pp_command_rate_hz", 3.0))
        if rate_hz <= 0.0:
            return False
        min_period = 1.0 / rate_hz
        previous = last_pp_command_time.get(joint_name)
        if previous is None or sample_time - previous >= min_period - 1.0e-9:
            last_pp_command_time[joint_name] = sample_time
            return True
        return False

    @staticmethod
    def sleep_until(target_time):
        now = time.monotonic()
        remaining = target_time - now
        if remaining > 0.0:
            time.sleep(remaining)
            return max(0.0, time.monotonic() - target_time)
        return -remaining

    def select_hardware_points(self, points):
        indexed = list(enumerate(points))
        if self.args.hardware_point_policy == "all":
            if self.args.hardware_interpolation_rate > 0.0:
                return self.interpolate_hardware_points(points)
            return indexed
        if self.args.hardware_point_policy == "last":
            return indexed[-1:] if indexed else []
        if self.args.hardware_point_policy == "segment_endpoint":
            if not indexed:
                return []
            point_index, point = indexed[-1]
            immediate_point = dict(point)
            immediate_point["time_from_start"] = 0.0
            return [(point_index, immediate_point)]
        if self.args.hardware_point_policy == "segment_endpoint_hold":
            return self.make_segment_endpoint_hold_points(points)
        raise RuntimeError(f"Unsupported hardware point policy: {self.args.hardware_point_policy}")

    def make_segment_endpoint_hold_points(self, points):
        if not points:
            return []
        end = points[-1]
        end_t = float(end["time_from_start"])
        if end_t <= 0.0:
            immediate_point = dict(end)
            immediate_point["time_from_start"] = 0.0
            return [(0, immediate_point)]

        hold_rate = (
            self.args.hardware_interpolation_rate
            if self.args.hardware_interpolation_rate > 0.0
            else 10.0
        )
        command_period = self.args.speed_scale / hold_rate
        held_points = []
        sample_index = 0
        epsilon = max(1.0e-12, command_period * 1.0e-9)
        while True:
            t = sample_index * command_period
            if t >= end_t - epsilon:
                break
            held_points.append(
                (
                    sample_index,
                    {
                        "time_from_start": t,
                        "positions": list(end["positions"]),
                    },
                )
            )
            sample_index += 1
        held_points.append(
            (
                sample_index,
                {
                    "time_from_start": end_t,
                    "positions": list(end["positions"]),
                },
            )
        )
        return held_points

    def interpolate_hardware_points(self, points):
        if len(points) < 2:
            return list(enumerate(points))
        if self.args.hardware_interpolation_method in ("cubic", "quintic", "septic"):
            return self.interpolate_hardware_points_endpoint_smooth(points)

        command_period = self.args.speed_scale / self.args.hardware_interpolation_rate
        point_times = [float(point["time_from_start"]) for point in points]
        if any(end_t <= start_t for start_t, end_t in zip(point_times, point_times[1:])):
            raise RuntimeError(
                "Hardware trajectory point times must be strictly increasing for interpolation"
            )
        interpolated = []
        sample_index = 0

        def append_sample(time_from_start, positions):
            nonlocal sample_index
            interpolated.append(
                (
                    sample_index,
                    {
                        "time_from_start": time_from_start,
                        "positions": positions,
                    },
                )
            )
            sample_index += 1

        trajectory_start = point_times[0]
        trajectory_end = point_times[-1]
        append_sample(trajectory_start, list(points[0]["positions"]))

        # Use one time grid for the whole trajectory segment.  Resetting the
        # sample clock for every MoveIt interval and forcing every interval
        # endpoint into the output produced duplicate timestamps and sub-cycle
        # bursts at the original waypoint rate.  Those bursts are especially
        # visible on the loaded second joint.
        interval_index = 0
        grid_index = 1
        epsilon = max(1.0e-12, command_period * 1.0e-9)
        while True:
            t = trajectory_start + grid_index * command_period
            if t >= trajectory_end - epsilon:
                break

            while (
                interval_index + 1 < len(points) - 1
                and t > float(points[interval_index + 1]["time_from_start"]) + epsilon
            ):
                interval_index += 1

            start = points[interval_index]
            end = points[interval_index + 1]
            append_sample(t, self.interpolate_positions(start, end, t))
            grid_index += 1

        if trajectory_end > trajectory_start + epsilon:
            append_sample(trajectory_end, list(points[-1]["positions"]))

        return interpolated

    def interpolate_hardware_points_endpoint_smooth(self, points):
        start = points[0]
        end = points[-1]
        start_t = float(start["time_from_start"])
        end_t = float(end["time_from_start"])
        duration = end_t - start_t
        if duration <= 0.0:
            return list(enumerate(points))

        command_period = self.args.speed_scale / self.args.hardware_interpolation_rate
        interpolated = []
        sample_index = 0
        start_positions = list(start["positions"])
        end_positions = list(end["positions"])

        def append_sample(time_from_start, positions, velocities=None):
            nonlocal sample_index
            point = {
                "time_from_start": time_from_start,
                "positions": positions,
            }
            if velocities is not None:
                point["velocities"] = velocities
            interpolated.append((sample_index, point))
            sample_index += 1

        def endpoint_blend(ratio):
            ratio2 = ratio * ratio
            ratio3 = ratio2 * ratio
            if self.args.hardware_interpolation_method == "cubic":
                return 3.0 * ratio2 - 2.0 * ratio3
            ratio4 = ratio3 * ratio
            ratio5 = ratio4 * ratio
            if self.args.hardware_interpolation_method == "quintic":
                return 10.0 * ratio3 - 15.0 * ratio4 + 6.0 * ratio5
            ratio6 = ratio5 * ratio
            ratio7 = ratio6 * ratio
            return 35.0 * ratio4 - 84.0 * ratio5 + 70.0 * ratio6 - 20.0 * ratio7

        def endpoint_blend_derivative(ratio):
            ratio2 = ratio * ratio
            if self.args.hardware_interpolation_method == "cubic":
                return 6.0 * ratio - 6.0 * ratio2
            ratio3 = ratio2 * ratio
            ratio4 = ratio3 * ratio
            if self.args.hardware_interpolation_method == "quintic":
                return 30.0 * ratio2 - 60.0 * ratio3 + 30.0 * ratio4
            ratio5 = ratio4 * ratio
            ratio6 = ratio5 * ratio
            return 140.0 * ratio3 - 420.0 * ratio4 + 420.0 * ratio5 - 140.0 * ratio6

        append_sample(start_t, start_positions, [0.0 for _ in start_positions])
        grid_index = 1
        epsilon = max(1.0e-12, command_period * 1.0e-9)
        while True:
            t = start_t + grid_index * command_period
            if t >= end_t - epsilon:
                break
            ratio = (t - start_t) / duration
            blend = endpoint_blend(ratio)
            blend_velocity = endpoint_blend_derivative(ratio) * self.args.speed_scale / duration
            append_sample(
                t,
                [
                    p0 + (p1 - p0) * blend
                    for p0, p1 in zip(start_positions, end_positions)
                ],
                [
                    (p1 - p0) * blend_velocity
                    for p0, p1 in zip(start_positions, end_positions)
                ],
            )
            grid_index += 1
        append_sample(end_t, end_positions, [0.0 for _ in end_positions])
        return interpolated

    def interpolate_positions(self, start, end, sample_time):
        if self.args.hardware_interpolation_method == "linear":
            return self.interpolate_positions_linear(start, end, sample_time)
        if self.args.hardware_interpolation_method == "hermite":
            return self.interpolate_positions_hermite(start, end, sample_time)
        raise RuntimeError(
            f"Unsupported hardware interpolation method: {self.args.hardware_interpolation_method}"
        )

    @staticmethod
    def interpolate_positions_linear(start, end, sample_time):
        start_t = float(start["time_from_start"])
        end_t = float(end["time_from_start"])
        ratio = (sample_time - start_t) / (end_t - start_t)
        return [
            a + (b - a) * ratio
            for a, b in zip(start["positions"], end["positions"])
        ]

    def interpolate_positions_hermite(self, start, end, sample_time):
        start_positions = start["positions"]
        end_positions = end["positions"]
        start_velocities = start.get("velocities", [])
        end_velocities = end.get("velocities", [])
        if (
            len(start_velocities) != len(start_positions)
            or len(end_velocities) != len(end_positions)
        ):
            return self.interpolate_positions_linear(start, end, sample_time)

        start_t = float(start["time_from_start"])
        end_t = float(end["time_from_start"])
        duration = end_t - start_t
        ratio = (sample_time - start_t) / duration
        ratio2 = ratio * ratio
        ratio3 = ratio2 * ratio
        h00 = 2.0 * ratio3 - 3.0 * ratio2 + 1.0
        h10 = ratio3 - 2.0 * ratio2 + ratio
        h01 = -2.0 * ratio3 + 3.0 * ratio2
        h11 = ratio3 - ratio2

        return [
            h00 * p0 + h10 * duration * v0 + h01 * p1 + h11 * duration * v1
            for p0, v0, p1, v1 in zip(
                start_positions,
                start_velocities,
                end_positions,
                end_velocities,
            )
        ]

    def make_hardware_joint_command(self, joint_name, position, velocity=None, mapping=None):
        mapping = mapping if mapping is not None else self.get_hardware_joint_mapping(joint_name)
        if mapping is None:
            return None
        bus, joint_config = mapping
        scale = float(joint_config.get("position_scale", 1.0))
        offset = float(joint_config.get("position_offset", 0.0))
        return bus, {
            "joint": joint_name,
            "device_id": joint_config["device_id"],
            "position": position * scale + offset,
            "velocity": None if velocity is None else velocity * scale,
            "unit": joint_config.get("unit", ""),
            "protocol_frames": self.make_protocol_frames(
                bus,
                joint_name,
                joint_config,
                position,
                velocity,
            ),
        }
        return None

    def make_protocol_frames(self, bus, joint_name, joint_config, source_position, source_velocity=None):
        if bus == "rs485":
            return self.make_cl2c_pr_absolute_frames(joint_config, source_position)
        if bus == "can":
            return self.make_rs04_private_position_frames(
                joint_name,
                joint_config,
                source_position,
                source_velocity,
            )
        return []

    def make_cl2c_pr_absolute_frames(self, joint_config, source_position):
        address = joint_config.get("modbus_address")
        if address is None:
            return []

        scale = float(joint_config.get("position_scale", 1.0))
        offset = float(joint_config.get("position_offset", 0.0))
        target_counts = int(round(source_position * scale + offset))
        target_u32 = target_counts & 0xFFFFFFFF
        position_high = (target_u32 >> 16) & 0xFFFF
        position_low = target_u32 & 0xFFFF
        speed = int(joint_config.get("default_speed_rpm", 600))
        accel = int(joint_config.get("default_accel_ms_per_1000rpm", 50))
        decel = int(joint_config.get("default_decel_ms_per_1000rpm", 50))

        return [
            {
                "protocol": "modbus_rtu",
                "driver": "CL2C-RS57",
                "motor": "57CME12X-BZ",
                "operation": "write_single_register",
                "slave_id": address,
                "register": "0x000F",
                "value": 0x0001,
                "description": "software force enable",
            },
            {
                "protocol": "modbus_rtu",
                "driver": "CL2C-RS57",
                "motor": "57CME12X-BZ",
                "operation": "write_multiple_registers",
                "slave_id": address,
                "start_register": "0x6200",
                "registers": [
                    {"address": "0x6200", "name": "Pr9.00 mode", "value": 0x0001},
                    {"address": "0x6201", "name": "Pr9.01 position_high", "value": position_high},
                    {"address": "0x6202", "name": "Pr9.02 position_low", "value": position_low},
                    {"address": "0x6203", "name": "Pr9.03 speed_rpm", "value": speed},
                    {"address": "0x6204", "name": "Pr9.04 accel", "value": accel},
                    {"address": "0x6205", "name": "Pr9.05 decel", "value": decel},
                    {"address": "0x6206", "name": "Pr9.06 dwell", "value": 0},
                    {"address": "0x6207", "name": "Pr9.07 trigger", "value": 0},
                ],
                "target_counts_signed": target_counts,
            },
            {
                "protocol": "modbus_rtu",
                "driver": "CL2C-RS57",
                "motor": "57CME12X-BZ",
                "operation": "write_single_register",
                "slave_id": address,
                "register": "0x6002",
                "value": 0x0010,
                "description": "trigger PR motion",
            }
        ]

    def make_rs04_private_position_frames(
        self,
        joint_name,
        joint_config,
        source_position,
        source_velocity=None,
    ):
        can_id = joint_config.get("can_id")
        if can_id is None:
            return []

        master_id = int(self.hardware_config["can"].get("master_id", 253))
        scale = float(joint_config.get("position_scale", 1.0))
        offset = float(joint_config.get("position_offset", 0.0))
        target_position = source_position * scale + offset
        mode = joint_config.get("mode", "private_csp_position")
        limit_spd = float(joint_config.get("default_limit_spd_rad_s", 5.0))
        profile_velocity = float(joint_config.get("default_profile_velocity_rad_s", limit_spd))
        profile_accel = float(joint_config.get("default_profile_accel_rad_s2", profile_velocity))
        mit_kp = float(joint_config.get("mit_kp", 20.0))
        mit_kd = float(joint_config.get("mit_kd", 2.0))
        mit_velocity_source = joint_config.get("mit_velocity_source", "fixed")
        mit_velocity = float(joint_config.get("mit_velocity", 0.0))
        mit_torque = float(joint_config.get("mit_torque", 0.0))
        if mode == "private_mit_position" and mit_velocity_source == "trajectory":
            target_velocity = 0.0 if source_velocity is None else float(source_velocity) * scale
        else:
            target_velocity = mit_velocity

        frames = []
        if not self.args.hardware_can_setup_once or joint_name not in self.initialized_can_joints:
            if mode == "private_pp_position":
                frames.extend(
                    [
                        self.make_rs04_type4_disable_frame(can_id, master_id),
                        self.make_rs04_type18_frame(can_id, master_id, 0x7005, bytes([1]), "set run_mode PP"),
                        self.make_rs04_type18_frame(
                            can_id,
                            master_id,
                            0x7024,
                            struct.pack("<f", profile_velocity),
                            "set PP vel_max",
                        ),
                        self.make_rs04_type18_frame(
                            can_id,
                            master_id,
                            0x7025,
                            struct.pack("<f", profile_accel),
                            "set PP acc_set",
                        ),
                        self.make_rs04_type3_enable_frame(can_id, master_id),
                    ]
                )
            elif mode == "private_mit_position":
                frames.extend(
                    [
                        self.make_rs04_type4_disable_frame(can_id, master_id),
                        self.make_rs04_type18_frame(can_id, master_id, 0x7005, bytes([0]), "set run_mode MIT"),
                        self.make_rs04_type3_enable_frame(can_id, master_id),
                    ]
                )
            else:
                frames.extend(
                    [
                        self.make_rs04_type4_disable_frame(can_id, master_id),
                        self.make_rs04_type18_frame(can_id, master_id, 0x7005, bytes([5]), "set run_mode CSP"),
                        self.make_rs04_type18_frame(
                            can_id,
                            master_id,
                            0x7017,
                            struct.pack("<f", limit_spd),
                            "set limit_spd",
                        ),
                        self.make_rs04_type3_enable_frame(can_id, master_id),
                    ]
                )
            self.initialized_can_joints.add(joint_name)

        if mode == "private_mit_position":
            frames.append(
                self.make_rs04_type1_operation_frame(
                    can_id,
                    target_position,
                    target_velocity,
                    mit_kp,
                    mit_kd,
                    mit_torque,
                )
            )
            return frames

        loc_ref_frame = self.make_rs04_type18_frame(
            can_id,
            master_id,
            0x7016,
            struct.pack("<f", target_position),
            "set loc_ref",
        )
        loc_ref_frame.update(
            {
                "operation": "smart_position",
                "can_id": int(can_id),
                "source_position": float(source_position),
                "target_position": float(target_position),
                "position_offset": float(offset),
                "position_scale": float(scale),
                "zero_period": 2.0 * 3.141592653589793,
                "feedback_timeout": 0.05,
            }
        )
        frames.append(loc_ref_frame)
        return frames

    def make_rs04_type1_operation_frame(self, can_id, position, velocity, kp, kd, torque):
        pos_limit = 4.0 * 3.141592653589793
        vel_limit = 15.0
        torque_limit = 120.0
        kp_limit = 5000.0
        kd_limit = 100.0

        position_u16 = self.scale_signed_to_u16(position, pos_limit)
        velocity_u16 = self.scale_signed_to_u16(velocity, vel_limit)
        torque_u16 = self.scale_signed_to_u16(torque, torque_limit)
        kp_u16 = self.scale_unsigned_to_u16(kp, kp_limit)
        kd_u16 = self.scale_unsigned_to_u16(kd, kd_limit)
        return {
            "protocol": "rs04_private_can",
            "operation": "operation_control",
            "description": "MIT operation control",
            "can_id_extended": self.rs04_extended_id(1, torque_u16, can_id),
            "dlc": 8,
            "data": list(struct.pack(">HHHH", position_u16, velocity_u16, kp_u16, kd_u16)),
            "position": float(position),
            "velocity": float(velocity),
            "kp": float(kp),
            "kd": float(kd),
            "torque": float(torque),
        }

    @staticmethod
    def scale_signed_to_u16(value, limit):
        value = max(-limit, min(limit, float(value)))
        return int(((value / limit) + 1.0) * 0x7FFF) & 0xFFFF

    @staticmethod
    def scale_unsigned_to_u16(value, limit):
        value = max(0.0, min(limit, float(value)))
        return int((value / limit) * 0xFFFF) & 0xFFFF

    def publish_hardware_feedback(self, segment):
        if not self.args.hardware_feedback_after_segment:
            return
        if not self.can_pub or not segment.get("points"):
            return

        joint_names = segment["joint_names"]
        final_positions = segment["points"][-1]["positions"]
        commands = []
        for joint_name, source_position in zip(joint_names, final_positions):
            if self.hardware_joint_filter and joint_name not in self.hardware_joint_filter:
                continue
            joint_config = self.hardware_config["can"]["joints"].get(joint_name)
            if not joint_config or joint_config.get("can_id") is None:
                continue
            scale = float(joint_config.get("position_scale", 1.0))
            offset = float(joint_config.get("position_offset", 0.0))
            can_id = int(joint_config["can_id"])
            commands.append(
                {
                    "joint": joint_name,
                    "device_id": joint_config.get("device_id", joint_name),
                    "position": float(source_position) * scale + offset,
                    "unit": joint_config.get("unit", ""),
                    "protocol_frames": [
                        {
                            "protocol": "rs04_private_can",
                            "operation": "read_feedback",
                            "can_id": can_id,
                            "tag": f"segment_end {segment['index']} {joint_name}",
                            "source_target": float(source_position),
                            "position_offset": offset,
                            "position_scale": scale,
                            "zero_period": 2.0 * 3.141592653589793,
                            "feedback_timeout": self.args.hardware_feedback_timeout,
                        }
                    ],
                }
            )
        if not commands:
            return

        stamp = self.get_clock().now().to_msg()
        self.can_pub.publish(self.make_hardware_message(segment, "feedback", stamp, commands))
        rclpy.spin_once(self, timeout_sec=0.0)
        if self.args.hardware_feedback_wait > 0.0:
            time.sleep(self.args.hardware_feedback_wait)

    def wait_for_hardware_pp_joints(self, segment):
        if not self.args.hardware_wait_pp_segments:
            return
        if not self.can_pub or not segment.get("points"):
            return

        joint_names = segment["joint_names"]
        final_positions = segment["points"][-1]["positions"]
        joints = []
        for joint_name, source_position in zip(joint_names, final_positions):
            if self.hardware_joint_filter and joint_name not in self.hardware_joint_filter:
                continue
            joint_config = self.hardware_config["can"]["joints"].get(joint_name)
            if not joint_config or joint_config.get("mode") != "private_pp_position":
                continue
            if self.pp_command_policy(joint_config) not in ("segment_start_endpoint", "sampled"):
                continue
            can_id = joint_config.get("can_id")
            if can_id is None:
                continue
            joints.append(
                {
                    "can_id": int(can_id),
                    "source_target": float(source_position),
                    "position_offset": float(joint_config.get("position_offset", 0.0)),
                    "position_scale": float(joint_config.get("position_scale", 1.0)),
                    "tolerance": float(
                        joint_config.get(
                            "pp_arrival_tolerance",
                            self.args.hardware_pp_arrival_tolerance,
                        )
                    ),
                }
            )
        if not joints:
            return

        token = f"pp_segment_{segment['index']}_{time.monotonic_ns()}"
        stamp = self.get_clock().now().to_msg()
        command = {
            "joint": "__pp_segment_wait__",
            "device_id": "__pp_segment_wait__",
            "unit": "",
            "protocol_frames": [
                {
                    "protocol": "rs04_private_can",
                    "operation": "wait_home_complete",
                    "token": token,
                    "label": f"segment {segment['index']} PP arrival",
                    "joints": joints,
                    "timeout": self.args.hardware_pp_arrival_timeout,
                    "poll_period": self.args.hardware_pp_arrival_poll,
                    "tolerance": self.args.hardware_pp_arrival_tolerance,
                    "feedback_timeout": self.args.hardware_feedback_timeout,
                    "zero_period": 2.0 * 3.141592653589793,
                }
            ],
        }
        self.can_status_by_token.pop(token, None)
        self.can_pub.publish(self.make_hardware_message(segment, "pp_wait", stamp, [command]))
        rclpy.spin_once(self, timeout_sec=0.0)

        self.get_logger().info(
            f"Waiting for PP joint arrival after segment {segment['index']} "
            f"(timeout {self.args.hardware_pp_arrival_timeout:.1f}s)"
        )
        deadline = time.monotonic() + self.args.hardware_pp_arrival_timeout + 2.0
        while time.monotonic() < deadline:
            payload = self.can_status_by_token.get(token)
            if payload is not None:
                if payload.get("ok"):
                    self.get_logger().info(f"PP joint arrival confirmed for segment {segment['index']}")
                    return
                raise RuntimeError(
                    "PP joint arrival failed: "
                    + json.dumps(payload, ensure_ascii=False)
                )
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f"Timed out waiting for PP joint arrival after segment {segment['index']}")

    def make_rs04_type3_enable_frame(self, can_id, master_id):
        return {
            "protocol": "rs04_private_can",
            "operation": "enable",
            "can_id_extended": self.rs04_extended_id(3, master_id, can_id),
            "dlc": 8,
            "data": [0] * 8,
        }

    def make_rs04_type4_disable_frame(self, can_id, master_id):
        return {
            "protocol": "rs04_private_can",
            "operation": "disable",
            "can_id_extended": self.rs04_extended_id(4, master_id, can_id),
            "dlc": 8,
            "data": [0] * 8,
        }

    def make_rs04_type18_frame(self, can_id, master_id, index, value_bytes, description):
        data = bytearray(8)
        data[0:2] = int(index).to_bytes(2, byteorder="little", signed=False)
        data[4 : 4 + len(value_bytes)] = value_bytes
        return {
            "protocol": "rs04_private_can",
            "operation": "write_parameter",
            "description": description,
            "can_id_extended": self.rs04_extended_id(0x12, master_id, can_id),
            "dlc": 8,
            "data": list(data),
            "index": f"0x{index:04X}",
        }

    @staticmethod
    def rs04_extended_id(mode, data, target_id):
        return ((int(mode) & 0x1F) << 24) | ((int(data) & 0xFFFF) << 8) | (int(target_id) & 0xFF)

    def make_hardware_message(
        self,
        segment,
        point_index,
        stamp,
        commands,
        completion_token=None,
        completion_event=None,
    ):
        msg = String()
        payload = {
            "stamp": {
                "sec": stamp.sec,
                "nanosec": stamp.nanosec,
            },
            "segment_index": segment["index"],
            "segment_name": segment["name"],
            "point_index": point_index,
            "commands": commands,
        }
        if completion_token is not None:
            payload["completion_token"] = str(completion_token)
        if completion_event is not None:
            payload["completion_event"] = str(completion_event)
        msg.data = json.dumps(payload, separators=(",", ":"))
        return msg

    @staticmethod
    def parse_hardware_joint_filter(value):
        if not value:
            return set()
        return {item.strip() for item in value.split(",") if item.strip()}

    @staticmethod
    def parse_segment_filter(value):
        if not value:
            return set()

        selected = set()
        for item in value.split(","):
            item = item.strip()
            if not item:
                continue
            if "-" in item:
                start_text, end_text = item.split("-", 1)
                start = int(start_text)
                end = int(end_text)
                if start > end:
                    raise RuntimeError(f"Invalid segment range: {item}")
                selected.update(range(start, end + 1))
            else:
                selected.add(int(item))
        return selected

    def select_segments(self, segments, value):
        selected_indexes = self.parse_segment_filter(value)
        if not selected_indexes:
            return list(segments)

        selected_segments = [
            segment for segment in segments if int(segment["index"]) in selected_indexes
        ]
        found_indexes = {int(segment["index"]) for segment in selected_segments}
        missing_indexes = sorted(selected_indexes - found_indexes)
        if missing_indexes:
            raise RuntimeError(
                "Trajectory has no segment index: "
                + ", ".join(str(index) for index in missing_indexes)
            )
        return selected_segments

    def action_joint_indices(self, segment):
        source_joint_names = list(segment["joint_names"])
        if not self.action_joint_filter:
            return source_joint_names, list(range(len(source_joint_names)))
        missing = sorted(self.action_joint_filter - set(source_joint_names))
        if missing:
            raise RuntimeError(
                f"Segment {segment['index']} lacks requested action joints: " + ", ".join(missing)
            )
        indices = [
            index
            for index, name in enumerate(source_joint_names)
            if name in self.action_joint_filter
        ]
        return source_joint_names, indices

    def make_joint_trajectory(self, segment, prepend_current_state=None):
        trajectory = JointTrajectory()
        if not self.args.zero_header_stamp:
            trajectory.header.stamp = self.get_clock().now().to_msg()
        source_joint_names, indices = self.action_joint_indices(segment)
        trajectory.joint_names = [source_joint_names[index] for index in indices]

        if prepend_current_state is None:
            prepend_current_state = self.args.prepend_current_state
        time_offset = 0.0
        if prepend_current_state:
            current_positions = self.get_current_joint_positions(trajectory.joint_names)
            current_point = JointTrajectoryPoint()
            current_point.positions = current_positions
            current_point.velocities = [0.0] * len(current_positions)
            current_point.time_from_start = self.seconds_to_duration(0.0)
            trajectory.points.append(current_point)
            time_offset = self.args.prepend_current_state_duration

        for saved_point in segment["points"]:
            point = JointTrajectoryPoint()
            point.positions = [saved_point["positions"][index] for index in indices]
            for field in ("velocities", "accelerations", "effort"):
                values = saved_point.get(field, [])
                if values:
                    setattr(point, field, [values[index] for index in indices])
            point.time_from_start = self.seconds_to_duration(
                saved_point["time_from_start"] / self.args.speed_scale + time_offset
            )
            trajectory.points.append(point)
        return trajectory

    def make_combined_action_trajectory(self):
        if not self.selected_segments:
            raise RuntimeError("No selected segments to combine")
        trajectory = JointTrajectory()
        if not self.args.zero_header_stamp:
            trajectory.header.stamp = self.get_clock().now().to_msg()
        time_offset = 0.0
        expected_names = None
        if self.args.prepend_current_state:
            source_names, indices = self.action_joint_indices(self.selected_segments[0])
            expected_names = [source_names[index] for index in indices]
            trajectory.joint_names = expected_names
            current_point = JointTrajectoryPoint()
            current_point.positions = self.get_current_joint_positions(expected_names)
            current_point.velocities = [0.0] * len(expected_names)
            current_point.time_from_start = self.seconds_to_duration(0.0)
            trajectory.points.append(current_point)
            time_offset = self.args.prepend_current_state_duration

        for segment_number, segment in enumerate(self.selected_segments):
            piece = self.make_joint_trajectory(segment, prepend_current_state=False)
            if expected_names is None:
                expected_names = list(piece.joint_names)
                trajectory.joint_names = expected_names
            elif list(piece.joint_names) != expected_names:
                raise RuntimeError("Selected segments have different action joint sets")
            for point in piece.points:
                copied = JointTrajectoryPoint()
                copied.positions = list(point.positions)
                copied.velocities = list(point.velocities)
                copied.accelerations = list(point.accelerations)
                copied.effort = list(point.effort)
                point_time = time_offset + self.duration_to_seconds(point.time_from_start)
                if trajectory.points:
                    previous_time = self.duration_to_seconds(trajectory.points[-1].time_from_start)
                    point_time = max(point_time, previous_time + 1e-6)
                copied.time_from_start = self.seconds_to_duration(point_time)
                trajectory.points.append(copied)
            time_offset = self.duration_to_seconds(trajectory.points[-1].time_from_start)
            if segment_number + 1 < len(self.selected_segments) and self.args.segment_pause > 0.0:
                hold = JointTrajectoryPoint()
                hold.positions = list(trajectory.points[-1].positions)
                hold.velocities = [0.0] * len(hold.positions)
                hold.time_from_start = self.seconds_to_duration(
                    time_offset + self.args.segment_pause
                )
                trajectory.points.append(hold)
                time_offset = self.duration_to_seconds(hold.time_from_start)
        return trajectory

    def get_current_joint_positions(self, joint_names):
        deadline = time.monotonic() + self.args.current_state_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            missing = [name for name in joint_names if name not in self.current_joint_positions]
            if not missing:
                return [self.current_joint_positions[name] for name in joint_names]
            rclpy.spin_once(self, timeout_sec=0.1)

        missing = [name for name in joint_names if name not in self.current_joint_positions]
        raise RuntimeError(
            "No current joint state for: "
            + ", ".join(missing)
            + f" on {self.args.joint_states_topic}"
        )

    def wait_for_segment(self, trajectory):
        if not self.args.wait_after_publish:
            return
        if not trajectory.points:
            return
        duration = self.duration_to_seconds(trajectory.points[-1].time_from_start)
        time.sleep(duration + self.args.goal_time_tolerance)

    def pause_between_segments(self):
        if self.args.segment_pause > 0.0:
            time.sleep(self.args.segment_pause)

    @staticmethod
    def seconds_to_duration(seconds):
        whole = int(seconds)
        frac = seconds - whole
        msg = Duration()
        msg.sec = whole
        msg.nanosec = int(frac * 1e9)
        return msg

    @staticmethod
    def duration_to_seconds(duration):
        return duration.sec + duration.nanosec * 1e-9


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(
        description="Execute a saved left-cage trajectory YAML through a configurable interface."
    )
    parser.add_argument(
        "--trajectory",
        default="output/left_cage_sequence_trajectory.yaml",
        help="Saved YAML produced by plan_left_cage_sequence.py.",
    )
    parser.add_argument(
        "--mode",
        choices=("joint_states", "topic", "action", "hardware"),
        default="joint_states",
    )
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument(
        "--segments",
        default="",
        help="Comma-separated segment indexes or ranges to execute, for example 3 or 3,6,9 or 3-6.",
    )
    parser.add_argument("--speed-scale", type=float, default=1.0)
    parser.add_argument("--segment-pause", type=float, default=0.2)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--repeat-pause", type=float, default=2.0)
    parser.add_argument("--wait-timeout", type=float, default=10.0)
    parser.add_argument("--goal-time-tolerance", type=float, default=1.0)
    parser.add_argument(
        "--zero-header-stamp",
        action="store_true",
        help="Leave JointTrajectory.header.stamp at zero so controllers execute from their current time.",
    )
    parser.add_argument(
        "--prepend-current-state",
        action="store_true",
        help="Prepend current /joint_states positions before each segment for Gazebo jump-in previews.",
    )
    parser.add_argument("--prepend-current-state-duration", type=float, default=2.0)
    parser.add_argument("--current-state-timeout", type=float, default=5.0)
    parser.add_argument("--joint-states-topic", default="/joint_states")
    parser.add_argument(
        "--trajectory-topic",
        default="/all_feed_arms_with_base_controller/joint_trajectory",
    )
    parser.add_argument(
        "--action-name",
        default="/all_feed_arms_with_base_controller/follow_joint_trajectory",
    )
    parser.add_argument(
        "--action-joints",
        default="",
        help=(
            "Comma-separated subset of joints to include in FollowJointTrajectory goals. "
            "Use this for a dedicated arm action server."
        ),
    )
    parser.add_argument(
        "--action-combine-segments",
        action="store_true",
        help=(
            "Send all selected YAML segments as one FollowJointTrajectory goal. "
            "Required when one action goal must cover home -> work -> home behavior."
        ),
    )
    parser.add_argument(
        "--csp-gains",
        default="",
        help="Write spd_kp,spd_ki,loc_kp before action, for example 5,0.01,50.",
    )
    parser.add_argument(
        "--interactive-csp-gains",
        action="store_true",
        help="Prompt for spd_kp, spd_ki, and loc_kp before executing one action.",
    )
    parser.add_argument("--csp-gain-defaults", default="6,0.02,60")
    parser.add_argument("--csp-gain-can-ids", default="2")
    parser.add_argument("--csp-gain-topic", default="/upper_arm_1/csp_gain_command")
    parser.add_argument("--csp-gain-status-topic", default="/upper_arm_1/csp_gain_status")
    parser.add_argument("--csp-gain-warmup", type=float, default=0.5)
    parser.add_argument("--csp-gain-timeout", type=float, default=3.0)
    parser.add_argument("--csp-gain-settle", type=float, default=0.2)
    parser.add_argument("--publisher-warmup", type=float, default=2.0)
    parser.add_argument("--wait-after-publish", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument(
        "--hardware-config",
        default="config/hardware_interface.yaml",
        help="YAML mapping joints to RS485/CAN command devices.",
    )
    parser.add_argument(
        "--hardware-joints",
        default="",
        help="Comma-separated joint allowlist for hardware mode.",
    )
    parser.add_argument(
        "--hardware-point-policy",
        choices=("all", "last", "segment_endpoint", "segment_endpoint_hold"),
        default="all",
        help=(
            "Use all trajectory points, only the final point, or command the segment endpoint "
            "immediately/periodically while waiting for the segment duration in hardware mode."
        ),
    )
    parser.add_argument(
        "--hardware-interpolation-rate",
        type=float,
        default=0.0,
        help="Resample hardware all-point playback to this command rate in Hz. 0 disables resampling.",
    )
    parser.add_argument(
        "--hardware-interpolation-method",
        choices=("linear", "hermite", "cubic", "quintic", "septic"),
        default="hermite",
        help=(
            "Interpolation method used when --hardware-interpolation-rate is enabled. "
            "cubic/quintic use each segment endpoint pair for smoother hardware tests."
        ),
    )
    parser.add_argument(
        "--hardware-can-setup-once",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Send CAN mode/enable/speed setup once per joint, then stream loc_ref only.",
    )
    parser.add_argument(
        "--hardware-can-status-topic",
        default="/feed_robot/hardware/can_status",
        help="USB-CAN driver status topic used for blocking PP arrival waits.",
    )
    parser.add_argument(
        "--hardware-can-preflight-timeout",
        type=float,
        default=3.0,
        help="Seconds to wait for CAN mode/limit/enable setup before starting trajectory timing.",
    )
    parser.add_argument(
        "--hardware-wait-pp-segments",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Wait for PP-mode CAN joints to reach each segment endpoint before continuing.",
    )
    parser.add_argument(
        "--hardware-pp-arrival-timeout",
        type=float,
        default=35.0,
        help="Seconds to wait for PP-mode CAN joints to reach a segment endpoint.",
    )
    parser.add_argument(
        "--hardware-pp-arrival-tolerance",
        type=float,
        default=0.035,
        help="Allowed source-space error in rad for PP-mode segment endpoint arrival.",
    )
    parser.add_argument(
        "--hardware-pp-arrival-poll",
        type=float,
        default=0.25,
        help="Seconds between PP-mode segment endpoint feedback polls.",
    )
    parser.add_argument(
        "--hardware-feedback-after-segment",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Read and log CAN joint feedback immediately after each hardware segment.",
    )
    parser.add_argument(
        "--hardware-feedback-timeout",
        type=float,
        default=0.08,
        help="Seconds the USB-CAN driver waits for each per-segment feedback read.",
    )
    parser.add_argument(
        "--hardware-feedback-wait",
        type=float,
        default=0.35,
        help="Seconds to wait after publishing per-segment feedback reads before continuing.",
    )
    args = parser.parse_args(argv)
    if args.speed_scale <= 0.0:
        parser.error("--speed-scale must be greater than 0")
    if args.repeat < 1:
        parser.error("--repeat must be at least 1")
    if args.repeat_pause < 0.0:
        parser.error("--repeat-pause must be greater than or equal to 0")
    if args.hardware_interpolation_rate < 0.0:
        parser.error("--hardware-interpolation-rate must be greater than or equal to 0")
    if args.hardware_feedback_timeout <= 0.0:
        parser.error("--hardware-feedback-timeout must be greater than 0")
    if args.hardware_feedback_wait < 0.0:
        parser.error("--hardware-feedback-wait must be greater than or equal to 0")
    if args.hardware_can_preflight_timeout <= 0.0:
        parser.error("--hardware-can-preflight-timeout must be greater than 0")
    if args.hardware_pp_arrival_timeout <= 0.0:
        parser.error("--hardware-pp-arrival-timeout must be greater than 0")
    if args.hardware_pp_arrival_tolerance <= 0.0:
        parser.error("--hardware-pp-arrival-tolerance must be greater than 0")
    if args.hardware_pp_arrival_poll <= 0.0:
        parser.error("--hardware-pp-arrival-poll must be greater than 0")
    if args.prepend_current_state_duration < 0.0:
        parser.error("--prepend-current-state-duration must be greater than or equal to 0")
    if args.current_state_timeout <= 0.0:
        parser.error("--current-state-timeout must be greater than 0")
    return args


def main(argv=None):
    rclpy.init()
    node = None
    try:
        node = SavedTrajectoryExecutor(parse_args(argv if argv is not None else sys.argv[1:]))
        node.execute()
    except Exception as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
