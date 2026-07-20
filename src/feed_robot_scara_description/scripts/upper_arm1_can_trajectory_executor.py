#!/usr/bin/python3
"""
ROS 2 FollowJointTrajectory server with the stable upper-arm USB-CAN loop.

MoveIt or another ROS client submits one complete trajectory goal.  This node
then owns the USB-CAN port, sets the three RS04 drives to CSP once, and streams
only interpolated position references at a fixed rate.  It deliberately does
not forward individual ROS points through a second driver node.

Without --enable-bus it accepts and validates goals as a dry-run.  The node
must be the only process using the CH340 USB-CAN serial port.
"""

import argparse
import json
from pathlib import Path
import struct
import sys
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

SCRIPT_DIR = Path(__file__).resolve().parent
SOURCE_ROOT = SCRIPT_DIR.parent if SCRIPT_DIR.name == "scripts" else SCRIPT_DIR
HARDWARE_ROOT = next(
    (path for path in (SOURCE_ROOT / "hardware", SCRIPT_DIR / "hardware") if path.exists()),
    SOURCE_ROOT / "hardware",
)
if str(HARDWARE_ROOT) not in sys.path:
    sys.path.insert(0, str(HARDWARE_ROOT))

from hardware_lock import DeviceLock  # noqa: E402
import play_upper_arm1_smooth_hardware as can_core


ARM_JOINTS = tuple(can_core.UPPER_ARM_1_CAN_JOINTS.split(","))
DEFAULT_CAN_LOCK_FILE = "/tmp/feed_robot_upper_arm1_can.lock"


def duration_seconds(duration):
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--action-name",
        default="/upper_arm_1/follow_joint_trajectory",
        help="FollowJointTrajectory action served by this dedicated three-axis executor.",
    )
    parser.add_argument(
        "--rate", type=float, default=100.0, help="Fixed CAN reference rate in Hz."
    )
    parser.add_argument(
        "--speed-scale",
        type=float,
        default=1.0,
        help="Scale applied to goal timing. 1.0 preserves MoveIt timestamps.",
    )
    parser.add_argument("--port", default="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
    parser.add_argument(
        "--lock-file",
        default=DEFAULT_CAN_LOCK_FILE,
        help="Exclusive lock shared with the upper_arm1 hardware bridge and legacy CAN tools.",
    )
    parser.add_argument("--baudrate", type=int, default=921600)
    parser.add_argument("--frame-gap", type=float, default=0.005)
    parser.add_argument("--log-every", type=int, default=300)
    parser.add_argument("--feedback-rate", type=float, default=10.0)
    parser.add_argument("--home-limit-spd", type=float, default=0.15)
    parser.add_argument("--home-settle", type=float, default=5.0)
    parser.add_argument("--home-timeout", type=float, default=75.0)
    parser.add_argument("--home-tolerance", type=float, default=0.035)
    parser.add_argument("--home-poll", type=float, default=0.5)
    parser.add_argument("--home-read-timeout", type=float, default=0.25)
    parser.add_argument("--home-read-retries", type=int, default=3)
    parser.add_argument("--home-read-retry-delay", type=float, default=0.05)
    parser.add_argument(
        "--post-goal-read-settle",
        type=float,
        default=0.5,
        help="Wait for the serial bus to settle before the optional post-goal home read.",
    )
    parser.add_argument(
        "--home-before-goal",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Return to the confirmed home before every accepted action goal.",
    )
    parser.add_argument(
        "--home-after-goal",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Return to the confirmed home after a successful action goal.",
    )
    parser.add_argument(
        "--enable-bus",
        action="store_true",
        help="Open the USB-CAN port and transmit. Omit for a safe dry-run server.",
    )
    args = parser.parse_args(remove_ros_args(args=argv))
    if args.rate <= 0.0 or args.speed_scale <= 0.0 or args.feedback_rate <= 0.0:
        parser.error("--rate, --speed-scale, and --feedback-rate must be greater than 0")
    if (
        args.frame_gap < 0.0
        or args.home_settle < 0.0
        or args.home_read_retry_delay < 0.0
        or args.post_goal_read_settle < 0.0
    ):
        parser.error("frame gap and home delays must be non-negative")
    home_values = (
        args.home_limit_spd,
        args.home_timeout,
        args.home_tolerance,
        args.home_poll,
        args.home_read_timeout,
    )
    if min(home_values) <= 0.0:
        parser.error(
            "home speed, timeout, tolerance, poll, and read timeout must be greater than 0"
        )
    if args.home_read_retries < 1:
        parser.error("--home-read-retries must be at least 1")
    return args


class UpperArm1CanTrajectoryExecutor(Node):
    def __init__(self, args):
        super().__init__("upper_arm1_can_trajectory_executor")
        self.args = args
        self.device_lock = None
        self.writer = None
        try:
            if args.enable_bus:
                self.device_lock = DeviceLock(
                    args.lock_file, "upper_arm1_can_trajectory_executor"
                )
                self.device_lock.acquire()
            self.writer = can_core.UsbCanWriter(args)
        except Exception:
            if self.device_lock is not None:
                self.device_lock.release()
            raise
        self.callback_group = ReentrantCallbackGroup()
        self._goal_lock = threading.Lock()
        self._serial_lock = threading.Lock()
        self._goal_reserved = False
        self.gain_status_pub = self.create_publisher(String, "/upper_arm_1/csp_gain_status", 10)
        self.gain_command_sub = self.create_subscription(
            String,
            "/upper_arm_1/csp_gain_command",
            self.on_gain_command,
            10,
            callback_group=self.callback_group,
        )
        self.action_server = ActionServer(
            self,
            FollowJointTrajectory,
            args.action_name,
            execute_callback=self.execute_goal,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            callback_group=self.callback_group,
        )
        mode = "BUS ENABLED" if args.enable_bus else "DRY-RUN"
        self.get_logger().info(
            f"Serving {args.action_name} at {args.rate:g} Hz ({mode}); USB-CAN is owned here."
        )

    def destroy_node(self):
        self.action_server.destroy()
        try:
            if self.writer is not None:
                self.writer.close()
        finally:
            if self.device_lock is not None:
                self.device_lock.release()
        return super().destroy_node()

    def on_goal(self, request):
        try:
            self.goal_to_segment(request)
        except RuntimeError as exc:
            self.get_logger().error(f"Reject trajectory goal: {exc}")
            return GoalResponse.REJECT
        with self._goal_lock:
            if self._goal_reserved:
                self.get_logger().warn("Reject trajectory goal: another upper-arm goal is active")
                return GoalResponse.REJECT
            self._goal_reserved = True
        return GoalResponse.ACCEPT

    @staticmethod
    def on_cancel(_goal_handle):
        return CancelResponse.ACCEPT

    def on_gain_command(self, msg):
        status = {"ok": False, "token": None, "message": ""}
        try:
            request = json.loads(msg.data)
            status["token"] = request.get("token")
            can_ids = [int(value) for value in request["can_ids"]]
            gains = {name: float(request[name]) for name in ("spd_kp", "spd_ki", "loc_kp")}
            if not can_ids or any(value < 0.0 for value in gains.values()):
                raise RuntimeError("CAN IDs and non-negative gains are required")
            with self._goal_lock:
                if self._goal_reserved:
                    raise RuntimeError("trajectory is active; gains were not changed")
            frames = []
            for can_id in can_ids:
                frames.extend(
                    (
                        can_core.parameter_frame(can_id, 0x701F, struct.pack("<f", gains["spd_kp"])),
                        can_core.parameter_frame(can_id, 0x7020, struct.pack("<f", gains["spd_ki"])),
                        can_core.parameter_frame(can_id, 0x701E, struct.pack("<f", gains["loc_kp"])),
                    )
                )
            with self._serial_lock:
                self.writer.send(frames, setup=True)
            status.update(ok=True, message="CSP gains written", can_ids=can_ids, **gains)
            self.get_logger().info("CSP gains updated for " + ", ".join(map(str, can_ids)))
        except Exception as exc:
            status["message"] = str(exc)
            self.get_logger().error(f"CSP gain command rejected: {exc}")
        response = String()
        response.data = json.dumps(status, separators=(",", ":"))
        self.gain_status_pub.publish(response)

    def goal_to_segment(self, request):
        trajectory = request.trajectory
        names = list(trajectory.joint_names)
        if len(names) != len(set(names)):
            raise RuntimeError("joint_names contains duplicates")
        missing = [name for name in ARM_JOINTS if name not in names]
        extra = [name for name in names if name not in ARM_JOINTS]
        if missing or extra:
            message = []
            if missing:
                message.append("missing " + ", ".join(missing))
            if extra:
                message.append("unexpected " + ", ".join(extra))
            raise RuntimeError(
                "dedicated action requires exactly the three upper-arm joints: "
                + "; ".join(message)
            )
        if len(trajectory.points) < 2:
            raise RuntimeError("trajectory must contain at least two points")

        points = []
        previous_time = None
        for point_index, point in enumerate(trajectory.points):
            if len(point.positions) != len(names):
                raise RuntimeError(
                    f"point {point_index} has {len(point.positions)} positions "
                    f"for {len(names)} joints"
                )
            point_time = duration_seconds(point.time_from_start)
            if point_time < 0.0:
                raise RuntimeError(f"point {point_index} has a negative time_from_start")
            if previous_time is not None and point_time <= previous_time:
                raise RuntimeError("time_from_start values must be strictly increasing")
            previous_time = point_time
            points.append({"time_from_start": point_time, "positions": list(point.positions)})

        if points[0]["time_from_start"] > 0.001:
            raise RuntimeError("the first point must start at t=0 for deterministic CAN execution")
        segment = {
            "index": "ROS action",
            "name": "FollowJointTrajectory goal",
            "joint_names": names,
            "points": points,
        }
        self.validate_segment(segment)
        return segment

    @staticmethod
    def validate_segment(segment):
        indices = {name: index for index, name in enumerate(segment["joint_names"])}
        for point_number, point in enumerate(segment["points"]):
            for motor in can_core.MOTORS:
                can_core.bounded_source_position(
                    motor,
                    point["positions"][indices[motor["joint"]]],
                    f"ROS action point {point_number}",
                )

    def setup_goal(self, segment):
        indices = {name: index for index, name in enumerate(segment["joint_names"])}
        first_positions = segment["points"][0]["positions"]
        for motor in can_core.MOTORS:
            target = can_core.raw_position(
                motor,
                first_positions[indices[motor["joint"]]],
                "ROS action initial target",
            )
            self.writer.send(can_core.setup_frames(motor, target, motor["limit_spd"]), setup=True)

    def restore_streaming_speed(self):
        """Match the proven direct player after it has completed a home move."""
        frames = [
            can_core.parameter_frame(
                motor["can_id"],
                0x7017,
                struct.pack("<f", motor["limit_spd"]),
            )
            for motor in can_core.MOTORS
        ]
        self.writer.send(frames, setup=True)

    @staticmethod
    def make_feedback(segment, positions):
        feedback = FollowJointTrajectory.Feedback()
        feedback.joint_names = list(segment["joint_names"])
        desired = JointTrajectoryPoint()
        desired.positions = list(positions)
        feedback.desired = desired
        return feedback

    def stream_goal(self, goal_handle, segment):
        duration = float(segment["points"][-1]["time_from_start"])
        source_period = self.args.speed_scale / self.args.rate
        feedback_period = 1.0 / self.args.feedback_rate
        start = time.monotonic()
        next_feedback = start
        step = 0
        while True:
            if goal_handle.is_cancel_requested:
                return False, "goal canceled; motors retain their last CSP reference"
            source_time = min(duration, step * source_period)
            deadline = start + source_time / self.args.speed_scale
            remaining = deadline - time.monotonic()
            if remaining > 0.0:
                time.sleep(remaining)
            positions = can_core.positions_at(segment, source_time)
            can_core.send_positions(self.writer, segment, positions)
            now = time.monotonic()
            if now >= next_feedback:
                goal_handle.publish_feedback(self.make_feedback(segment, positions))
                next_feedback = now + feedback_period
            if self.args.log_every > 0 and step % self.args.log_every == 0:
                self.get_logger().info(f"goal t={source_time:.3f}/{duration:.3f}s")
            if source_time >= duration:
                return True, ""
            step += 1

    def execute_goal(self, goal_handle):
        result = FollowJointTrajectory.Result()
        try:
            segment = self.goal_to_segment(goal_handle.request)
            self.get_logger().info(
                f"Accepted whole trajectory: {len(segment['points'])} points, "
                f"{segment['points'][-1]['time_from_start']:.3f}s"
            )
            if self.args.home_before_goal:
                can_core.move_to_confirmed_home(self.writer, self.args, "pre-goal home")
                # Do not disable/re-enable the drives again here.  The minimal
                # player proved that keeping the post-home CSP state and only
                # restoring limit_spd gives smooth motion.
                self.restore_streaming_speed()
            else:
                self.setup_goal(segment)
            completed, message = self.stream_goal(goal_handle, segment)
            if not completed:
                goal_handle.canceled()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                result.error_string = message
                return result
            if self.args.home_after_goal:
                if self.args.post_goal_read_settle > 0.0:
                    time.sleep(self.args.post_goal_read_settle)
                can_core.move_to_confirmed_home(self.writer, self.args, "post-goal home")
            goal_handle.succeed()
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            result.error_string = "completed by fixed-rate direct USB-CAN executor"
            return result
        except Exception as exc:
            self.get_logger().error(f"Trajectory execution failed: {exc}")
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = str(exc)
            return result
        finally:
            with self._goal_lock:
                self._goal_reserved = False


def main(argv=None):
    raw_argv = sys.argv[1:] if argv is None else argv
    rclpy.init(args=raw_argv)
    node = None
    try:
        node = UpperArm1CanTrajectoryExecutor(parse_args(raw_argv))
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
