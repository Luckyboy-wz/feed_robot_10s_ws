#!/usr/bin/python3
"""Run a guarded 12-second diagnostic stroke in which only upper-arm ID1 moves.

The diagnostic trajectory holds ID2 and ID3 at their verified host-home
positions.  ID1 follows the same displacement used by the verified 12-second
feed profile: 5 s outward, 2 s hold, 5 s return.  This tool never writes
servo gains or encoder zero offsets.
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint


JOINTS = (
    "upper_arm_1_joint1",
    "upper_arm_1_joint2",
    "upper_arm_1_end_effector_joint",
)
HOME = (-math.pi / 2.0, math.pi, -math.pi / 2.0)
# Verified 12-second feed-plan endpoint: ID1 -1.57075 -> -1.15964 rad.
ID1_OUTWARD_DELTA_RAD = 0.41111


def quintic_progress(value: float) -> float:
    """Rest-to-rest S curve with zero velocity and acceleration at endpoints."""
    value = max(0.0, min(1.0, value))
    return value * value * value * (10.0 - 15.0 * value + 6.0 * value * value)


def build_trajectory(rate_hz: float) -> list[JointTrajectoryPoint]:
    count = int(round(12.0 * rate_hz))
    points = []
    for index in range(count + 1):
        elapsed = index / rate_hz
        if elapsed <= 5.0:
            id1 = HOME[0] + ID1_OUTWARD_DELTA_RAD * quintic_progress(elapsed / 5.0)
        elif elapsed <= 7.0:
            id1 = HOME[0] + ID1_OUTWARD_DELTA_RAD
        else:
            id1 = HOME[0] + ID1_OUTWARD_DELTA_RAD * (
                1.0 - quintic_progress((elapsed - 7.0) / 5.0)
            )
        point = JointTrajectoryPoint()
        point.positions = [id1, HOME[1], HOME[2]]
        point.time_from_start = Duration(seconds=elapsed).to_msg()
        points.append(point)
    return points


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="Permit physical home and motion.")
    parser.add_argument("--rate-hz", type=float, default=100.0)
    parser.add_argument("--result-timeout-s", type=float, default=25.0)
    args = parser.parse_args(remove_ros_args(args=argv))
    if args.rate_hz < 20.0 or args.rate_hz > 100.0:
        parser.error("--rate-hz must be within 20..100")
    if args.result_timeout_s <= 12.0:
        parser.error("--result-timeout-s must exceed the 12-second trajectory")
    return args


class Id1OnlyDiagnostic(Node):
    def __init__(self):
        super().__init__("upper_arm1_id1_only_12s_diagnostic")
        self.preflight_client = self.create_client(
            Trigger, "/feed_robot/upper_arm1/safe_stop_preflight"
        )
        self.home_client = self.create_client(Trigger, "/feed_robot/upper_arm1/home")
        self.motion_client = self.create_client(
            SetBool, "/feed_robot/upper_arm1/set_motion_enabled"
        )
        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/upper_arm1_hardware_controller/follow_joint_trajectory",
        )

    def wait_future(self, future, label, timeout_s):
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            raise RuntimeError(f"timeout waiting for {label}")
        result = future.result()
        if result is None:
            raise RuntimeError(f"{label} returned no response")
        return result

    def call_trigger(self, client, label):
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f"{label} service unavailable")
        response = self.wait_future(client.call_async(Trigger.Request()), label, 90.0)
        if not response.success:
            raise RuntimeError(f"{label} rejected: {response.message}")
        print(f"{label}: {response.message}")

    def set_motion(self, enabled):
        if not self.motion_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("set_motion_enabled service unavailable")
        request = SetBool.Request()
        request.data = bool(enabled)
        response = self.wait_future(
            self.motion_client.call_async(request), "set_motion_enabled", 5.0
        )
        if enabled and not response.success:
            raise RuntimeError(f"motion gate rejected: {response.message}")

    def execute(self, rate_hz, timeout_s):
        self.call_trigger(self.preflight_client, "safe_stop_preflight")
        self.call_trigger(self.home_client, "home")
        self.set_motion(True)
        try:
            if not self.action_client.wait_for_server(timeout_sec=3.0):
                raise RuntimeError("trajectory action server unavailable")
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(JOINTS)
            goal.trajectory.points = build_trajectory(rate_hz)
            print(
                f"ID1-only diagnostic: {len(goal.trajectory.points)} points, "
                f"ID1 delta={ID1_OUTWARD_DELTA_RAD:.5f} rad; ID2/ID3 fixed at home"
            )
            goal_handle = self.wait_future(
                self.action_client.send_goal_async(goal), "trajectory goal", 5.0
            )
            if not goal_handle.accepted:
                raise RuntimeError("trajectory goal rejected")
            result = self.wait_future(goal_handle.get_result_async(), "trajectory result", timeout_s)
            if result.status != 4:  # GoalStatus.STATUS_SUCCEEDED
                raise RuntimeError(
                    f"ID1-only diagnostic failed: status={result.status} "
                    f"error_code={result.result.error_code} "
                    f"error_string={result.result.error_string}"
                )
            print("ID1-only diagnostic completed: ID1 returned to home; ID2/ID3 remained fixed.")
        finally:
            try:
                self.set_motion(False)
            except Exception:
                pass


def main(argv=None):
    raw = sys.argv[1:] if argv is None else argv
    args = parse_args(raw)
    points = build_trajectory(args.rate_hz)
    if not args.execute:
        print(
            f"dry run: {len(points)} points; ID1 range "
            f"{HOME[0]:.5f}..{HOME[0] + ID1_OUTWARD_DELTA_RAD:.5f} rad; "
            "use --execute only after confirming the mechanism is safe"
        )
        return 0
    rclpy.init(args=raw)
    node = Id1OnlyDiagnostic()
    try:
        node.execute(args.rate_hz, args.result_timeout_s)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
