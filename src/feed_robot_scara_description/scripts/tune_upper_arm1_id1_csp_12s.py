#!/usr/bin/python3
"""Interactively tune ID1 CSP gains using only the guarded ID1-only stroke.

Each requested cycle is: safe-stop preflight -> verified home -> write the
three ID1 gain registers -> 5 s outward / 2 s hold / 5 s return -> disarm.
ID2 and ID3 receive their fixed host-home positions throughout the diagnostic.
This program never writes encoder zeroes and never changes ID2/ID3 gains.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
import uuid

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint


CAN_ID = 1
JOINTS = (
    "upper_arm_1_joint1",
    "upper_arm_1_joint2",
    "upper_arm_1_end_effector_joint",
)
HOME = (-math.pi / 2.0, math.pi, -math.pi / 2.0)
ID1_OUTWARD_DELTA_RAD = 0.41111
GAIN_ORDER = ("spd_kp", "spd_ki", "loc_kp")
GAIN_LIMITS = {
    "spd_kp": (1.0, 100.0),
    "spd_ki": (0.0, 1.0),
    "loc_kp": (1.0, 200.0),
}
# Verified ID1 baseline.  Pressing Enter keeps the preceding value.
DEFAULT_GAINS = {"spd_kp": 6.0, "spd_ki": 0.02, "loc_kp": 80.0}


def quintic_progress(value: float) -> float:
    value = max(0.0, min(1.0, value))
    return value * value * value * (10.0 - 15.0 * value + 6.0 * value * value)


def build_trajectory(rate_hz: float) -> list[JointTrajectoryPoint]:
    points = []
    for index in range(int(round(12.0 * rate_hz)) + 1):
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


def validate_gains(gains):
    if set(gains) != set(GAIN_ORDER):
        raise ValueError("gains must contain spd_kp, spd_ki and loc_kp")
    result = {name: float(gains[name]) for name in GAIN_ORDER}
    for name, value in result.items():
        lower, upper = GAIN_LIMITS[name]
        if value < lower or value > upper:
            raise ValueError(f"{name} must be in [{lower:g}, {upper:g}]")
    return result


def prompt_gains(current):
    print("\n输入本轮 ID1 CSP 参数；回车沿用上轮值，q 退出。")
    updated = dict(current)
    for name in GAIN_ORDER:
        lower, upper = GAIN_LIMITS[name]
        while True:
            text = input(f"{name} [{updated[name]:g}] ({lower:g}..{upper:g}, q=退出): ").strip()
            if text.lower() in ("q", "quit", "exit"):
                return None
            if not text:
                break
            try:
                candidate = float(text)
                if not lower <= candidate <= upper:
                    raise ValueError
                updated[name] = candidate
                break
            except ValueError:
                print("输入超出安全范围或不是数字，请重试。")
    return validate_gains(updated)


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spd-kp", type=float, default=DEFAULT_GAINS["spd_kp"])
    parser.add_argument("--spd-ki", type=float, default=DEFAULT_GAINS["spd_ki"])
    parser.add_argument("--loc-kp", type=float, default=DEFAULT_GAINS["loc_kp"])
    parser.add_argument("--rate-hz", type=float, default=100.0)
    parser.add_argument("--result-timeout-s", type=float, default=25.0)
    parser.add_argument("--once", action="store_true", help="Run one entered cycle then exit.")
    parser.add_argument(
        "--write-only",
        action="store_true",
        help="Write the supplied ID1 gains and wait for acknowledgement; do not home or move.",
    )
    args = parser.parse_args(remove_ros_args(args=argv))
    if not 20.0 <= args.rate_hz <= 100.0:
        parser.error("--rate-hz must be within 20..100")
    if args.result_timeout_s <= 12.0:
        parser.error("--result-timeout-s must exceed the 12-second trajectory")
    validate_gains({"spd_kp": args.spd_kp, "spd_ki": args.spd_ki, "loc_kp": args.loc_kp})
    return args


class Id1CspTuner(Node):
    def __init__(self):
        super().__init__("upper_arm1_id1_csp_12s_tuner")
        self.gain_results = {}
        self.gain_pub = self.create_publisher(
            String, "/feed_robot/upper_arm1/csp_gain_command", 10
        )
        self.create_subscription(
            String, "/feed_robot/upper_arm1/csp_gain_result", self._on_gain_result, 10
        )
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

    def _on_gain_result(self, message):
        try:
            payload = json.loads(message.data)
            self.gain_results[str(payload.get("request_id", ""))] = payload
        except (TypeError, ValueError, json.JSONDecodeError):
            pass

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

    def write_gains(self, gains, cycle):
        request_id = f"id1-gain-{cycle}-{uuid.uuid4().hex}"
        self.gain_results.pop(request_id, None)
        message = String()
        message.data = json.dumps(
            {"request_id": request_id, "can_id": CAN_ID, "gains": gains},
            separators=(",", ":"),
        )
        discovery_deadline = time.monotonic() + 0.30
        while time.monotonic() < discovery_deadline:
            if self.gain_pub.get_subscription_count():
                break
            rclpy.spin_once(self, timeout_sec=0.02)
        self.gain_pub.publish(message)
        deadline = time.monotonic() + 3.0
        retried = False
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            result = self.gain_results.get(request_id)
            if result is not None:
                if not result.get("success", False):
                    raise RuntimeError(f"gain write rejected: {result.get('message', result)}")
                print("ID1 gains applied:", json.dumps(result["gains"], ensure_ascii=False))
                return
            if not retried and time.monotonic() + 1.5 < deadline:
                self.gain_pub.publish(message)
                retried = True
        raise RuntimeError("no CSP-gain acknowledgement from hardware bridge")

    def run_cycle(self, gains, rate_hz, timeout_s, cycle):
        try:
            self.call_trigger(self.preflight_client, "safe_stop_preflight")
            self.call_trigger(self.home_client, "home")
            self.write_gains(gains, cycle)
            self.set_motion(True)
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
            print("本轮完成：ID1 已回零；ID2/ID3 始终保持回零位。")
        finally:
            try:
                self.set_motion(False)
            except Exception:
                pass


def main(argv=None):
    raw = sys.argv[1:] if argv is None else argv
    args = parse_args(raw)
    gains = validate_gains({"spd_kp": args.spd_kp, "spd_ki": args.spd_ki, "loc_kp": args.loc_kp})
    rclpy.init(args=raw)
    node = Id1CspTuner()
    try:
        if args.write_only:
            node.write_gains(gains, "write-only")
            print("ID1 参数写入完成；未发送回零、使能或位置运动命令。")
            return 0
        print("ID1 CSP 三参数调参器：仅 ID1 执行 5 s 伸出 + 2 s 停留 + 5 s 撤回。")
        print("ID2、ID3 不写参数且始终保持回零目标；q 在下一轮输入前退出。")
        cycle = 1
        while True:
            next_gains = prompt_gains(gains)
            if next_gains is None:
                print("已退出，未发送新的运动命令。")
                return 0
            gains = next_gains
            print(f"\n第 {cycle} 轮：{json.dumps(gains, ensure_ascii=False)}")
            try:
                node.run_cycle(gains, args.rate_hz, args.result_timeout_s, cycle)
            except RuntimeError as exc:
                print(f"本轮失败：{exc}")
            if args.once:
                return 0
            cycle += 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
