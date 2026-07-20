#!/usr/bin/python3

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.utilities import remove_ros_args


TARGET_NAMES = (
    "left_upper_box_01_target",
    "left_upper_box_02_target",
    "left_upper_box_03_target",
    "left_upper_box_04_target",
    "left_lower_box_01_target",
    "left_lower_box_02_target",
)


class FeedTargetCenterValidator(Node):
    def __init__(self, args):
        super().__init__("validate_feed_target_centers")
        self.args = args
        self.latest_msg = None
        self.latest_errors = []
        self.latest_warnings = []
        self.subscription = self.create_subscription(
            PoseArray,
            args.topic,
            self._on_targets,
            10,
        )

    def _on_targets(self, msg):
        self.latest_msg = msg
        self.latest_errors, self.latest_warnings = self.validate(msg)
        if self.latest_errors:
            self.get_logger().error("; ".join(self.latest_errors))
        else:
            text = "Feed target centers are valid"
            if self.latest_warnings:
                text += "; warnings: " + "; ".join(self.latest_warnings)
            self.get_logger().info(text)

    def validate(self, msg):
        errors = []
        warnings = []

        if msg.header.frame_id != self.args.frame_id:
            errors.append(
                f"frame_id must be {self.args.frame_id!r}, got {msg.header.frame_id!r}"
            )

        if len(msg.poses) != len(TARGET_NAMES):
            errors.append(f"expected {len(TARGET_NAMES)} poses, got {len(msg.poses)}")

        age = self.message_age(msg)
        if age is not None and age > self.args.max_age:
            errors.append(f"message is stale: age={age:.3f}s, max={self.args.max_age:.3f}s")

        for index, pose in enumerate(msg.poses[: len(TARGET_NAMES)]):
            name = TARGET_NAMES[index]
            x = pose.position.x
            y = pose.position.y
            z = pose.position.z
            if not all(math.isfinite(value) for value in (x, y, z)):
                errors.append(f"{name} has non-finite coordinate")
                continue
            if not self.args.x_min <= x <= self.args.x_max:
                errors.append(f"{name}.x={x:.5f} outside [{self.args.x_min}, {self.args.x_max}]")
            if not self.args.y_min <= y <= self.args.y_max:
                errors.append(f"{name}.y={y:.5f} outside [{self.args.y_min}, {self.args.y_max}]")
            if not self.args.z_min <= z <= self.args.z_max:
                errors.append(f"{name}.z={z:.5f} outside [{self.args.z_min}, {self.args.z_max}]")

        if len(msg.poses) >= len(TARGET_NAMES):
            upper = msg.poses[:4]
            lower = msg.poses[4:6]
            self.check_x_order("upper layer", upper, errors)
            self.check_x_order("lower layer", lower, errors)

            upper_z = sum(p.position.z for p in upper) / len(upper)
            lower_z = sum(p.position.z for p in lower) / len(lower)
            if upper_z - lower_z < self.args.min_layer_gap:
                errors.append(
                    "upper/lower layer Z gap too small: "
                    f"{upper_z - lower_z:.5f}m, min={self.args.min_layer_gap:.5f}m"
                )

            y_values = [p.position.y for p in msg.poses[: len(TARGET_NAMES)]]
            if max(y_values) - min(y_values) > self.args.max_y_spread:
                warnings.append(
                    f"Y spread is large: {max(y_values) - min(y_values):.5f}m"
                )

        return errors, warnings

    def message_age(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            return None
        now = self.get_clock().now().nanoseconds * 1e-9
        return max(0.0, now - stamp)

    @staticmethod
    def check_x_order(label, poses, errors):
        xs = [pose.position.x for pose in poses]
        for left, right in zip(xs, xs[1:]):
            if left >= right:
                errors.append(f"{label} target X positions must increase left to right")
                return

    def wait_for_valid_message(self):
        deadline = time.time() + self.args.wait_timeout
        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_msg is not None:
                return not self.latest_errors
        self.get_logger().error(f"No PoseArray received on {self.args.topic}")
        return False


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(
        description="Validate camera-published feed target center coordinates."
    )
    parser.add_argument("--topic", default="/feed_target_centers")
    parser.add_argument("--frame-id", default="world")
    parser.add_argument("--once", action="store_true")
    parser.add_argument("--wait-timeout", type=float, default=5.0)
    parser.add_argument("--max-age", type=float, default=1.0)
    parser.add_argument("--x-min", type=float, default=-0.60)
    parser.add_argument("--x-max", type=float, default=1.50)
    parser.add_argument("--y-min", type=float, default=0.80)
    parser.add_argument("--y-max", type=float, default=1.25)
    parser.add_argument("--z-min", type=float, default=0.80)
    parser.add_argument("--z-max", type=float, default=1.55)
    parser.add_argument("--min-layer-gap", type=float, default=0.20)
    parser.add_argument("--max-y-spread", type=float, default=0.08)
    return parser.parse_args(argv)


def main(argv=None):
    rclpy.init()
    node = FeedTargetCenterValidator(parse_args(argv if argv is not None else sys.argv[1:]))
    try:
        if node.args.once:
            return 0 if node.wait_for_valid_message() else 1
        rclpy.spin(node)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
