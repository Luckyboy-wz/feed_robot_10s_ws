#!/usr/bin/python3
"""Publish one configurable PoseStamped target for Gazebo online-station tests."""

import argparse
import json
from pathlib import Path
import random
import sys

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, String


def resolve_config(path_text):
    requested = Path(path_text).expanduser()
    candidates = [requested]
    if not requested.is_absolute():
        candidates.extend(
            (
                Path.cwd() / "src" / "feed_robot_scara_description" / requested,
                Path(__file__).resolve().parents[1] / requested,
            )
        )
    return next((item for item in candidates if item.exists()), requested)


class VirtualSingleStationTarget(Node):
    def __init__(self, args):
        super().__init__("virtual_single_station_target")
        with resolve_config(args.config).open(encoding="utf-8") as stream:
            self.config = yaml.safe_load(stream)
        self.args = args
        self.publisher = self.create_publisher(PoseStamped, self.config["target_topic"], 10)
        self.valid_publisher = self.create_publisher(
            Bool, self.config["target_valid_topic"], 10
        )
        self.target_request_topic = str(self.config.get("target_request_topic", "")).strip()
        self.request_publisher = (
            self.create_publisher(String, self.target_request_topic, 10)
            if self.target_request_topic
            else None
        )
        self.timer = self.create_timer(1.0 / args.rate, self.publish_target)

    def publish_target(self):
        xyz = self.config["nominal_target_xyz_m"]
        xyz = [float(value) + self.noise() for value in xyz]
        if self.request_publisher is not None:
            stamp_ns = self.get_clock().now().nanoseconds
            request = {
                "schema": "feed_robot_single_station_target_v1",
                "request_id": f"virtual-{stamp_ns}",
                "stamp_ns": stamp_ns,
                "frame_id": self.config["target_frame"],
                "xyz_m": xyz,
                "valid": not self.args.invalid,
            }
            message = String()
            message.data = json.dumps(request, separators=(",", ":"))
            self.request_publisher.publish(message)
            return

        # Gazebo profiles that predate target_request_topic retain the legacy
        # PoseStamped + Bool compatibility path.
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = self.config["target_frame"]
        target.pose.position.x, target.pose.position.y, target.pose.position.z = xyz
        target.pose.orientation.w = 1.0
        self.publisher.publish(target)
        # The task manager deliberately invalidates the previous Bool whenever
        # a new target arrives.  Publish the matching validity after the pose.
        validity = Bool()
        validity.data = not self.args.invalid
        self.valid_publisher.publish(validity)

    def noise(self):
        return random.uniform(-self.args.noise, self.args.noise) if self.args.noise > 0.0 else 0.0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/single_station_test.yaml")
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--noise", type=float, default=0.0)
    parser.add_argument("--invalid", action="store_true")
    args = parser.parse_args(remove_ros_args(args=sys.argv[1:] if argv is None else argv))
    if args.rate <= 0.0 or args.noise < 0.0:
        parser.error("rate must be positive and noise must be non-negative")
    rclpy.init(args=sys.argv[1:] if argv is None else argv)
    node = VirtualSingleStationTarget(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
