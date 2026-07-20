#!/usr/bin/python3

import argparse
import random
import sys
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.utilities import remove_ros_args


TARGET_CENTERS = (
    ("left_upper_box_01_target", (-0.350, 1.026, 1.39995)),
    ("left_upper_box_02_target", (0.350, 1.026, 1.39995)),
    ("left_upper_box_03_target", (0.550, 1.026, 1.39995)),
    ("left_upper_box_04_target", (1.250, 1.026, 1.39995)),
    ("left_lower_box_01_target", (-0.09713, 1.02724, 0.950)),
    ("left_lower_box_02_target", (0.80287, 1.02724, 0.950)),
)


class VirtualFeedTargetCamera(Node):
    def __init__(self, args):
        super().__init__("virtual_feed_target_camera")
        self.args = args
        self.publisher = self.create_publisher(PoseArray, args.topic, 10)
        self.timer = self.create_timer(1.0 / args.rate, self.publish_targets)
        self.get_logger().info(
            f"Publishing {len(TARGET_CENTERS)} virtual feed target centers on {args.topic}"
        )
        self.get_logger().info(
            "Pose order: " + ", ".join(name for name, _ in TARGET_CENTERS)
        )

    def publish_targets(self):
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.args.frame_id

        for _, xyz in TARGET_CENTERS:
            pose = Pose()
            pose.position.x = xyz[0] + self.noise()
            pose.position.y = xyz[1] + self.noise()
            pose.position.z = xyz[2] + self.noise()
            pose.orientation.w = 1.0
            msg.poses.append(pose)

        self.publisher.publish(msg)

    def noise(self):
        if self.args.noise <= 0.0:
            return 0.0
        return random.uniform(-self.args.noise, self.args.noise)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Publish virtual camera detections for left cage feed target centers."
    )
    parser.add_argument("--topic", default="/feed_target_centers")
    parser.add_argument("--frame-id", default="world")
    parser.add_argument("--rate", type=float, default=5.0)
    parser.add_argument(
        "--noise",
        type=float,
        default=0.0,
        help="Uniform position noise in meters added independently to x/y/z.",
    )
    return parser.parse_args(remove_ros_args(args=sys.argv[1:]))


def main():
    rclpy.init()
    node = VirtualFeedTargetCamera(parse_args())
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
