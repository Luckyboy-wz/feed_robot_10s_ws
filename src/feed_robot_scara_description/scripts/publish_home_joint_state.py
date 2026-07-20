#!/usr/bin/python3

import argparse
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


HOME_STATE = {
    "base_linear_joint": 0.0,
    "upper_arm_1_z_joint": 0.0,
    "upper_arm_1_joint1": -1.5708,
    "upper_arm_1_joint2": 3.1416,
    "upper_arm_1_end_effector_joint": -1.5708,
    "upper_arm_2_z_joint": 0.0,
    "upper_arm_2_joint1": 1.5708,
    "upper_arm_2_joint2": -3.1416,
    "upper_arm_2_end_effector_joint": 1.5708,
    "lower_arm_z_joint": 0.0,
    "lower_arm_joint1": -1.5708,
    "lower_arm_joint2": 3.1416,
    "lower_arm_end_effector_joint": -1.5708,
}


class HomeJointStatePublisher(Node):
    def __init__(self, duration, rate):
        super().__init__("feed_robot_home_joint_state_publisher")
        self.duration = duration
        self.rate = rate
        self.external_motion_seen = False
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.joint_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self.on_joint_state,
            10,
        )

    def on_joint_state(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in HOME_STATE and abs(position - HOME_STATE[name]) > 1.0e-4:
                self.external_motion_seen = True
                return

    def make_msg(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(HOME_STATE.keys())
        msg.position = [HOME_STATE[name] for name in msg.name]
        return msg

    def run(self):
        deadline = time.time() + self.duration
        sleep_s = 1.0 / self.rate
        while rclpy.ok() and time.time() < deadline and not self.external_motion_seen:
            self.joint_pub.publish(self.make_msg())
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(sleep_s)


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=300.0)
    parser.add_argument("--rate", type=float, default=30.0)
    args, _ = parser.parse_known_args()
    return args


def main():
    args = parse_args()
    rclpy.init()
    node = HomeJointStatePublisher(args.duration, args.rate)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
