#!/usr/bin/python3

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener


class LeftCageSequence(Node):
    def __init__(self, args):
        super().__init__("feed_left_cage_sequence")
        self.args = args
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_target_centers = {}
        self.target_sub = self.create_subscription(
            PoseArray,
            self.args.target_topic,
            self._on_target_centers,
            10,
        )
        self.joint_pub = self.create_publisher(
            JointState,
            "/joint_states",
            QoSProfile(depth=10),
        )
        self.state = self.home_state()

    def _on_target_centers(self, msg):
        target_names = self.target_names()
        if len(msg.poses) < len(target_names):
            self.get_logger().warn(
                f"Ignoring {self.args.target_topic}: expected {len(target_names)} poses, "
                f"got {len(msg.poses)}"
            )
            return
        self.latest_target_centers = {
            name: (
                msg.poses[index].position.x,
                msg.poses[index].position.y,
                msg.poses[index].position.z,
            )
            for index, name in enumerate(target_names)
        }

    @staticmethod
    def home_state():
        return {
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

    def publish_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.state.keys())
        msg.position = [self.state[name] for name in msg.name]
        self.joint_pub.publish(msg)

    def hold(self, seconds):
        end_time = time.time() + seconds
        sleep_s = 1.0 / self.args.rate
        while rclpy.ok() and time.time() < end_time:
            self.publish_state()
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(sleep_s)

    def move_to(self, target_state, duration):
        start_state = dict(self.state)
        steps = max(1, int(duration * self.args.rate))
        sleep_s = 1.0 / self.args.rate
        for step in range(1, steps + 1):
            ratio = step / steps
            smooth = ratio * ratio * (3.0 - 2.0 * ratio)
            for name, target in target_state.items():
                start = start_state.get(name, 0.0)
                self.state[name] = start + (target - start) * smooth
            self.publish_state()
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(sleep_s)

    def get_target_position(self, target_frame):
        if self.args.target_source in ("topic", "auto") and target_frame in self.latest_target_centers:
            return self.latest_target_centers[target_frame]

        if self.args.target_source in ("topic", "auto") and not self.latest_target_centers:
            deadline = time.time() + self.args.target_wait_timeout
            while rclpy.ok() and time.time() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
                if target_frame in self.latest_target_centers:
                    return self.latest_target_centers[target_frame]
            if self.args.target_source == "topic":
                raise RuntimeError(f"No target centers received on {self.args.target_topic}")
            self.get_logger().info(
                f"No target centers on {self.args.target_topic}; falling back to URDF target TF frames"
            )

        deadline = time.time() + self.args.wait_timeout
        while rclpy.ok() and time.time() < deadline:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.args.frame_id,
                    target_frame,
                    rclpy.time.Time(),
                )
                p = transform.transform.translation
                return p.x, p.y, p.z
            except TransformException:
                rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f"TF {self.args.frame_id} -> {target_frame} is not available")

    @staticmethod
    def target_names():
        return (
            "left_upper_box_01_target",
            "left_upper_box_02_target",
            "left_upper_box_03_target",
            "left_upper_box_04_target",
            "left_lower_box_01_target",
            "left_lower_box_02_target",
        )

    def feed_pose_target(self, target):
        x, y, z = target
        return x, y, z + self.args.outlet_clearance

    def solve_arm(self, arm_index, base_x, target):
        target_x, target_y, target_z = target
        if arm_index == 1:
            prefix = "upper_arm_1_"
            mount_x = 0.140
        else:
            prefix = "upper_arm_2_"
            mount_x = -0.140

        mount_y = 0.290
        mount_z = 1.409
        joint1_y_from_mount = 0.063 + 0.077
        outlet_forward = 0.131
        l1 = 0.344
        l2 = 0.344

        local_x = target_x - (base_x + mount_x)
        local_y = target_y - (mount_y + joint1_y_from_mount) - outlet_forward
        local_z = target_z - mount_z

        z_joint = max(0.0, min(0.4, local_z + 0.0496))
        r2 = local_x * local_x + local_y * local_y
        cos_q2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
        if cos_q2 < -1.0 or cos_q2 > 1.0:
            raise RuntimeError(
                f"Target unreachable by arm {arm_index}: "
                f"local_x={local_x:.3f}, local_y={local_y:.3f}, reach={math.sqrt(r2):.3f}"
            )

        candidates = []
        for q2 in (math.acos(cos_q2), -math.acos(cos_q2)):
            alpha = math.atan2(local_y, local_x)
            q1 = alpha - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2)) - math.pi / 2.0
            q1 = self.normalize_angle(q1)
            q2 = self.normalize_angle(q2)
            if -1.5708 <= q1 <= 1.5708 and -3.1416 <= q2 <= 3.1416:
                joint2_x = -l1 * math.sin(q1)
                outward_score = joint2_x if arm_index == 1 else -joint2_x
                candidates.append((-outward_score, abs(q1) + abs(q2), q1, q2))

        if not candidates:
            raise RuntimeError(f"No joint solution within limits for arm {arm_index}")

        _, _, q1, q2 = min(candidates)
        q3 = self.solve_end_effector_joint(q1, q2, f"arm {arm_index}", negative_only=(arm_index == 1))
        return {
            f"{prefix}z_joint": z_joint,
            f"{prefix}joint1": q1,
            f"{prefix}joint2": q2,
            f"{prefix}end_effector_joint": q3,
        }

    def solve_lower_arm(self, base_x, target):
        target_x, target_y, target_z = target
        prefix = "lower_arm_"

        mount_x = 0.0
        mount_y = 0.325
        mount_z = 1.019
        joint1_y_from_mount = 0.041 + 0.077
        outlet_z_from_mount_at_z0 = -0.158 + 0.046 + 0.0715 + 0.0714 - 0.079
        outlet_forward = 0.131
        l1 = 0.344
        l2 = 0.344

        local_x = target_x - (base_x + mount_x)
        local_y = target_y - (mount_y + joint1_y_from_mount) - outlet_forward
        local_z = target_z - mount_z

        if self.args.lower_z_height is None:
            requested_z_joint = local_z - outlet_z_from_mount_at_z0
        else:
            requested_z_joint = self.args.lower_z_height
        z_joint = max(0.0, min(0.316, requested_z_joint))
        if abs(z_joint - requested_z_joint) > 1e-6:
            self.get_logger().warn(
                "Lower arm Z request %.4f is outside limits [0.0000, 0.3160]; "
                "using %.4f instead." % (requested_z_joint, z_joint)
            )

        r2 = local_x * local_x + local_y * local_y
        cos_q2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
        if cos_q2 < -1.0 or cos_q2 > 1.0:
            raise RuntimeError(
                "Target unreachable by lower arm: "
                f"local_x={local_x:.3f}, local_y={local_y:.3f}, reach={math.sqrt(r2):.3f}"
            )

        candidates = []
        for q2 in (math.acos(cos_q2), -math.acos(cos_q2)):
            alpha = math.atan2(local_y, local_x)
            q1 = alpha - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2)) - math.pi / 2.0
            q1 = self.normalize_angle(q1)
            q2 = self.normalize_angle(q2)
            if -1.5708 <= q1 <= 1.5708 and -3.1416 <= q2 <= 3.1416:
                candidates.append((abs(q1) + abs(q2), q1, q2))

        if not candidates:
            raise RuntimeError(
                "No joint solution within limits for lower arm: "
                f"local_x={local_x:.3f}, local_y={local_y:.3f}"
            )

        _, q1, q2 = min(candidates)
        q3 = self.solve_end_effector_joint(q1, q2, "lower arm", negative_only=False)
        return {
            f"{prefix}z_joint": z_joint,
            f"{prefix}joint1": q1,
            f"{prefix}joint2": q2,
            f"{prefix}end_effector_joint": q3,
        }

    def solve_end_effector_joint(self, q1, q2, label, negative_only=False):
        q3 = self.normalize_angle(-(q1 + q2))
        if negative_only and q3 > 0.0:
            q3 -= math.pi
        if negative_only:
            valid = -math.pi <= q3 <= 0.0
            limit_text = "[-pi, 0]"
        else:
            valid = -1.5708 <= q3 <= 1.5708
            limit_text = "[-pi/2, pi/2]"
        if not valid:
            raise RuntimeError(
                f"{label} end effector cannot stay within {limit_text}: q3={q3:.4f}"
            )
        return q3

    @staticmethod
    def normalize_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def retracted_state_at_base(self, base_x, z_state=None):
        target = self.home_state()
        target["base_linear_joint"] = base_x
        if z_state:
            target.update(z_state)
        return target

    def feed_station(self, station_name, arm1_target_frame, arm2_target_frame, lower_target_frame, z_state):
        arm1_target = self.feed_pose_target(self.get_target_position(arm1_target_frame))
        arm2_target = self.feed_pose_target(self.get_target_position(arm2_target_frame))
        lower_target = self.feed_pose_target(self.get_target_position(lower_target_frame))
        base_x = (arm1_target[0] + arm2_target[0]) / 2.0

        self.get_logger().info(
            f"{station_name}: move base to x={base_x:.3f}, upper targets "
            f"{arm1_target_frame}/{arm2_target_frame}, lower target {lower_target_frame}"
        )
        self.move_to(self.retracted_state_at_base(base_x, z_state), self.args.base_move_time)
        self.hold(self.args.stop_time)

        feed_state = {"base_linear_joint": base_x}
        feed_state.update(self.solve_arm(1, base_x, arm1_target))
        feed_state.update(self.solve_arm(2, base_x, arm2_target))
        feed_state.update(self.solve_lower_arm(base_x, lower_target))
        feed_state.update(z_state)

        self.get_logger().info(
            f"{station_name}: upper arm1 feeds {arm1_target_frame}, "
            f"upper arm2 feeds {arm2_target_frame}, lower arm feeds {lower_target_frame}"
        )
        self.move_to(feed_state, self.args.arm_move_time)
        self.get_logger().info(f"{station_name}: feeding ...")
        self.hold(self.args.feed_time)

        self.get_logger().info(f"{station_name}: retract all arms while keeping Z height")
        self.move_to(self.retracted_state_at_base(base_x, z_state), self.args.arm_move_time)
        self.hold(self.args.stop_time)

    def compute_feed_z_state(self):
        arm1_target = self.feed_pose_target(self.get_target_position("left_upper_box_02_target"))
        arm2_target = self.feed_pose_target(self.get_target_position("left_upper_box_01_target"))
        lower_target = self.feed_pose_target(self.get_target_position("left_lower_box_01_target"))
        base_x = (arm1_target[0] + arm2_target[0]) / 2.0

        arm1_solution = self.solve_arm(1, base_x, arm1_target)
        arm2_solution = self.solve_arm(2, base_x, arm2_target)
        lower_solution = self.solve_lower_arm(base_x, lower_target)
        z_state = {
            "upper_arm_1_z_joint": arm1_solution["upper_arm_1_z_joint"],
            "upper_arm_2_z_joint": arm2_solution["upper_arm_2_z_joint"],
            "lower_arm_z_joint": lower_solution["lower_arm_z_joint"],
        }
        self.get_logger().info(
            "Feed Z heights: "
            + ", ".join(f"{name}={value:.4f}" for name, value in z_state.items())
        )
        return z_state

    def run(self):
        self.get_logger().info("Publishing initial home state")
        self.hold(1.0)

        z_state = self.compute_feed_z_state()
        self.get_logger().info("Raise all Z axes to feed heights once")
        self.move_to({**self.state, **z_state}, self.args.z_move_time)
        self.hold(self.args.stop_time)

        self.feed_station(
            "Station 1",
            "left_upper_box_02_target",
            "left_upper_box_01_target",
            "left_lower_box_01_target",
            z_state,
        )
        self.feed_station(
            "Station 2",
            "left_upper_box_04_target",
            "left_upper_box_03_target",
            "left_lower_box_02_target",
            z_state,
        )

        self.get_logger().info("Lower all Z axes after all feeding stations")
        self.move_to(self.retracted_state_at_base(self.state["base_linear_joint"]), self.args.z_move_time)
        self.hold(self.args.stop_time)

        if self.args.return_home:
            self.get_logger().info("Return to home")
            self.move_to(self.home_state(), self.args.base_move_time)
            self.hold(self.args.stop_time)

        self.get_logger().info("Left cage feeding sequence finished")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Preview execute the left cage upper-row feeding sequence."
    )
    parser.add_argument("--frame-id", default="world")
    parser.add_argument("--target-source", choices=("auto", "tf", "topic"), default="auto")
    parser.add_argument("--target-topic", default="/feed_target_centers")
    parser.add_argument("--target-wait-timeout", type=float, default=1.0)
    parser.add_argument("--rate", type=float, default=30.0)
    parser.add_argument("--wait-timeout", type=float, default=10.0)
    parser.add_argument("--base-move-time", type=float, default=2.0)
    parser.add_argument("--z-move-time", type=float, default=0.8)
    parser.add_argument("--arm-move-time", type=float, default=1.5)
    parser.add_argument("--outlet-clearance", type=float, default=0.05)
    parser.add_argument("--lower-z-height", type=float, default=None)
    parser.add_argument("--feed-time", type=float, default=0.8)
    parser.add_argument("--stop-time", type=float, default=0.2)
    parser.add_argument("--return-home", action="store_true")
    return parser.parse_args(remove_ros_args(args=sys.argv[1:]))


def main():
    rclpy.init()
    node = LeftCageSequence(parse_args())
    try:
        node.run()
    except Exception as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
