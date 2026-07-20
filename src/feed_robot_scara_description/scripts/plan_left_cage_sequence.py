#!/usr/bin/python3

import argparse
import math
from pathlib import Path
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseArray
from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetMotionPlan
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener


ERROR_NAMES = {
    MoveItErrorCodes.SUCCESS: "SUCCESS",
    MoveItErrorCodes.PLANNING_FAILED: "PLANNING_FAILED",
    MoveItErrorCodes.INVALID_MOTION_PLAN: "INVALID_MOTION_PLAN",
    MoveItErrorCodes.TIMED_OUT: "TIMED_OUT",
    MoveItErrorCodes.START_STATE_IN_COLLISION: "START_STATE_IN_COLLISION",
    MoveItErrorCodes.START_STATE_INVALID: "START_STATE_INVALID",
    MoveItErrorCodes.GOAL_IN_COLLISION: "GOAL_IN_COLLISION",
    MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED: "GOAL_CONSTRAINTS_VIOLATED",
    MoveItErrorCodes.INVALID_GROUP_NAME: "INVALID_GROUP_NAME",
    MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS: "INVALID_GOAL_CONSTRAINTS",
}


class LeftCageSequencePlanner(Node):
    def __init__(self, args):
        super().__init__("plan_left_cage_sequence")
        self.args = args
        self.state = self.home_state()
        self.latest_joint_state = None
        self.latest_target_msg = None
        self.latest_target_centers = {}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joint_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._on_joint_state,
            10,
        )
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
        self.display_pub = self.create_publisher(
            DisplayTrajectory,
            "/display_planned_path",
            10,
        )
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")

    def _on_joint_state(self, msg):
        self.latest_joint_state = msg
        if self.args.use_current_start:
            for name, position in zip(msg.name, msg.position):
                if name in self.state:
                    self.state[name] = position

    def _on_target_centers(self, msg):
        target_names = self.target_names()
        self.latest_target_msg = msg
        self.latest_target_centers = {
            name: (
                msg.poses[index].position.x,
                msg.poses[index].position.y,
                msg.poses[index].position.z,
            )
            for index, name in enumerate(target_names[: len(msg.poses)])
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

    def make_joint_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.state.keys())
        msg.position = [self.state[name] for name in msg.name]
        return msg

    def publish_current_state(self, duration):
        end_time = time.time() + duration
        sleep_s = 1.0 / self.args.rate
        while rclpy.ok() and time.time() < end_time:
            self.joint_pub.publish(self.make_joint_state())
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(sleep_s)

    def wait_for_ready(self):
        self.get_logger().info("Waiting for /plan_kinematic_path ...")
        if not self.plan_client.wait_for_service(timeout_sec=self.args.wait_timeout):
            raise RuntimeError("MoveIt service /plan_kinematic_path is not available")

        self.publish_current_state(self.args.initial_state_time)
        deadline = time.time() + self.args.wait_timeout
        while rclpy.ok() and self.latest_joint_state is None and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.latest_joint_state is None:
            self.latest_joint_state = self.make_joint_state()
            self.get_logger().warn("No /joint_states received; using internal home state")

        if self.args.target_source in ("topic", "auto"):
            self.wait_for_target_topic()

    def wait_for_target_topic(self):
        deadline = time.time() + self.args.target_wait_timeout
        while rclpy.ok() and time.time() < deadline:
            if self.latest_target_centers:
                if self.args.validate_targets:
                    self.validate_target_centers()
                self.get_logger().info(f"Using target centers from {self.args.target_topic}")
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.args.target_source == "topic":
            raise RuntimeError(f"No target centers received on {self.args.target_topic}")
        self.get_logger().info(
            f"No target centers on {self.args.target_topic}; falling back to URDF target TF frames"
        )

    def validate_target_centers(self):
        errors = []
        warnings = []
        msg = self.latest_target_msg
        if msg is None:
            raise RuntimeError(f"No target centers received on {self.args.target_topic}")

        target_names = self.target_names()
        if msg.header.frame_id != self.args.frame_id:
            errors.append(
                f"target frame_id must be {self.args.frame_id!r}, got {msg.header.frame_id!r}"
            )
        if len(msg.poses) != len(target_names):
            errors.append(f"expected {len(target_names)} target poses, got {len(msg.poses)}")

        age = self.message_age(msg)
        if age is not None and age > self.args.target_max_age:
            errors.append(
                f"target message is stale: age={age:.3f}s, max={self.args.target_max_age:.3f}s"
            )

        for index, pose in enumerate(msg.poses[: len(target_names)]):
            name = target_names[index]
            x = pose.position.x
            y = pose.position.y
            z = pose.position.z
            if not all(math.isfinite(value) for value in (x, y, z)):
                errors.append(f"{name} has non-finite coordinate")
                continue
            if not self.args.target_x_min <= x <= self.args.target_x_max:
                errors.append(
                    f"{name}.x={x:.5f} outside "
                    f"[{self.args.target_x_min}, {self.args.target_x_max}]"
                )
            if not self.args.target_y_min <= y <= self.args.target_y_max:
                errors.append(
                    f"{name}.y={y:.5f} outside "
                    f"[{self.args.target_y_min}, {self.args.target_y_max}]"
                )
            if not self.args.target_z_min <= z <= self.args.target_z_max:
                errors.append(
                    f"{name}.z={z:.5f} outside "
                    f"[{self.args.target_z_min}, {self.args.target_z_max}]"
                )

        if len(msg.poses) >= len(target_names):
            upper = msg.poses[:4]
            lower = msg.poses[4:6]
            self.check_x_order("upper layer", upper, errors)
            self.check_x_order("lower layer", lower, errors)

            upper_z = sum(p.position.z for p in upper) / len(upper)
            lower_z = sum(p.position.z for p in lower) / len(lower)
            if upper_z - lower_z < self.args.target_min_layer_gap:
                errors.append(
                    "upper/lower layer Z gap too small: "
                    f"{upper_z - lower_z:.5f}m, min={self.args.target_min_layer_gap:.5f}m"
                )

            y_values = [p.position.y for p in msg.poses[: len(target_names)]]
            if max(y_values) - min(y_values) > self.args.target_max_y_spread:
                warnings.append(f"Y spread is large: {max(y_values) - min(y_values):.5f}m")

        if errors:
            raise RuntimeError("Invalid target centers: " + "; ".join(errors))
        if warnings:
            self.get_logger().warn("Target center warnings: " + "; ".join(warnings))
        self.get_logger().info("Target centers passed validation")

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

    def get_target_position(self, target_frame):
        if self.args.target_source in ("topic", "auto") and target_frame in self.latest_target_centers:
            return self.latest_target_centers[target_frame]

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

        # Both upper lift axes use the origin switch as z=0.  The switch is
        # 90 mm above the former mechanical-lower-limit reference used by the
        # original model, so the geometric outlet calculation must use the
        # same offset.  `target` already includes outlet_clearance (50 mm by
        # default), therefore this preserves the requested clearance above
        # each feeder-box top rather than raising the outlet by another 90 mm.
        z_lower = -0.09
        z_upper = 0.31
        z_zero_offset = 0.09
        requested_z_joint = local_z + 0.0496 - z_zero_offset
        z_joint = max(z_lower, min(z_upper, requested_z_joint))
        if abs(z_joint - requested_z_joint) > 1e-6:
            self.get_logger().warn(
                "Upper arm %d Z request %.4f is outside limits [%.4f, %.4f]; "
                "using %.4f instead."
                % (arm_index, requested_z_joint, z_lower, z_upper, z_joint)
            )
        q1, q2 = self.solve_planar(local_x, local_y, l1, l2, arm_index)
        q3 = self.solve_end_effector_joint(q1, q2, f"arm {arm_index}", negative_only=(arm_index == 1))
        return {
            f"{prefix}z_joint": z_joint,
            f"{prefix}joint1": q1,
            f"{prefix}joint2": q2,
            f"{prefix}end_effector_joint": q3,
        }

    def solve_lower_arm(self, base_x, target):
        target_x, target_y, target_z = target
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

        q1, q2 = self.solve_planar(local_x, local_y, l1, l2, None)
        q3 = self.solve_end_effector_joint(q1, q2, "lower arm", negative_only=False)
        return {
            "lower_arm_z_joint": z_joint,
            "lower_arm_joint1": q1,
            "lower_arm_joint2": q2,
            "lower_arm_end_effector_joint": q3,
        }

    def solve_planar(self, local_x, local_y, l1, l2, arm_index):
        r2 = local_x * local_x + local_y * local_y
        cos_q2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
        if cos_q2 < -1.0 or cos_q2 > 1.0:
            raise RuntimeError(
                f"Target unreachable: local_x={local_x:.3f}, "
                f"local_y={local_y:.3f}, reach={math.sqrt(r2):.3f}"
            )

        candidates = []
        for q2 in (math.acos(cos_q2), -math.acos(cos_q2)):
            alpha = math.atan2(local_y, local_x)
            q1 = alpha - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2)) - math.pi / 2.0
            q1 = self.normalize_angle(q1)
            q2 = self.normalize_angle(q2)
            if -1.5708 <= q1 <= 1.5708 and -3.1416 <= q2 <= 3.1416:
                if arm_index in (1, 2):
                    joint2_x = -l1 * math.sin(q1)
                    outward_score = joint2_x if arm_index == 1 else -joint2_x
                    candidates.append((-outward_score, abs(q1) + abs(q2), q1, q2))
                else:
                    candidates.append((abs(q1) + abs(q2), 0.0, q1, q2))

        if not candidates:
            raise RuntimeError(
                f"No joint solution within limits: local_x={local_x:.3f}, local_y={local_y:.3f}"
            )

        _, _, q1, q2 = min(candidates)
        return q1, q2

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

    def make_station_targets(self, station_name, arm1_frame, arm2_frame, lower_frame, z_state):
        arm1_target = self.feed_pose_target(self.get_target_position(arm1_frame))
        arm2_target = self.feed_pose_target(self.get_target_position(arm2_frame))
        lower_target = self.feed_pose_target(self.get_target_position(lower_frame))
        base_x = (arm1_target[0] + arm2_target[0]) / 2.0

        retracted = self.retracted_state_at_base(base_x, z_state)
        feed = {"base_linear_joint": base_x}
        feed.update(self.solve_arm(1, base_x, arm1_target))
        feed.update(self.solve_arm(2, base_x, arm2_target))
        feed.update(self.solve_lower_arm(base_x, lower_target))
        feed.update(z_state)

        return [
            (f"{station_name}: retracted at base x={base_x:.3f}", retracted),
            (f"{station_name}: feed {arm1_frame}, {arm2_frame}, {lower_frame}", feed),
            (f"{station_name}: retract", retracted),
        ]

    def make_sequence_targets(self):
        z_state = self.compute_feed_z_state()
        targets = [
            ("Raise all Z axes to feed heights", {**self.state, **z_state}),
        ]
        targets.extend(
            self.make_station_targets(
                "Station 1",
                "left_upper_box_02_target",
                "left_upper_box_01_target",
                "left_lower_box_01_target",
                z_state,
            )
        )
        targets.extend(
            self.make_station_targets(
                "Station 2",
                "left_upper_box_04_target",
                "left_upper_box_03_target",
                "left_lower_box_02_target",
                z_state,
            )
        )
        targets.append(
            (
                "Lower all Z axes after all feeding stations",
                self.retracted_state_at_base(targets[-1][1]["base_linear_joint"]),
            )
        )
        if self.args.return_home:
            targets.append(("Return home", self.home_state()))
        return targets

    def make_plan_request(self, target_state):
        req = GetMotionPlan.Request()
        mpr = req.motion_plan_request
        mpr.group_name = self.args.group
        mpr.pipeline_id = self.args.pipeline
        mpr.planner_id = self.args.planner_id
        mpr.num_planning_attempts = self.args.attempts
        mpr.allowed_planning_time = self.args.planning_time
        mpr.max_velocity_scaling_factor = self.args.velocity_scaling
        mpr.max_acceleration_scaling_factor = self.args.acceleration_scaling

        mpr.workspace_parameters.header.frame_id = self.args.frame_id
        mpr.workspace_parameters.min_corner.x = -2.0
        mpr.workspace_parameters.min_corner.y = -4.0
        mpr.workspace_parameters.min_corner.z = -0.5
        mpr.workspace_parameters.max_corner.x = 12.0
        mpr.workspace_parameters.max_corner.y = 4.0
        mpr.workspace_parameters.max_corner.z = 2.5

        start_state = RobotState()
        start_state.joint_state = self.make_joint_state()
        start_state.is_diff = False
        mpr.start_state = start_state

        constraints = Constraints()
        constraints.name = "left_cage_sequence_goal"
        for joint_name, position in target_state.items():
            jc = JointConstraint()
            jc.joint_name = joint_name
            jc.position = position
            jc.tolerance_above = self.args.joint_tolerance
            jc.tolerance_below = self.args.joint_tolerance
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        mpr.goal_constraints.append(constraints)
        return req

    def plan_segment(self, name, target_state):
        req = self.make_plan_request(target_state)
        future = self.plan_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is None:
            raise RuntimeError(f"{name}: planning service call failed")

        res = future.result().motion_plan_response
        code = res.error_code.val
        error_name = ERROR_NAMES.get(code, str(code))
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"{name}: planning failed: {error_name}")

        point_count = len(res.trajectory.joint_trajectory.points)
        self.get_logger().info(
            f"{name}: planning succeeded in {res.planning_time:.3f} s with {point_count} points"
        )
        self.state.update(target_state)
        return res

    def plan_sequence(self):
        display = DisplayTrajectory()
        first_start = None
        planned_segments = []
        for index, (name, target_state) in enumerate(self.make_sequence_targets(), start=1):
            self.get_logger().info(f"Planning segment {index}: {name}")
            res = self.plan_segment(name, target_state)
            if first_start is None:
                first_start = res.trajectory_start
            display.trajectory.append(res.trajectory)
            planned_segments.append((name, res))

        display.trajectory_start = first_start if first_start is not None else RobotState()
        self.display_pub.publish(display)
        self.get_logger().info(
            f"Published {len(display.trajectory)} planned trajectory segments to /display_planned_path"
        )
        if self.args.save_trajectory:
            self.save_trajectory(planned_segments)
        if self.args.execute_preview:
            self.preview_execute(display.trajectory)

    def save_trajectory(self, planned_segments):
        output_path = Path(self.args.save_trajectory).expanduser()
        output_path.parent.mkdir(parents=True, exist_ok=True)

        data = {
            "format": "feed_robot_left_cage_sequence_trajectory_v1",
            "group": self.args.group,
            "frame_id": self.args.frame_id,
            "pipeline": self.args.pipeline,
            "planner_id": self.args.planner_id,
            "velocity_scaling": self.args.velocity_scaling,
            "acceleration_scaling": self.args.acceleration_scaling,
            "outlet_clearance": self.args.outlet_clearance,
            "segments": [],
        }
        for index, (name, response) in enumerate(planned_segments, start=1):
            joint_trajectory = response.trajectory.joint_trajectory
            segment = {
                "index": index,
                "name": name,
                "planning_time": float(response.planning_time),
                "joint_names": list(joint_trajectory.joint_names),
                "points": [],
            }
            for point in joint_trajectory.points:
                segment["points"].append(
                    {
                        "time_from_start": self.duration_to_seconds(point.time_from_start),
                        "positions": list(point.positions),
                        "velocities": list(point.velocities),
                        "accelerations": list(point.accelerations),
                        "effort": list(point.effort),
                    }
                )
            data["segments"].append(segment)

        with output_path.open("w", encoding="utf-8") as stream:
            yaml.safe_dump(data, stream, sort_keys=False, allow_unicode=False)
        self.get_logger().info(f"Saved planned trajectory to {output_path}")

    @staticmethod
    def duration_to_seconds(duration):
        return duration.sec + duration.nanosec * 1e-9

    def preview_execute(self, trajectories):
        self.get_logger().info("Preview executing planned sequence on /joint_states")
        for trajectory in trajectories:
            joint_trajectory = trajectory.joint_trajectory
            last_stamp = 0.0
            for point in joint_trajectory.points:
                t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
                time.sleep(max(0.0, t - last_stamp))
                last_stamp = t
                for name, position in zip(joint_trajectory.joint_names, point.positions):
                    self.state[name] = position
                self.joint_pub.publish(self.make_joint_state())
                rclpy.spin_once(self, timeout_sec=0.0)
        self.publish_current_state(self.args.hold_time)
        self.get_logger().info("Preview execution finished")


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(
        description="Plan the left cage feeding sequence through MoveIt joint goals."
    )
    parser.add_argument("--group", default="all_feed_arms_with_base")
    parser.add_argument("--frame-id", default="world")
    parser.add_argument("--target-source", choices=("auto", "tf", "topic"), default="auto")
    parser.add_argument("--target-topic", default="/feed_target_centers")
    parser.add_argument("--target-wait-timeout", type=float, default=1.0)
    parser.add_argument("--validate-targets", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--target-max-age", type=float, default=1.0)
    parser.add_argument("--target-x-min", type=float, default=-0.60)
    parser.add_argument("--target-x-max", type=float, default=1.50)
    parser.add_argument("--target-y-min", type=float, default=0.80)
    parser.add_argument("--target-y-max", type=float, default=1.25)
    parser.add_argument("--target-z-min", type=float, default=0.80)
    parser.add_argument("--target-z-max", type=float, default=1.55)
    parser.add_argument("--target-min-layer-gap", type=float, default=0.20)
    parser.add_argument("--target-max-y-spread", type=float, default=0.08)
    parser.add_argument("--outlet-clearance", type=float, default=0.05)
    parser.add_argument("--lower-z-height", type=float, default=None)
    # Keep the discharge outlet at the requested feeder-box clearance to
    # sub-millimetre accuracy.  The former 5 mm default visibly displaced the
    # nominal 50 mm feeding height after a plan was time-parameterized.
    parser.add_argument("--joint-tolerance", type=float, default=0.0005)
    parser.add_argument("--planning-time", type=float, default=5.0)
    parser.add_argument("--attempts", type=int, default=10)
    parser.add_argument("--velocity-scaling", type=float, default=0.4)
    parser.add_argument("--acceleration-scaling", type=float, default=0.4)
    parser.add_argument("--pipeline", default="ompl")
    parser.add_argument("--planner-id", default="")
    parser.add_argument("--wait-timeout", type=float, default=10.0)
    parser.add_argument("--rate", type=float, default=30.0)
    parser.add_argument("--initial-state-time", type=float, default=1.0)
    parser.add_argument("--hold-time", type=float, default=2.0)
    parser.add_argument("--use-current-start", action="store_true")
    parser.add_argument("--execute-preview", action="store_true")
    parser.add_argument("--return-home", action="store_true")
    parser.add_argument(
        "--save-trajectory",
        nargs="?",
        const="output/left_cage_sequence_trajectory.yaml",
        default="",
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    rclpy.init()
    node = LeftCageSequencePlanner(args)
    try:
        node.wait_for_ready()
        node.plan_sequence()
    except Exception as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
