#!/usr/bin/python3

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import Constraints, DisplayTrajectory, JointConstraint, MoveItErrorCodes, PositionConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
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
    MoveItErrorCodes.INVALID_LINK_NAME: "INVALID_LINK_NAME",
    MoveItErrorCodes.FRAME_TRANSFORM_FAILURE: "FRAME_TRANSFORM_FAILURE",
    MoveItErrorCodes.NO_IK_SOLUTION: "NO_IK_SOLUTION",
}


class FeedTargetPlanner(Node):
    def __init__(self, args):
        super().__init__("feed_target_planner")
        self.args = args
        self.latest_joint_state = None
        self.state_positions = self.home_positions()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joint_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._on_joint_state,
            10,
        )
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.display_pub = self.create_publisher(
            DisplayTrajectory,
            "/display_planned_path",
            10,
        )
        self.joint_pub = self.create_publisher(
            JointState,
            "/joint_states",
            QoSProfile(depth=10),
        )

    def _on_joint_state(self, msg):
        self.latest_joint_state = msg
        for name, position in zip(msg.name, msg.position):
            if name in self.state_positions:
                self.state_positions[name] = position

    @staticmethod
    def home_positions():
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

    def make_joint_state_msg(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.state_positions.keys())
        msg.position = [self.state_positions[name] for name in msg.name]
        return msg

    def publish_current_state(self, duration=1.0, rate_hz=30.0):
        end_time = time.time() + duration
        sleep_s = 1.0 / rate_hz
        while rclpy.ok() and time.time() < end_time:
            self.joint_pub.publish(self.make_joint_state_msg())
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(sleep_s)

    def wait_for_ready(self):
        self.get_logger().info("Waiting for /plan_kinematic_path ...")
        if not self.plan_client.wait_for_service(timeout_sec=self.args.wait_timeout):
            raise RuntimeError("MoveIt service /plan_kinematic_path is not available")

        if self.args.publish_initial_state:
            self.get_logger().info("Publishing initial /joint_states from home/default state ...")
            self.publish_current_state(duration=1.0)

        deadline = time.time() + self.args.wait_timeout
        while rclpy.ok() and self.latest_joint_state is None and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.latest_joint_state is None:
            self.latest_joint_state = self.make_joint_state_msg()
            self.get_logger().warn("No external /joint_states received; using internal home state")

        self.get_logger().info(
            f"Waiting for TF {self.args.frame_id} -> {self.args.target} ..."
        )
        while rclpy.ok() and time.time() < deadline:
            try:
                self.tf_buffer.lookup_transform(
                    self.args.frame_id,
                    self.args.target,
                    rclpy.time.Time(),
                )
                return
            except TransformException:
                rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f"TF {self.args.frame_id} -> {self.args.target} is not available")

    def make_request(self):
        transform = self.tf_buffer.lookup_transform(
            self.args.frame_id,
            self.args.target,
            rclpy.time.Time(),
        )
        p = transform.transform.translation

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
        start_state.joint_state = self.latest_joint_state
        start_state.is_diff = False
        mpr.start_state = start_state

        constraints = Constraints()
        constraints.name = self.args.target
        if self.args.mode == "joint":
            for joint_name, position in self.solve_scara_joint_goal(p.x, p.y, p.z).items():
                jc = JointConstraint()
                jc.joint_name = joint_name
                jc.position = position
                jc.tolerance_above = self.args.joint_tolerance
                jc.tolerance_below = self.args.joint_tolerance
                jc.weight = 1.0
                constraints.joint_constraints.append(jc)
        else:
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.SPHERE
            primitive.dimensions = [self.args.tolerance]

            pose = Pose()
            pose.position.x = p.x
            pose.position.y = p.y
            pose.position.z = p.z
            pose.orientation.w = 1.0

            pc = PositionConstraint()
            pc.header.frame_id = self.args.frame_id
            pc.link_name = self.args.link
            pc.constraint_region.primitives.append(primitive)
            pc.constraint_region.primitive_poses.append(pose)
            pc.weight = 1.0
            constraints.position_constraints.append(pc)
        mpr.goal_constraints.append(constraints)

        self.get_logger().info(
            "Planning %s so %s reaches %s at (%.3f, %.3f, %.3f), mode %s"
            % (
                self.args.group,
                self.args.link,
                self.args.target,
                p.x,
                p.y,
                p.z,
                self.args.mode,
            )
        )
        return req

    def solve_scara_joint_goal(self, target_x, target_y, target_z):
        mount_x = 0.140
        mount_y = 0.290
        mount_z = 1.409
        joint1_y_from_mount = 0.063 + 0.077
        base_min = -0.6
        base_max = 10.5
        l1 = 0.344
        l2 = 0.344 + 0.131

        base_x = max(base_min, min(base_max, target_x - mount_x))
        local_x = target_x - (base_x + mount_x)
        local_y = target_y - (mount_y + joint1_y_from_mount)
        local_z = target_z - mount_z

        z_joint = local_z + 0.0496
        z_joint = max(0.0, min(0.4, z_joint))

        r2 = local_x * local_x + local_y * local_y
        cos_q2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
        if cos_q2 < -1.0 or cos_q2 > 1.0:
            raise RuntimeError(
                "Target is outside planar arm reach after base placement: "
                f"local_x={local_x:.3f}, local_y={local_y:.3f}, reach={math.sqrt(r2):.3f}"
            )

        candidates = []
        for q2 in (math.acos(cos_q2), -math.acos(cos_q2)):
            alpha = math.atan2(local_y, local_x)
            alpha1 = alpha - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
            q1 = self.normalize_angle(alpha1 - math.pi / 2.0)
            q2 = self.normalize_angle(q2)
            if -1.5708 <= q1 <= 1.5708 and -3.1416 <= q2 <= 3.1416:
                candidates.append((abs(q1) + abs(q2), q1, q2))

        if not candidates:
            raise RuntimeError(
                "No SCARA joint solution within limits for target: "
                f"local_x={local_x:.3f}, local_y={local_y:.3f}"
            )

        _, q1, q2 = min(candidates)
        q3 = self.solve_end_effector_joint(q1, q2)
        solution = {
            "base_linear_joint": base_x,
            "upper_arm_1_z_joint": z_joint,
            "upper_arm_1_joint1": q1,
            "upper_arm_1_joint2": q2,
            "upper_arm_1_end_effector_joint": q3,
        }
        self.get_logger().info(
            "Analytic joint target: "
            + ", ".join(f"{name}={value:.4f}" for name, value in solution.items())
        )
        return solution

    def solve_end_effector_joint(self, q1, q2):
        q3 = self.normalize_angle(-(q1 + q2))
        if q3 > 0.0:
            q3 -= math.pi
        if not -math.pi <= q3 <= 0.0:
            raise RuntimeError(
                f"End effector cannot stay within [-pi, 0]: q3={q3:.4f}"
            )
        return q3

    @staticmethod
    def normalize_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def plan(self):
        req = self.make_request()
        future = self.plan_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is None:
            raise RuntimeError("Planning service call failed")

        res = future.result().motion_plan_response
        code = res.error_code.val
        name = ERROR_NAMES.get(code, str(code))
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"Planning failed: {name}")

        points = res.trajectory.joint_trajectory.points
        joint_names = res.trajectory.joint_trajectory.joint_names
        self.get_logger().info(
            f"Planning succeeded in {res.planning_time:.3f} s with {len(points)} trajectory points"
        )
        if points:
            final = points[-1].positions
            pairs = ", ".join(
                f"{joint}={value:.4f}" for joint, value in zip(joint_names, final)
            )
            self.get_logger().info(f"Final joint positions: {pairs}")

        display = DisplayTrajectory()
        display.trajectory_start = res.trajectory_start
        display.trajectory.append(res.trajectory)
        self.display_pub.publish(display)
        self.get_logger().info("Published trajectory to /display_planned_path")
        if self.args.execute_preview:
            self.execute_preview(res.trajectory.joint_trajectory)

    def execute_preview(self, trajectory):
        if not trajectory.points:
            self.get_logger().warn("Trajectory has no points; nothing to preview-execute")
            return

        self.get_logger().info(
            f"Preview executing trajectory on /joint_states ({len(trajectory.points)} points)"
        )
        start_time = time.time()
        last_stamp = 0.0
        for point in trajectory.points:
            t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            wait_s = max(0.0, t - last_stamp)
            time.sleep(wait_s)
            last_stamp = t

            for name, position in zip(trajectory.joint_names, point.positions):
                self.state_positions[name] = position
            self.joint_pub.publish(self.make_joint_state_msg())
            rclpy.spin_once(self, timeout_sec=0.0)

        elapsed = time.time() - start_time
        self.publish_current_state(duration=self.args.hold_time)
        self.get_logger().info(f"Preview execution finished in {elapsed:.2f} s")


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Plan upper_arm_1 discharge outlet to a feed target frame."
    )
    parser.add_argument("--target", default="left_upper_box_01_target")
    parser.add_argument("--group", default="upper_arm_1_with_base")
    parser.add_argument("--link", default="upper_arm_1_discharge_outlet_link")
    parser.add_argument("--frame-id", default="world")
    parser.add_argument("--tolerance", type=float, default=0.03)
    parser.add_argument("--joint-tolerance", type=float, default=0.005)
    parser.add_argument("--mode", choices=("joint", "position"), default="joint")
    parser.add_argument("--planning-time", type=float, default=5.0)
    parser.add_argument("--attempts", type=int, default=10)
    parser.add_argument("--velocity-scaling", type=float, default=0.4)
    parser.add_argument("--acceleration-scaling", type=float, default=0.4)
    parser.add_argument("--pipeline", default="ompl")
    parser.add_argument("--planner-id", default="")
    parser.add_argument("--wait-timeout", type=float, default=10.0)
    parser.add_argument("--execute-preview", action="store_true")
    parser.add_argument("--publish-initial-state", action="store_true")
    parser.add_argument("--hold-time", type=float, default=2.0)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    rclpy.init()
    node = FeedTargetPlanner(args)
    try:
        node.wait_for_ready()
        node.plan()
    except Exception as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
