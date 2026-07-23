#!/usr/bin/python3
"""Online MoveIt planning utilities for upper_arm_1 single-station tasks."""

from __future__ import annotations

from copy import deepcopy
import math
import time
from typing import Mapping, Sequence

from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetMotionPlan
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from target_validator import (
    TargetValidationError,
    clamp_joint_vector_to_limits,
    validate_joint_vector,
)


UPPER_ARM_1_JOINTS = (
    "upper_arm_1_z_joint",
    "upper_arm_1_joint1",
    "upper_arm_1_joint2",
    "upper_arm_1_end_effector_joint",
)
Z_JOINT = "upper_arm_1_z_joint"

UPPER_ARM_1_LIMITS = {
    "upper_arm_1_z_joint": (-0.09, 0.31),
    "upper_arm_1_joint1": (-1.5708, 1.5708),
    "upper_arm_1_joint2": (0.0, math.pi),
    "upper_arm_1_end_effector_joint": (-math.pi, 0.0),
}


def clamp_upper_arm_current_positions(values: Mapping[str, float]) -> dict[str, float]:
    """Clamp encoder-boundary noise only for the four controlled arm joints."""
    return clamp_joint_vector_to_limits(
        {name: float(values[name]) for name in UPPER_ARM_1_JOINTS},
        UPPER_ARM_1_LIMITS,
        UPPER_ARM_1_JOINTS,
    )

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


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def solve_upper_arm_1_feed_joints(
    feed_xyz: Sequence[float], base_x: float, z_min: float, z_max: float
) -> dict[str, float]:
    """Analytic seed/goal for the current upper-arm-1 geometry.

    MoveIt still plans and collision-checks the motion.  This function only
    converts an outlet target in world coordinates into a constrained joint
    goal that keeps the outlet parallel to the cage front.
    """
    target_x, target_y, target_z = (float(value) for value in feed_xyz)
    mount_x, mount_y, mount_z = 0.140, 0.290, 1.409
    joint1_y_from_mount, outlet_forward = 0.063 + 0.077, 0.131
    link1, link2 = 0.344, 0.344

    local_x = target_x - (float(base_x) + mount_x)
    local_y = target_y - (mount_y + joint1_y_from_mount) - outlet_forward
    local_z = target_z - mount_z
    requested_z = local_z + 0.0496 - 0.09
    z_joint = max(float(z_min), min(float(z_max), requested_z))
    if abs(z_joint - requested_z) > 1e-6:
        raise TargetValidationError(
            f"Z_UNREACHABLE requested={requested_z:.6f} range=[{z_min:.6f},{z_max:.6f}]"
        )

    radius_sq = local_x * local_x + local_y * local_y
    cos_q2 = (radius_sq - link1 * link1 - link2 * link2) / (2.0 * link1 * link2)
    if cos_q2 < -1.0 or cos_q2 > 1.0:
        raise TargetValidationError(
            f"PLANAR_UNREACHABLE x={local_x:.6f} y={local_y:.6f} reach={math.sqrt(radius_sq):.6f}"
        )

    candidates = []
    for q2 in (math.acos(cos_q2), -math.acos(cos_q2)):
        q1 = normalize_angle(
            math.atan2(local_y, local_x)
            - math.atan2(link2 * math.sin(q2), link1 + link2 * math.cos(q2))
            - math.pi / 2.0
        )
        q2 = normalize_angle(q2)
        q3 = normalize_angle(-(q1 + q2))
        if q3 > 0.0:
            q3 -= math.pi
        candidate = {
            "upper_arm_1_z_joint": z_joint,
            "upper_arm_1_joint1": q1,
            "upper_arm_1_joint2": q2,
            "upper_arm_1_end_effector_joint": q3,
        }
        try:
            validate_joint_vector(candidate, UPPER_ARM_1_LIMITS, UPPER_ARM_1_JOINTS)
        except TargetValidationError:
            continue
        # Prefer the outward elbow solution used by the current two-station planner.
        outward_score = -link1 * math.sin(q1)
        candidates.append((-outward_score, abs(q1) + abs(q2), candidate))
    if not candidates:
        raise TargetValidationError("NO_UPPER_ARM_1_SOLUTION_WITHIN_LIMITS")
    return min(candidates, key=lambda item: (item[0], item[1]))[2]


def duration_seconds(duration) -> float:
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def quintic_progress(fraction: float) -> float:
    """Rest-to-rest progress law with zero velocity/acceleration at both ends."""
    value = min(1.0, max(0.0, float(fraction)))
    return value * value * value * (10.0 - 15.0 * value + 6.0 * value * value)


def retime_trajectory_quintic(trajectory, duration_s: float, samples: int = 121):
    """Keep a MoveIt collision-checked joint-space path, but give it a fixed duration.

    Positions are resampled *on* the original piecewise-linear joint path.  The
    quintic progress law gives zero start/end velocity and acceleration, which
    is the appropriate preview profile for a short feeding stroke.  This is a
    timing operation only: it never changes either endpoint or the path's
    geometric segments.
    """
    requested_duration = float(duration_s)
    if not math.isfinite(requested_duration) or requested_duration <= 0.0:
        raise RuntimeError(f"INVALID_STAGE_DURATION duration_s={duration_s}")
    if len(trajectory.points) < 2:
        raise RuntimeError("CANNOT_RETIME_SHORT_TRAJECTORY")
    sample_count = max(3, int(samples))
    names = list(trajectory.joint_names)
    if not names:
        raise RuntimeError("CANNOT_RETIME_TRAJECTORY_WITHOUT_JOINTS")

    source = [[float(value) for value in point.positions] for point in trajectory.points]
    if any(len(values) != len(names) for values in source):
        raise RuntimeError("CANNOT_RETIME_TRAJECTORY_POINT_SIZE")
    lengths = [0.0]
    for previous, current in zip(source, source[1:]):
        lengths.append(
            lengths[-1]
            + math.sqrt(sum((after - before) ** 2 for before, after in zip(previous, current)))
        )
    total_length = lengths[-1]
    if total_length <= 1.0e-12:
        raise RuntimeError("CANNOT_RETIME_ZERO_LENGTH_TRAJECTORY")

    result = JointTrajectory()
    result.header = trajectory.header
    result.joint_names = names
    segment = 0
    for index in range(sample_count):
        time_fraction = index / float(sample_count - 1)
        target_length = quintic_progress(time_fraction) * total_length
        while segment < len(lengths) - 2 and lengths[segment + 1] < target_length:
            segment += 1
        span = lengths[segment + 1] - lengths[segment]
        blend = 0.0 if span <= 1.0e-12 else (target_length - lengths[segment]) / span
        point = JointTrajectoryPoint()
        point.positions = [
            before + (after - before) * blend
            for before, after in zip(source[segment], source[segment + 1])
        ]
        point.time_from_start.sec = int(requested_duration * time_fraction)
        point.time_from_start.nanosec = int(
            round((requested_duration * time_fraction - point.time_from_start.sec) * 1.0e9)
        )
        if point.time_from_start.nanosec >= 1_000_000_000:
            point.time_from_start.sec += 1
            point.time_from_start.nanosec -= 1_000_000_000
        result.points.append(point)
    # Avoid floating-point interpolation drift at the two critical boundaries.
    result.points[0].positions = source[0]
    result.points[-1].positions = source[-1]
    result.points[-1].time_from_start.sec = int(requested_duration)
    result.points[-1].time_from_start.nanosec = int(
        round((requested_duration - int(requested_duration)) * 1.0e9)
    )
    return result


class OnlineStationPlanner:
    """Build and request collision-checked upper-arm-1 joint trajectories."""

    def __init__(self, node, config: Mapping):
        self.node = node
        self.config = config
        self.plan_client = node.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.group_name = str(config.get("planning_group", "upper_arm_1"))
        self.frame_id = str(config["target_frame"])
        self.joint_tolerance = float(config["joint_goal_tolerance"])
        self.fixed_joint_tolerance = float(
            config.get("fixed_joint_tolerance", min(self.joint_tolerance, 1.0e-5))
        )
        self.z_safe_min = float(config.get("z_safe_min_m", UPPER_ARM_1_LIMITS[Z_JOINT][0]))
        self.z_safe_max = float(config.get("z_safe_max_m", UPPER_ARM_1_LIMITS[Z_JOINT][1]))
        if self.z_safe_min > self.z_safe_max:
            raise RuntimeError("INVALID_Z_SAFE_RANGE")
        self.z_boundary_measurement_tolerance = max(
            0.0,
            float(config.get("z_boundary_measurement_tolerance_m", 0.0)),
        )
        self.start_tolerance = float(config["start_position_tolerance"])
        self.planning_time = float(config["planning_time_s"])
        self.attempts = int(config["planning_attempts"])
        self.velocity_scale = float(config["planning_velocity_scale"])
        self.acceleration_scale = float(config["planning_acceleration_scale"])
        raw_stage_durations = config.get("stage_duration_s", {})
        if not isinstance(raw_stage_durations, Mapping):
            raise RuntimeError("INVALID_STAGE_DURATION_CONFIG")
        backend = str(config.get("backend", "gazebo"))
        if raw_stage_durations and backend != "gazebo" and not bool(
            config.get("allow_hardware_timed_stage_profile", False)
        ):
            raise RuntimeError("TIMED_STAGE_PROFILE_IS_GAZEBO_ONLY")
        allowed_timed_stages = {"approach", "retract"}
        self.stage_durations_s = {}
        for label, value in raw_stage_durations.items():
            if str(label) not in allowed_timed_stages:
                raise RuntimeError(f"INVALID_TIMED_STAGE stage={label}")
            duration = float(value)
            if not math.isfinite(duration) or duration <= 0.0:
                raise RuntimeError(f"INVALID_STAGE_DURATION stage={label} duration_s={value}")
            self.stage_durations_s[str(label)] = duration
        self.stage_timing_sample_hz = float(config.get("stage_timing_sample_hz", 20.0))
        if self.stage_durations_s and (
            not math.isfinite(self.stage_timing_sample_hz) or self.stage_timing_sample_hz < 10.0
        ):
            raise RuntimeError("INVALID_STAGE_TIMING_SAMPLE_HZ")

    def wait_ready(self, timeout_s: float) -> None:
        if not self.plan_client.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError("MOVEIT_UNAVAILABLE /plan_kinematic_path")

    @staticmethod
    def state_to_joint_state(current_positions: Mapping[str, float]) -> JointState:
        msg = JointState()
        msg.name = list(current_positions)
        msg.position = [float(current_positions[name]) for name in msg.name]
        return msg

    def make_request(
        self,
        current_positions: Mapping[str, float],
        goal: Mapping[str, float],
        label: str,
        fixed_z: float | None = None,
        fixed_joints: Mapping[str, float] | None = None,
    ):
        goal = clamp_joint_vector_to_limits(
            goal,
            UPPER_ARM_1_LIMITS,
            UPPER_ARM_1_JOINTS,
        )
        goal[Z_JOINT] = self._clamp_z_boundary_trajectory_value(goal[Z_JOINT])
        if fixed_z is not None:
            fixed_z = self._clamp_z_boundary_trajectory_value(fixed_z)
        self._validate_z_safe_value(float(goal[Z_JOINT]), "goal")
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = self.group_name
        motion.num_planning_attempts = self.attempts
        motion.allowed_planning_time = self.planning_time
        motion.max_velocity_scaling_factor = self.velocity_scale
        motion.max_acceleration_scaling_factor = self.acceleration_scale
        motion.workspace_parameters.header.frame_id = self.frame_id
        motion.workspace_parameters.min_corner.x = -2.0
        motion.workspace_parameters.min_corner.y = -4.0
        motion.workspace_parameters.min_corner.z = -0.5
        motion.workspace_parameters.max_corner.x = 12.0
        motion.workspace_parameters.max_corner.y = 4.0
        motion.workspace_parameters.max_corner.z = 2.5

        upper_arm_current = clamp_upper_arm_current_positions(current_positions)
        # Keep the complete robot state for MoveIt's scene/collision model;
        # only the four controlled joints receive encoder-boundary clamping.
        planning_current = {
            name: float(value) for name, value in current_positions.items()
        }
        planning_current.update(upper_arm_current)
        start_state = RobotState()
        start_state.joint_state = self.state_to_joint_state(planning_current)
        start_state.is_diff = False
        motion.start_state = start_state

        constraints = Constraints()
        constraints.name = label
        for joint_name in UPPER_ARM_1_JOINTS:
            constraint = JointConstraint()
            constraint.joint_name = joint_name
            constraint.position = float(goal[joint_name])
            tolerance_above = self.joint_tolerance
            tolerance_below = self.joint_tolerance
            # The URDF includes a modelling-only negative Z range below the
            # physical RS485 home.  At a real safe boundary, never let a goal
            # tolerance extend outside the hardware range.
            if joint_name == Z_JOINT:
                z_safe_min = getattr(self, "z_safe_min", UPPER_ARM_1_LIMITS[Z_JOINT][0])
                z_safe_max = getattr(self, "z_safe_max", UPPER_ARM_1_LIMITS[Z_JOINT][1])
                if abs(float(goal[joint_name]) - z_safe_min) <= 1.0e-9:
                    tolerance_below = 0.0
                if abs(float(goal[joint_name]) - z_safe_max) <= 1.0e-9:
                    tolerance_above = 0.0
            constraint.tolerance_above = tolerance_above
            constraint.tolerance_below = tolerance_below
            constraint.weight = 1.0
            constraints.joint_constraints.append(constraint)
        motion.goal_constraints.append(constraints)
        held = dict(fixed_joints or {})
        if fixed_z is not None:
            held["upper_arm_1_z_joint"] = float(fixed_z)
        for joint_name, value in held.items():
            if joint_name not in UPPER_ARM_1_JOINTS:
                raise RuntimeError(f"INVALID_FIXED_JOINT joint={joint_name}")
            if not math.isfinite(float(value)):
                raise RuntimeError(f"INVALID_FIXED_JOINT_VALUE joint={joint_name}")
            held_candidate = dict(upper_arm_current)
            held_candidate[joint_name] = float(value)
            value = clamp_joint_vector_to_limits(
                held_candidate,
                UPPER_ARM_1_LIMITS,
                UPPER_ARM_1_JOINTS,
            )[joint_name]
            constraint = JointConstraint()
            constraint.joint_name = joint_name
            constraint.position = float(value)
            held_tolerance = getattr(self, "fixed_joint_tolerance", self.joint_tolerance)
            constraint.tolerance_above = held_tolerance
            constraint.tolerance_below = held_tolerance
            constraint.weight = 1.0
            motion.path_constraints.joint_constraints.append(constraint)
        return request

    def _validate_z_safe_value(self, value: float, context: str) -> None:
        lower = getattr(self, "z_safe_min", UPPER_ARM_1_LIMITS[Z_JOINT][0])
        upper = getattr(self, "z_safe_max", UPPER_ARM_1_LIMITS[Z_JOINT][1])
        if value < lower - 1.0e-9 or value > upper + 1.0e-9:
            raise RuntimeError(
                f"Z_SAFE_LIMIT_VIOLATION context={context} value={value:.6f} "
                f"range=[{lower:.6f},{upper:.6f}]"
            )

    def _clamp_z_boundary_measurement(
        self, current_positions: Mapping[str, float]
    ) -> dict[str, float]:
        """Clamp only sub-millimetre encoder noise at a configured Z boundary.

        This is applied exclusively to the measured start state before
        planning.  It never widens the safe range for planned/end-point
        commands, so a real command below the lower limit remains rejected.
        """
        corrected = {name: float(value) for name, value in current_positions.items()}
        value = corrected.get(Z_JOINT)
        if value is None:
            return corrected
        tolerance = getattr(self, "z_boundary_measurement_tolerance", 0.0)
        lower = getattr(self, "z_safe_min", UPPER_ARM_1_LIMITS[Z_JOINT][0])
        upper = getattr(self, "z_safe_max", UPPER_ARM_1_LIMITS[Z_JOINT][1])
        if lower - tolerance <= value < lower:
            corrected[Z_JOINT] = lower
        elif upper < value <= upper + tolerance:
            corrected[Z_JOINT] = upper
        return corrected

    def _clamp_z_boundary_trajectory_value(self, value: float) -> float:
        """Clamp only floating/encoder noise immediately outside a safe Z edge.

        MoveIt can return ``-0.0``-scale values for a path-constrained Z
        joint even when the requested fixed value is the physical lower
        boundary.  This converts only values inside the configured boundary
        tolerance to the exact safe edge; it never admits a materially
        below-limit trajectory.
        """
        value = float(value)
        tolerance = getattr(self, "z_boundary_measurement_tolerance", 0.0)
        lower = getattr(self, "z_safe_min", UPPER_ARM_1_LIMITS[Z_JOINT][0])
        upper = getattr(self, "z_safe_max", UPPER_ARM_1_LIMITS[Z_JOINT][1])
        if lower - tolerance <= value < lower:
            return float(lower)
        if upper < value <= upper + tolerance:
            return float(upper)
        return value

    def plan(
        self,
        current_positions: Mapping[str, float],
        goal: Mapping[str, float],
        label: str,
        cancel_event,
        fixed_z: float | None = None,
        fixed_joints: Mapping[str, float] | None = None,
    ):
        goal = clamp_joint_vector_to_limits(
            goal,
            UPPER_ARM_1_LIMITS,
            UPPER_ARM_1_JOINTS,
        )
        goal[Z_JOINT] = self._clamp_z_boundary_trajectory_value(goal[Z_JOINT])
        if fixed_z is not None:
            fixed_z = self._clamp_z_boundary_trajectory_value(fixed_z)
        current_positions = {
            name: float(value) for name, value in current_positions.items()
        }
        current_positions.update(clamp_upper_arm_current_positions(current_positions))
        current_positions = self._clamp_z_boundary_measurement(current_positions)
        future = self.plan_client.call_async(
            self.make_request(
                current_positions,
                goal,
                label,
                fixed_z=fixed_z,
                fixed_joints=fixed_joints,
            )
        )
        while not future.done():
            if cancel_event.is_set():
                raise RuntimeError("CANCELED_DURING_PLANNING")
            time.sleep(0.01)
        result = future.result()
        if result is None:
            raise RuntimeError(f"PLAN_SERVICE_FAILED stage={label}")
        response = result.motion_plan_response
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            error_name = ERROR_NAMES.get(response.error_code.val, str(response.error_code.val))
            raise RuntimeError(f"PLAN_FAILED stage={label} code={error_name}")
        normalized = self.normalize_trajectory(
            response.trajectory.joint_trajectory, current_positions, label, goal
        )
        requested_duration = self.stage_durations_s.get(label)
        if requested_duration is not None:
            sample_count = int(round(requested_duration * self.stage_timing_sample_hz)) + 1
            return retime_trajectory_quintic(normalized, requested_duration, sample_count)
        return normalized

    def normalize_trajectory(
        self,
        trajectory,
        current_positions: Mapping[str, float],
        label: str,
        requested_goal: Mapping[str, float] | None = None,
    ):
        """Check a MoveIt trajectory and guarantee an explicit current-state t=0 point."""
        names = list(trajectory.joint_names)
        if set(names) != set(UPPER_ARM_1_JOINTS) or len(names) != len(UPPER_ARM_1_JOINTS):
            raise RuntimeError(f"TRAJECTORY_JOINT_SET_INVALID stage={label} joints={names}")
        if not trajectory.points:
            raise RuntimeError(f"TRAJECTORY_EMPTY stage={label}")

        normalized = deepcopy(trajectory)
        previous_time = None
        for index, point in enumerate(normalized.points):
            if len(point.positions) != len(names):
                raise RuntimeError(f"TRAJECTORY_POINT_SIZE_INVALID stage={label} point={index}")
            point_time = duration_seconds(point.time_from_start)
            if point_time < 0.0 or (previous_time is not None and point_time <= previous_time):
                raise RuntimeError(f"TRAJECTORY_TIME_INVALID stage={label} point={index}")
            previous_time = point_time
            values = {
                name: point.positions[names.index(name)] for name in UPPER_ARM_1_JOINTS
            }
            values = clamp_joint_vector_to_limits(
                values,
                UPPER_ARM_1_LIMITS,
                UPPER_ARM_1_JOINTS,
            )
            values[Z_JOINT] = self._clamp_z_boundary_trajectory_value(values[Z_JOINT])
            for name, value in values.items():
                point.positions[names.index(name)] = value
            self._validate_z_safe_value(float(values[Z_JOINT]), f"{label}:point={index}")

        first = normalized.points[0]
        clamped_current = clamp_upper_arm_current_positions(current_positions)
        current_vector = [float(clamped_current[name]) for name in names]
        max_initial_error = max(
            abs(actual - expected)
            for actual, expected in zip(first.positions, current_vector)
        )
        first_time = duration_seconds(first.time_from_start)
        if first_time <= 1e-9 and max_initial_error > self.start_tolerance:
            raise RuntimeError(
                f"TRAJECTORY_START_MISMATCH stage={label} error={max_initial_error:.6f} "
                f"tolerance={self.start_tolerance:.6f}"
            )
        if first_time <= 1e-9:
            # MoveIt may report a t=0 point that is only *within* the start
            # tolerance, rather than bit-identical to the supplied state.
            # Make the accepted path start at the real state before quintic
            # retiming.  Otherwise a tiny endpoint/startpoint gap between two
            # separately planned legs becomes a false high acceleration when
            # sampled at 100 Hz.
            first.positions = current_vector
        if first_time > 1e-9:
            start = JointTrajectoryPoint()
            start.positions = current_vector
            start.time_from_start.sec = 0
            start.time_from_start.nanosec = 0
            normalized.points.insert(0, start)

        # MoveIt can report SUCCESS while its trajectory simplifier has
        # removed a very small prismatic move.  Never allow that response to
        # masquerade as a collision-checked command for a different endpoint.
        # The hardware manager either receives a trajectory that truly reaches
        # its requested goal, or it fails closed before any Action is sent.
        if requested_goal is not None:
            endpoint = normalized.points[-1]
            endpoint_values = {
                name: float(endpoint.positions[names.index(name)])
                for name in UPPER_ARM_1_JOINTS
            }
            maximum_goal_error = max(
                abs(endpoint_values[name] - float(requested_goal[name]))
                for name in UPPER_ARM_1_JOINTS
            )
            if maximum_goal_error > self.joint_tolerance + 1.0e-9:
                raise RuntimeError(
                    f"TRAJECTORY_GOAL_MISMATCH stage={label} "
                    f"error={maximum_goal_error:.6f} tolerance={self.joint_tolerance:.6f}"
                )
        return normalized
