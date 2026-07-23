from pathlib import Path
import sys

import pytest
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
from station_planner import (  # noqa: E402
    OnlineStationPlanner,
    TargetValidationError,
    UPPER_ARM_1_JOINTS,
    duration_seconds,
    retime_trajectory_quintic,
    solve_upper_arm_1_feed_joints,
)


CURRENT = {
    "upper_arm_1_z_joint": 0.0,
    "upper_arm_1_joint1": -1.5708,
    "upper_arm_1_joint2": 3.141592653589793,
    "upper_arm_1_end_effector_joint": -1.5708,
}


def point(values, seconds):
    result = JointTrajectoryPoint()
    result.positions = values
    result.time_from_start.sec = int(seconds)
    result.time_from_start.nanosec = int((seconds - int(seconds)) * 1e9)
    return result


def test_nominal_upper_arm_solution_is_within_known_limits():
    goal = solve_upper_arm_1_feed_joints((0.35, 1.026, 1.44995), 0.0, 0.0, 0.31)
    assert 0.0 <= goal["upper_arm_1_z_joint"] <= 0.31
    assert -1.5708 <= goal["upper_arm_1_joint1"] <= 1.5708
    assert 0.0 <= goal["upper_arm_1_joint2"] <= 3.1416
    assert -3.1416 <= goal["upper_arm_1_end_effector_joint"] <= 0.0


def test_unreachable_target_is_rejected():
    with pytest.raises(TargetValidationError, match="PLANAR_UNREACHABLE"):
        solve_upper_arm_1_feed_joints((5.0, 1.026, 1.44995), 0.0, 0.0, 0.31)


def test_nonzero_first_time_gets_current_state_prefix():
    planner = object.__new__(OnlineStationPlanner)
    planner.start_tolerance = 0.05
    trajectory = JointTrajectory()
    trajectory.joint_names = list(UPPER_ARM_1_JOINTS)
    trajectory.points = [point(list(CURRENT.values()), 0.2), point([0.001, -1.4, 2.9, -1.5], 0.8)]
    normalized = planner.normalize_trajectory(trajectory, CURRENT, "test")
    assert len(normalized.points) == 3
    assert normalized.points[0].positions == pytest.approx(list(CURRENT.values()))
    assert normalized.points[0].time_from_start.sec == 0


def test_invalid_timestamps_are_rejected():
    planner = object.__new__(OnlineStationPlanner)
    planner.start_tolerance = 0.05
    trajectory = JointTrajectory()
    trajectory.joint_names = list(UPPER_ARM_1_JOINTS)
    trajectory.points = [point(list(CURRENT.values()), 0.0), point(list(CURRENT.values()), 0.0)]
    with pytest.raises(RuntimeError, match="TRAJECTORY_TIME_INVALID"):
        planner.normalize_trajectory(trajectory, CURRENT, "test")


def test_negative_zero_scale_z_path_noise_is_clamped_to_physical_lower_limit():
    planner = object.__new__(OnlineStationPlanner)
    planner.start_tolerance = 0.05
    planner.z_safe_min = 0.0
    planner.z_safe_max = 0.31
    planner.z_boundary_measurement_tolerance = 0.001
    trajectory = JointTrajectory()
    trajectory.joint_names = list(UPPER_ARM_1_JOINTS)
    trajectory.points = [
        point(list(CURRENT.values()), 0.0),
        point([-0.000171, -1.4, 2.9, -1.5], 0.2),
    ]

    normalized = planner.normalize_trajectory(trajectory, CURRENT, "retract")

    assert normalized.points[-1].positions[0] == pytest.approx(0.0)


def test_timed_path_starts_at_the_exact_measured_state_inside_start_tolerance():
    planner = object.__new__(OnlineStationPlanner)
    planner.start_tolerance = 0.01
    trajectory = JointTrajectory()
    trajectory.joint_names = list(UPPER_ARM_1_JOINTS)
    nearly_current = list(CURRENT.values())
    nearly_current[1] += 0.00008
    trajectory.points = [
        point(nearly_current, 0.0),
        point([0.0, -1.4, 2.9, -1.5], 0.2),
    ]

    normalized = planner.normalize_trajectory(trajectory, CURRENT, "approach")

    assert normalized.points[0].positions == pytest.approx(list(CURRENT.values()))


def test_near_limit_encoder_noise_is_clamped_before_action_projection():
    planner = object.__new__(OnlineStationPlanner)
    planner.start_tolerance = 0.05
    trajectory = JointTrajectory()
    trajectory.joint_names = list(UPPER_ARM_1_JOINTS)
    noisy_start = list(CURRENT.values())
    noisy_start[1] = -1.572497
    trajectory.points = [point(noisy_start, 0.2)]

    normalized = planner.normalize_trajectory(trajectory, CURRENT, "test")

    assert normalized.points[-1].positions[1] == pytest.approx(-1.5708)


def test_z_boundary_measurement_noise_is_clamped_only_at_planning_start():
    planner = object.__new__(OnlineStationPlanner)
    planner.z_safe_min = 0.0
    planner.z_safe_max = 0.31
    planner.z_boundary_measurement_tolerance = 0.001
    noisy = dict(CURRENT)
    noisy["upper_arm_1_z_joint"] = -0.000051

    corrected = planner._clamp_z_boundary_measurement(noisy)

    assert corrected["upper_arm_1_z_joint"] == 0.0
    far_outside = dict(CURRENT)
    far_outside["upper_arm_1_z_joint"] = -0.002
    assert planner._clamp_z_boundary_measurement(far_outside)["upper_arm_1_z_joint"] == -0.002


def test_approach_request_locks_z_as_a_path_constraint():
    planner = object.__new__(OnlineStationPlanner)
    planner.group_name = "upper_arm_1"
    planner.frame_id = "world"
    planner.joint_tolerance = 0.0005
    planner.planning_time = 5.0
    planner.attempts = 5
    planner.velocity_scale = 0.25
    planner.acceleration_scale = 0.25
    goal = dict(CURRENT)
    goal["upper_arm_1_z_joint"] = 0.12
    request = planner.make_request(CURRENT, goal, "approach", fixed_z=0.12)
    constraints = request.motion_plan_request.path_constraints.joint_constraints
    assert len(constraints) == 1
    assert constraints[0].joint_name == "upper_arm_1_z_joint"
    assert constraints[0].position == pytest.approx(0.12)


def test_request_keeps_uncontrolled_robot_state_while_clamping_arm_boundary_noise():
    planner = object.__new__(OnlineStationPlanner)
    planner.group_name = "upper_arm_1"
    planner.frame_id = "world"
    planner.joint_tolerance = 0.0005
    planner.planning_time = 5.0
    planner.attempts = 5
    planner.velocity_scale = 0.25
    planner.acceleration_scale = 0.25
    current = dict(CURRENT)
    current["upper_arm_1_joint1"] = -1.572497
    current["base_linear_joint"] = 0.0
    current["lower_arm_joint1"] = -1.5708

    request = planner.make_request(current, CURRENT, "z_raise")
    state = request.motion_plan_request.start_state.joint_state
    published = dict(zip(state.name, state.position))

    assert published["upper_arm_1_joint1"] == pytest.approx(-1.5708)
    assert published["base_linear_joint"] == pytest.approx(0.0)
    assert published["lower_arm_joint1"] == pytest.approx(-1.5708)


def test_fixed_duration_retime_preserves_endpoints_and_duration():
    trajectory = JointTrajectory()
    trajectory.joint_names = list(UPPER_ARM_1_JOINTS)
    trajectory.points = [
        point(list(CURRENT.values()), 0.0),
        point([0.0, -1.3, 2.4, -0.9], 1.0),
        point([0.0, -1.1, 1.5, -0.3], 2.0),
    ]

    retimed = retime_trajectory_quintic(trajectory, 6.0)

    assert len(retimed.points) == 121
    assert retimed.points[0].positions == pytest.approx(trajectory.points[0].positions)
    assert retimed.points[-1].positions == pytest.approx(trajectory.points[-1].positions)
    assert duration_seconds(retimed.points[-1].time_from_start) == pytest.approx(6.0)
    assert all(
        duration_seconds(after.time_from_start) > duration_seconds(before.time_from_start)
        for before, after in zip(retimed.points, retimed.points[1:])
    )
