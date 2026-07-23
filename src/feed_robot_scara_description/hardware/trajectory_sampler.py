"""Validation and fixed-rate, linear JointTrajectory resampling."""

from __future__ import annotations

import math

from hardware_errors import HardwareError


def duration_seconds(duration) -> float:
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def validate_trajectory(
    trajectory, expected_joints: tuple[str, ...]
) -> list[tuple[float, tuple[float, ...]]]:
    """Validate an exact joint set and return points in expected-joint order."""
    names = list(trajectory.joint_names)
    if len(names) != len(set(names)):
        raise HardwareError("UNSUPPORTED_TRAJECTORY", "duplicate joint names")
    if set(names) != set(expected_joints) or len(names) != len(expected_joints):
        raise HardwareError(
            "UNSUPPORTED_TRAJECTORY",
            f"requires exactly {', '.join(expected_joints)}",
        )
    if len(trajectory.points) < 2:
        raise HardwareError("UNSUPPORTED_TRAJECTORY", "at least two points are required")
    indexes = [names.index(name) for name in expected_joints]
    output = []
    previous_time = None
    for index, point in enumerate(trajectory.points):
        if len(point.positions) != len(names):
            raise HardwareError("UNSUPPORTED_TRAJECTORY", f"point {index} has invalid positions")
        stamp = duration_seconds(point.time_from_start)
        if not math.isfinite(stamp) or stamp < 0.0:
            raise HardwareError("UNSUPPORTED_TRAJECTORY", f"point {index} has invalid time")
        if previous_time is not None and stamp <= previous_time:
            raise HardwareError(
                "UNSUPPORTED_TRAJECTORY", "time_from_start must be strictly increasing"
            )
        values = tuple(float(point.positions[item]) for item in indexes)
        if not all(math.isfinite(value) for value in values):
            raise HardwareError("UNSUPPORTED_TRAJECTORY", f"point {index} has non-finite position")
        output.append((stamp, values))
        previous_time = stamp
    if output[0][0] > 0.001:
        raise HardwareError("UNSUPPORTED_TRAJECTORY", "first point must start at t=0")
    return output


def resample_linear(points: list[tuple[float, tuple[float, ...]]], rate_hz: float = 100.0):
    """Return a strict monotonic grid retaining exact first and final points."""
    if rate_hz <= 0.0:
        raise ValueError("rate_hz must be positive")
    step = 1.0 / rate_hz
    final_t = points[-1][0]
    samples = [(points[0][0], points[0][1])]
    sample_t = step
    segment = 0
    while sample_t < final_t - 1e-12:
        while segment + 1 < len(points) - 1 and sample_t > points[segment + 1][0]:
            segment += 1
        start_t, start = points[segment]
        end_t, end = points[segment + 1]
        ratio = (sample_t - start_t) / (end_t - start_t)
        samples.append((sample_t, tuple(a + (b - a) * ratio for a, b in zip(start, end))))
        sample_t += step
    if final_t > samples[-1][0] + 1e-12:
        samples.append((final_t, points[-1][1]))
    elif abs(final_t - samples[-1][0]) <= 1e-12:
        samples[-1] = (final_t, points[-1][1])
    return samples


def validate_kinematic_envelope(
    points: list[tuple[float, tuple[float, ...]]],
    joint_names: tuple[str, ...],
    velocity_limits: dict[str, float],
    acceleration_limits: dict[str, float],
) -> dict[str, dict[str, float]]:
    """Reject timed references whose finite-difference dynamics exceed limits.

    This checks the commanded CSP reference, rather than claiming to measure
    motor dynamics.  It prevents a caller from making a trajectory unsafe
    merely by shortening its ``time_from_start`` values.
    """
    if len(points) < 2:
        raise HardwareError("UNSUPPORTED_TRAJECTORY", "kinematic envelope needs two points")
    if set(velocity_limits) != set(joint_names) or set(acceleration_limits) != set(joint_names):
        raise HardwareError("CONFIGURATION_ERROR", "trajectory envelope must define every planar joint")
    velocity_caps = {name: float(velocity_limits[name]) for name in joint_names}
    acceleration_caps = {name: float(acceleration_limits[name]) for name in joint_names}
    all_caps = (*velocity_caps.values(), *acceleration_caps.values())
    if any(not math.isfinite(value) or value <= 0.0 for value in all_caps):
        raise HardwareError("CONFIGURATION_ERROR", "trajectory envelope limits must be finite and positive")

    segment_velocities = []
    for (start_t, start), (end_t, end) in zip(points, points[1:]):
        delta_t = float(end_t) - float(start_t)
        if delta_t <= 0.0:
            raise HardwareError("UNSUPPORTED_TRAJECTORY", "kinematic envelope received non-monotonic time")
        segment_velocities.append(
            tuple((after - before) / delta_t for before, after in zip(start, end))
        )
    maximum_velocity = {
        name: max(abs(row[index]) for row in segment_velocities)
        for index, name in enumerate(joint_names)
    }
    maximum_acceleration = {name: 0.0 for name in joint_names}
    for index in range(1, len(segment_velocities)):
        prior_dt = float(points[index][0]) - float(points[index - 1][0])
        next_dt = float(points[index + 1][0]) - float(points[index][0])
        derivative_dt = 0.5 * (prior_dt + next_dt)
        for joint_index, name in enumerate(joint_names):
            maximum_acceleration[name] = max(
                maximum_acceleration[name],
                abs(segment_velocities[index][joint_index] - segment_velocities[index - 1][joint_index])
                / derivative_dt,
            )
    for name in joint_names:
        if maximum_velocity[name] > velocity_caps[name] + 1.0e-9:
            raise HardwareError(
                "TRAJECTORY_VELOCITY_LIMIT",
                f"{name}={maximum_velocity[name]:.6f} limit={velocity_caps[name]:.6f}",
            )
        if maximum_acceleration[name] > acceleration_caps[name] + 1.0e-9:
            raise HardwareError(
                "TRAJECTORY_ACCELERATION_LIMIT",
                f"{name}={maximum_acceleration[name]:.6f} limit={acceleration_caps[name]:.6f}",
            )
    return {
        name: {
            "max_velocity_rad_s": maximum_velocity[name],
            "max_acceleration_rad_s2": maximum_acceleration[name],
        }
        for name in joint_names
    }
