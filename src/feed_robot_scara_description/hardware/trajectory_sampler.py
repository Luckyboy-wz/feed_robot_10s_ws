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
