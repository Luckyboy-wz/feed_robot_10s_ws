#!/usr/bin/python3
"""Pure validation helpers for one online feeding-station target.

The helpers deliberately do not open hardware, call MoveIt, or publish ROS
messages.  They are shared by the online station manager and unit tests.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Sequence


# The CAN bridge already uses this bounded tolerance when validating measured
# feedback.  It covers encoder/float serialization noise at a hard joint
# boundary; it is not an additional mechanical travel allowance.
NUMERIC_JOINT_LIMIT_EPSILON = 3.0e-3


class TargetValidationError(ValueError):
    """A target is syntactically valid ROS data but unsafe for planning."""


@dataclass(frozen=True)
class ValidatedTarget:
    frame_id: str
    xyz: tuple[float, float, float]
    feed_xyz: tuple[float, float, float]
    age_s: float | None
    offset_from_nominal_m: float


class TargetValidator:
    """Validate target freshness, frame, workspace and nominal-station offset."""

    def __init__(self, config: Mapping):
        self.config = config
        self.expected_frame = str(config["target_frame"])
        self.nominal_xyz = tuple(float(value) for value in config["nominal_target_xyz_m"])
        self.workspace = config["workspace"]
        self.max_age_s = float(config["target_timeout_s"])
        self.max_offset_m = float(config["maximum_target_offset_m"])
        self.outlet_clearance_m = float(config["outlet_clearance_m"])

    def validate(
        self, pose, age_s: float | None, target_is_valid: bool = True
    ) -> ValidatedTarget:
        if not target_is_valid:
            raise TargetValidationError("TARGET_MARKED_INVALID")
        frame_id = str(pose.header.frame_id)
        if frame_id != self.expected_frame:
            raise TargetValidationError(
                f"INVALID_FRAME expected={self.expected_frame!r} received={frame_id!r}"
            )
        if age_s is not None and age_s > self.max_age_s:
            raise TargetValidationError(
                f"STALE_TARGET age={age_s:.3f}s maximum={self.max_age_s:.3f}s"
            )

        xyz = (
            float(pose.pose.position.x),
            float(pose.pose.position.y),
            float(pose.pose.position.z),
        )
        if not all(math.isfinite(value) for value in xyz):
            raise TargetValidationError("NONFINITE_TARGET")
        for axis, value in zip(("x", "y", "z"), xyz):
            limits = self.workspace[axis]
            lower, upper = float(limits[0]), float(limits[1])
            if value < lower or value > upper:
                raise TargetValidationError(
                    f"OUT_OF_WORKSPACE axis={axis} value={value:.6f} "
                    f"range=[{lower:.6f},{upper:.6f}]"
                )

        offset = math.dist(xyz, self.nominal_xyz)
        if offset > self.max_offset_m:
            raise TargetValidationError(
                f"STATION_OFFSET offset={offset:.6f}m maximum={self.max_offset_m:.6f}m"
            )

        orientation = pose.pose.orientation
        norm = math.sqrt(
            orientation.x * orientation.x
            + orientation.y * orientation.y
            + orientation.z * orientation.z
            + orientation.w * orientation.w
        )
        if not math.isfinite(norm) or norm < 1e-6:
            raise TargetValidationError("INVALID_ORIENTATION")

        return ValidatedTarget(
            frame_id=frame_id,
            xyz=xyz,
            feed_xyz=(xyz[0], xyz[1], xyz[2] + self.outlet_clearance_m),
            age_s=age_s,
            offset_from_nominal_m=offset,
        )


def validate_joint_vector(
    values: Mapping[str, float],
    limits: Mapping[str, Sequence[float]],
    expected_joints: Sequence[str],
) -> None:
    """Validate a named joint vector before it is sent to MoveIt or an action."""
    missing = [name for name in expected_joints if name not in values]
    extra = [name for name in values if name not in expected_joints]
    if missing or extra:
        details = []
        if missing:
            details.append("missing=" + ",".join(missing))
        if extra:
            details.append("unexpected=" + ",".join(extra))
        raise TargetValidationError("INVALID_JOINT_SET " + " ".join(details))
    for name in expected_joints:
        value = float(values[name])
        if not math.isfinite(value):
            raise TargetValidationError(f"NONFINITE_JOINT joint={name}")
        lower, upper = (float(value) for value in limits[name])
        # The installed URDF historically serializes pi as 3.1416.  Preserve
        # strict physical limits while accepting that harmless representation
        # error at a joint boundary.
        if (
            value < lower - NUMERIC_JOINT_LIMIT_EPSILON
            or value > upper + NUMERIC_JOINT_LIMIT_EPSILON
        ):
            raise TargetValidationError(
                f"JOINT_LIMIT joint={name} value={value:.6f} range=[{lower:.6f},{upper:.6f}]"
            )


def clamp_joint_vector_to_limits(
    values: Mapping[str, float],
    limits: Mapping[str, Sequence[float]],
    expected_joints: Sequence[str],
) -> dict[str, float]:
    """Clamp only values already accepted as numerical boundary noise."""
    validate_joint_vector(values, limits, expected_joints)
    clamped = {}
    for name in expected_joints:
        lower, upper = (float(value) for value in limits[name])
        clamped[name] = min(upper, max(lower, float(values[name])))
    return clamped
