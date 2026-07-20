from pathlib import Path
import sys

import pytest
from geometry_msgs.msg import PoseStamped

sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
from target_validator import TargetValidationError, TargetValidator  # noqa: E402


CONFIG = {
    "target_frame": "world",
    "nominal_target_xyz_m": [0.35, 1.026, 1.39995],
    "workspace": {"x": [-0.6, 1.5], "y": [0.8, 1.25], "z": [0.8, 1.55]},
    "target_timeout_s": 1.5,
    "maximum_target_offset_m": 0.05,
    "outlet_clearance_m": 0.05,
}


def make_pose(x=0.35, y=1.026, z=1.39995, frame="world"):
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    pose.pose.orientation.w = 1.0
    return pose


def test_valid_target_adds_clearance():
    target = TargetValidator(CONFIG).validate(make_pose(), age_s=0.2)
    assert target.xyz == pytest.approx((0.35, 1.026, 1.39995))
    assert target.feed_xyz == pytest.approx((0.35, 1.026, 1.44995))


@pytest.mark.parametrize(
    "pose,age,code",
    [
        (make_pose(frame="camera"), 0.1, "INVALID_FRAME"),
        (make_pose(frame=""), 0.1, "INVALID_FRAME"),
        (make_pose(), 2.0, "STALE_TARGET"),
        (make_pose(x=1.0), 0.1, "STATION_OFFSET"),
        (make_pose(y=2.0), 0.1, "OUT_OF_WORKSPACE"),
    ],
)
def test_invalid_target_is_rejected(pose, age, code):
    with pytest.raises(TargetValidationError, match=code):
        TargetValidator(CONFIG).validate(pose, age_s=age)


def test_explicit_invalid_flag_is_rejected():
    with pytest.raises(TargetValidationError, match="TARGET_MARKED_INVALID"):
        TargetValidator(CONFIG).validate(make_pose(), age_s=0.1, target_is_valid=False)


def test_invalid_orientation_is_rejected():
    pose = make_pose()
    pose.pose.orientation.w = 0.0
    with pytest.raises(TargetValidationError, match="INVALID_ORIENTATION"):
        TargetValidator(CONFIG).validate(pose, age_s=0.1)
