"""
Pure mock tests for the safe upper-arm-1 hardware backend.

These tests deliberately import only the hardware abstractions.  They never
import pyserial and cannot open /dev/serial/by-id.
"""

from pathlib import Path
import struct
import sys
from types import SimpleNamespace

import pytest

HARDWARE = Path(__file__).parents[1] / "hardware"
sys.path.insert(0, str(HARDWARE))

from hardware_errors import HardwareError  # noqa: E402
from hardware_lock import DeviceLock  # noqa: E402
from leadshine_z_interface import (  # noqa: E402
    LeadshineZInterface, MockLeadshineZ, counts_to_source, source_to_counts,
)
from rs04_can_interface import (  # noqa: E402
    MockRs04Can, PLANAR_JOINTS, Rs04CanInterface, validate_planar_limits,
)
from trajectory_sampler import (  # noqa: E402
    resample_linear,
    validate_kinematic_envelope,
    validate_trajectory,
)


def point(time_s, positions):
    seconds = int(time_s)
    return SimpleNamespace(
        positions=positions,
        time_from_start=SimpleNamespace(sec=seconds, nanosec=round((time_s - seconds) * 1e9)),
    )


def trajectory(names, rows):
    return SimpleNamespace(joint_names=names, points=[point(*row) for row in rows])


class FakeLiftWriter:
    """In-memory stand-in for UpperArm1LiftWriter; it never imports serial."""

    def __init__(
        self,
        _args,
        *,
        home_complete=True,
        follow_endpoint=True,
        home_position_before_release=None,
        home_bit_clears_after_release=False,
    ):
        self.opened = False
        self.closed = False
        self.force_enabled = False
        self.status_word = 0x0042 if home_complete else 0x0002
        self.fault_code = 0
        self.position_counts = 20
        self.follow_endpoint = follow_endpoint
        self.home_position_before_release = home_position_before_release
        self.home_bit_clears_after_release = home_bit_clears_after_release
        self.pr_values = []
        self.single_writes = []
        self.stop_count = 0

    def open(self):
        self.opened = True

    def close(self):
        self.closed = True

    def read_registers(self, register, _count):
        if register == 0x1003:
            return [self.status_word]
        if register == 0x2203:
            return [self.fault_code]
        if register == 0x601D:
            return [0]
        if 0x0145 <= register <= 0x0151:
            return [0x27]  # configured as a dedicated ORG input for home tests
        raise AssertionError(f"unexpected fake register read 0x{register:04X}")

    def read_position_counts(self):
        return self.position_counts

    def enable_force(self):
        self.force_enabled = True
        self.single_writes.append((0x000F, 1))

    def release_force(self):
        self.force_enabled = False
        self.single_writes.append((0x000F, 0))
        if self.home_position_before_release is not None:
            self.position_counts = 20
        if self.home_bit_clears_after_release:
            self.status_word &= ~0x0040

    def write_pr_registers(self, values):
        self.pr_values.append(tuple(values))

    def write_single(self, register, value):
        self.single_writes.append((register, value))
        if register == 0x6002 and value == 0x0010:
            if self.follow_endpoint:
                raw = (self.pr_values[-1][1] << 16) | self.pr_values[-1][2]
                self.position_counts = raw - 0x100000000 if raw & 0x80000000 else raw
        if register == 0x6002 and value == 0x0020:
            self.status_word |= 0x0040
            self.position_counts = (
                20
                if self.home_position_before_release is None
                else self.home_position_before_release
            )
        if register == 0x6002 and value == 0x0040:
            self.stop_count += 1


def live_z_config(**overrides):
    config = {
        "port": "/dev/never-opened-by-tests",
        "lower_m": 0.0,
        "upper_m": 0.31,
        "position_scale": -1000000.0,
        "position_offset": 20.0,
        "arrival_tolerance_pulses": 1,
        "arrival_confirmation_count": 3,
        "arrival_poll_s": 0.001,
        "motion_timeout_s": 1.0,
        "home_poll_s": 0.001,
        "home_timeout_s": 1.0,
        "home_position_tolerance_pulses": 1,
        "home_source": "origin",
        "home_direction": "positive",
    }
    config.update(overrides)
    return config


class FakeCanWriter:
    """In-memory transport proving that no test can reach a serial device."""

    def __init__(self, feedback):
        self.feedback = dict(feedback)
        self.read_calls = 0
        self.fault_read_calls = 0
        self.fail_reads = False
        self.transient_read_failures = {}
        self.fail_fault_reads = False
        self.faults = {1: 0, 2: 0, 3: 0}
        self.feedback_modes = {1: 0, 2: 0, 3: 0}
        self.fail_stop_feedback = False
        self.stop_feedback_calls = 0
        self.sent = []

    def send(self, frames, setup=False):
        self.sent.append((tuple(frames), bool(setup)))

    def read_float(self, can_id, _index, _timeout):
        self.read_calls += 1
        remaining = int(self.transient_read_failures.get(can_id, 0))
        if remaining:
            self.transient_read_failures[can_id] = remaining - 1
            return None
        return None if self.fail_reads else self.feedback[can_id]

    def read_u32(self, can_id, index, _timeout):
        assert index == 0x3022
        self.fault_read_calls += 1
        return None if (self.fail_reads or self.fail_fault_reads) else self.faults[can_id]

    def stop_and_read_feedback(self, can_id, _timeout):
        self.stop_feedback_calls += 1
        if self.fail_stop_feedback:
            return None
        return {"fault_code": self.faults[can_id], "mode_status": self.feedback_modes[can_id]}

    def close(self):
        pass


class FakeRs04Core:
    """Minimal protocol-shaped fake; no pyserial or legacy player import."""

    MOTORS = (
        {
            "joint": "upper_arm_1_joint1", "can_id": 1,
            "scale": -1.0, "offset": 1.5708, "limit_spd": 0.25,
            "source_lower": -1.5707963267948966, "source_upper": 1.5707963267948966,
        },
        {
            "joint": "upper_arm_1_joint2", "can_id": 2,
            "scale": -1.0, "offset": 3.1416, "limit_spd": 0.30,
            "source_lower": 0.0, "source_upper": 3.141592653589793,
        },
        {
            "joint": "upper_arm_1_end_effector_joint", "can_id": 3,
            "scale": -1.0, "offset": -1.5707963267948966, "limit_spd": 0.30,
            "source_lower": -3.141592653589793, "source_upper": 0.0,
        },
    )

    @staticmethod
    def raw_position(motor, source, _context):
        return float(source) * motor["scale"] + motor["offset"]

    @staticmethod
    def parameter_frame(can_id, index, value):
        return ("write", can_id, index, bytes(value))

    @classmethod
    def setup_frames(cls, motor, raw_target, _speed):
        return (
            ("disable", motor["can_id"]),
            ("mode", motor["can_id"]),
            ("speed", motor["can_id"]),
            ("enable", motor["can_id"]),
            cls.parameter_frame(motor["can_id"], 0x7016, b"first" + str(raw_target).encode()),
        )

    @staticmethod
    def disable_frame(can_id):
        return ("disable", can_id)


def make_fake_live_can(maximum_failures=3):
    positions = {
        "upper_arm_1_joint1": -1.0,
        "upper_arm_1_joint2": 1.0,
        "upper_arm_1_end_effector_joint": -1.0,
    }
    feedback = {
        motor["can_id"]: FakeRs04Core.raw_position(motor, positions[motor["joint"]], "test")
        for motor in FakeRs04Core.MOTORS
    }
    writer = FakeCanWriter(feedback)
    interface = Rs04CanInterface({
        "port": "/definitely/not/a/serial/device",
        "maximum_consecutive_failures": maximum_failures,
        "read_timeout_s": 0.01,
        "feedback_stale_s": 1.0,
    })
    # Test-only dependency injection.  The interface's public open() remains
    # guarded and this never imports pyserial or opens a device.
    interface.writer = writer
    interface.core = FakeRs04Core
    return interface, writer, positions


def test_sampler_retains_exact_endpoints_and_100hz_grid():
    values = validate_trajectory(
        trajectory(list(PLANAR_JOINTS), [(0.0, [0, 1, -1]), (0.023, [.2, .8, -.9])]),
        PLANAR_JOINTS,
    )
    samples = resample_linear(values, 100.0)
    assert samples[0] == values[0]
    assert samples[-1] == values[-1]
    assert [sample[0] for sample in samples] == pytest.approx([0.0, 0.01, 0.02, 0.023])


def test_live_can_csp_gain_write_uses_only_three_gain_registers():
    interface, writer, _positions = make_fake_live_can()

    applied = interface.write_csp_gains(
        2, {"spd_kp": 30.0, "spd_ki": 0.02, "loc_kp": 60.0}
    )

    assert applied == {"loc_kp": 60.0, "spd_kp": 30.0, "spd_ki": 0.02}
    frames, setup = writer.sent[-1]
    assert setup
    assert [(frame[1], frame[2]) for frame in frames] == [
        (2, 0x701E),
        (2, 0x701F),
        (2, 0x7020),
    ]
    with pytest.raises(HardwareError, match="safe tuning range"):
        interface.write_csp_gains(
            2, {"spd_kp": 101.0, "spd_ki": 0.02, "loc_kp": 60.0}
        )


def test_sampler_interpolates_nonuniform_segments():
    values = validate_trajectory(
        trajectory(
            list(PLANAR_JOINTS),
            [(0.0, [0, 0, 0]), (.015, [.15, .3, -.15]), (.040, [.4, .8, -.4])],
        ),
        PLANAR_JOINTS,
    )
    samples = resample_linear(values, 100.0)
    assert samples[1][1] == pytest.approx((.1, .2, -.1))
    assert samples[2][1] == pytest.approx((.2, .4, -.2))


def test_trajectory_reference_envelope_accepts_and_rejects_expected_motion():
    points = [
        (0.0, (0.0, 0.0, 0.0)),
        (1.0, (0.2, -0.4, 0.1)),
        (2.0, (0.4, -0.8, 0.2)),
    ]
    accepted = validate_kinematic_envelope(
        points,
        PLANAR_JOINTS,
        {name: 0.5 for name in PLANAR_JOINTS},
        {name: 0.5 for name in PLANAR_JOINTS},
    )
    assert accepted["upper_arm_1_joint2"]["max_velocity_rad_s"] == pytest.approx(0.4)
    with pytest.raises(HardwareError, match="TRAJECTORY_VELOCITY_LIMIT"):
        validate_kinematic_envelope(
            points,
            PLANAR_JOINTS,
            {name: 0.3 for name in PLANAR_JOINTS},
            {name: 1.0 for name in PLANAR_JOINTS},
        )




@pytest.mark.parametrize("rows", [
    [(0.1, [0, 0, 0]), (.2, [.1, .1, -.1])],
    [(0.0, [0, 0, 0]), (0.0, [.1, .1, -.1])],
    [(0.0, [0, 0, 0])],
])
def test_sampler_rejects_bad_times_or_insufficient_points(rows):
    with pytest.raises(HardwareError, match="UNSUPPORTED_TRAJECTORY"):
        validate_trajectory(trajectory(list(PLANAR_JOINTS), rows), PLANAR_JOINTS)


@pytest.mark.parametrize("names", [
    ["upper_arm_1_z_joint", *PLANAR_JOINTS],
    ["base_linear_joint"],
    ["upper_arm_1_joint1", "upper_arm_1_joint2"],
    ["upper_arm_2_joint1", "upper_arm_2_joint2", "upper_arm_2_end_effector_joint"],
])
def test_sampler_rejects_unsupported_joint_sets(names):
    with pytest.raises(HardwareError, match="UNSUPPORTED_TRAJECTORY"):
        validate_trajectory(
            trajectory(names, [(0.0, [0] * len(names)), (.1, [0] * len(names))]),
            PLANAR_JOINTS,
        )


@pytest.mark.parametrize("position", [0.0, .1, .31])
def test_z_count_mapping_round_trips(position):
    assert counts_to_source(source_to_counts(position)) == pytest.approx(position, abs=5e-7)


@pytest.mark.parametrize("joint,value", [
    ("upper_arm_1_joint1", -1.5708), ("upper_arm_1_joint2", 3.1415),
    ("upper_arm_1_end_effector_joint", -3.1415),
])
def test_confirmed_planar_limit_points_are_allowed(joint, value):
    values = {
        "upper_arm_1_joint1": -1.5708,
        "upper_arm_1_joint2": 3.1415,
        "upper_arm_1_end_effector_joint": -1.5708,
    }
    values[joint] = value
    validate_planar_limits(values)


@pytest.mark.parametrize("joint,value", [
    ("upper_arm_1_joint1", 1.7), ("upper_arm_1_joint2", -0.1),
    ("upper_arm_1_end_effector_joint", .1),
])
def test_planar_soft_limits_reject_unsafe_commands(joint, value):
    values = {
        "upper_arm_1_joint1": -1.0,
        "upper_arm_1_joint2": 1.0,
        "upper_arm_1_end_effector_joint": -1.0,
    }
    values[joint] = value
    with pytest.raises(HardwareError, match="SOFT_LIMIT"):
        validate_planar_limits(values)


def test_mock_can_tracks_command_without_serial():
    device = MockRs04Can()
    target = {
        "upper_arm_1_joint1": -1.0,
        "upper_arm_1_joint2": 1.0,
        "upper_arm_1_end_effector_joint": -1.0,
    }
    device.setup_csp(target)
    device.command_positions(target)
    assert device.read_positions() == target
    assert device.sent_samples == 1


def test_mock_can_requires_csp_arm_and_only_disables_when_explicitly_requested():
    device = MockRs04Can()
    target = {
        "upper_arm_1_joint1": -1.0,
        "upper_arm_1_joint2": 1.0,
        "upper_arm_1_end_effector_joint": -1.0,
    }
    with pytest.raises(HardwareError, match="MOTION_DISABLED"):
        device.command_positions(target)
    device.setup_csp(target)
    assert device.csp_motion_ready() is True
    device.safe_stop("test stop")
    assert device.status()["safety_stopped"] is True
    assert device.csp_motion_ready() is False
    assert device.disable_count == 0
    with pytest.raises(HardwareError, match="MOTION_DISABLED"):
        device.command_positions(target)
    device.disable_drives("explicit test disable")
    assert device.disable_count == 3


def test_live_interface_refuses_open_without_explicit_real_io_opt_in():
    interface = Rs04CanInterface({"port": "/definitely/not/a/serial/device"})
    with pytest.raises(HardwareError, match="REAL_IO_DISABLED"):
        interface.open()
    assert interface.status()["transport_open"] is False


def test_csp_sample_is_three_writes_without_any_synchronous_feedback_read():
    interface, writer, target = make_fake_live_can()
    interface.setup_csp(target)
    setup_batches = len(writer.sent)
    assert setup_batches == 3
    assert all(setup for _frames, setup in writer.sent)

    reads_before = writer.read_calls
    interface.command_positions(target)

    frames, setup = writer.sent[-1]
    assert setup is False
    assert len(frames) == 3
    assert writer.read_calls == reads_before == 0
    assert interface.last_command_positions == target
    assert interface.sent_samples == 1


def test_csp_stream_preserves_the_verified_unwrapped_id3_reference_branch():
    interface, writer, _target = make_fake_live_can()
    home = {
        "upper_arm_1_joint1": -1.5707963267948966,
        "upper_arm_1_joint2": 3.141592653589793,
        "upper_arm_1_end_effector_joint": -1.5707963267948966,
    }
    interface._setup_csp(
        home,
        raw_targets={
            "upper_arm_1_joint1": 3.141592653589793,
            "upper_arm_1_joint2": 0.0,
            "upper_arm_1_end_effector_joint": 2.0 * 3.141592653589793,
        },
    )
    target = dict(home)
    target["upper_arm_1_joint1"] += 0.1
    interface.command_positions(target)

    id3_frame = next(frame for frame in writer.sent[-1][0] if frame[1] == 3)
    assert struct.unpack("<f", id3_frame[3])[0] == pytest.approx(2.0 * 3.141592653589793)
    assert interface.last_command_raw_positions["upper_arm_1_end_effector_joint"] == pytest.approx(
        2.0 * 3.141592653589793
    )


def test_feedback_poll_is_separate_and_updates_cached_positions_and_health():
    interface, writer, target = make_fake_live_can()
    interface.setup_csp(target)
    interface.command_positions(target)
    assert writer.read_calls == 0

    assert interface.poll_feedback() == pytest.approx(target)
    assert writer.read_calls == 3
    assert writer.fault_read_calls == 3
    assert interface.get_last_positions() == pytest.approx(target)
    status = interface.status()
    assert status["online"] is True
    assert status["communication_ok"] is True
    assert status["feedback_fresh"] is True
    assert status["driver_fault_status_known"] is True
    assert status["driver_fault_codes"] == {
        "upper_arm_1_joint1": 0,
        "upper_arm_1_joint2": 0,
        "upper_arm_1_end_effector_joint": 0,
    }


def test_feedback_failure_latches_fault_without_an_automatic_disable_frame():
    interface, writer, target = make_fake_live_can(maximum_failures=1)
    interface.setup_csp(target)
    writer.fail_reads = True

    with pytest.raises(HardwareError, match="COMMUNICATION_ERROR"):
        interface.poll_feedback()

    status = interface.status()
    assert status["fault"] is True
    assert status["safety_stopped"] is True
    assert status["drive_enabled"] is True
    # The final write remains the setup batch: a failed low-rate feedback poll
    # must not create another unverified serial write on its own.
    assert writer.sent[-1][1] is True


def test_feedback_poll_retries_one_transient_mechpos_miss_before_failing_safe():
    interface, writer, target = make_fake_live_can()
    writer.transient_read_failures[1] = 1

    assert interface.poll_feedback() == pytest.approx(target)
    assert writer.read_calls == 4
    assert interface.status()["fault"] is False


def test_feedback_accepts_small_home_boundary_noise_but_commands_remain_strict():
    interface, writer, _target = make_fake_live_can()
    writer.feedback[1] = 3.143297

    measured = interface.poll_feedback()

    assert measured["upper_arm_1_joint1"] == pytest.approx(-1.572497)
    assert interface.status()["fault"] is False
    with pytest.raises(HardwareError, match="SOFT_LIMIT"):
        interface.command_positions(measured)


def test_explicit_disable_is_a_single_three_axis_type4_batch_after_safe_hold():
    interface, writer, target = make_fake_live_can()
    interface.setup_csp(target)
    interface.safe_stop("cancel stream")
    hold_frames, hold_setup = writer.sent[-1]
    assert hold_setup is False
    assert len(hold_frames) == 3
    assert interface.status()["drive_enabled"] is True

    interface.disable_drives("operator release")
    frames, setup = writer.sent[-1]
    assert setup is False
    assert frames == (("disable", 1), ("disable", 2), ("disable", 3))
    assert interface.status()["drive_enabled"] is False


def test_nearest_direction_home_uses_fresh_source_feedback_and_preserves_limits():
    interface, _writer, _target = make_fake_live_can()
    current = {
        "upper_arm_1_joint1": 1.0,
        # At ID2's lower limit, the mathematical -pi wrap would leave its
        # [0, pi] physical interval.  The safe nearest permitted path is +pi.
        "upper_arm_1_joint2": 0.0,
        "upper_arm_1_end_effector_joint": 0.0,
    }
    source_targets, raw_targets = interface._nearest_home_targets(current)

    assert source_targets == pytest.approx({
        "upper_arm_1_joint1": -1.5707963267948966,
        "upper_arm_1_joint2": 3.141592653589793,
        "upper_arm_1_end_effector_joint": -1.5707963267948966,
    })
    assert raw_targets["upper_arm_1_joint1"] == pytest.approx(3.1415963267948967)
    assert raw_targets["upper_arm_1_joint2"] == pytest.approx(7.346410206832132e-06)
    assert raw_targets["upper_arm_1_end_effector_joint"] == pytest.approx(0.0)


@pytest.mark.parametrize(
    "joint,current",
    [
        ("upper_arm_1_joint1", 1.5707963267948966),
        ("upper_arm_1_joint2", 0.0),
        ("upper_arm_1_end_effector_joint", 0.0),
    ],
)
def test_nearest_home_direction_never_leaves_each_joint_physical_source_range(joint, current):
    interface, _writer, _target = make_fake_live_can()
    motor = next(item for item in FakeRs04Core.MOTORS if item["joint"] == joint)
    delta = interface._home_error(
        motor,
        current,
        {
            "upper_arm_1_joint1": -1.5707963267948966,
            "upper_arm_1_joint2": 3.141592653589793,
            "upper_arm_1_end_effector_joint": -1.5707963267948966,
        }[joint],
    )
    destination = current + delta
    assert motor["source_lower"] <= destination <= motor["source_upper"]
    # A linear move between two values inside a bounded source interval cannot
    # cross either bound. Check representative intermediate points explicitly.
    for fraction in (0.0, 0.25, 0.5, 0.75, 1.0):
        value = current + delta * fraction
        assert motor["source_lower"] <= value <= motor["source_upper"]


def test_low_rate_fault_status_poll_latches_nonzero_rs04_faultsta_without_disable():
    interface, writer, target = make_fake_live_can()
    interface.setup_csp(target)
    writer.faults[2] = 0x00010002

    with pytest.raises(HardwareError, match="DRIVER_FAULT"):
        interface.poll_feedback()

    status = interface.status()
    assert writer.read_calls == 3
    assert writer.fault_read_calls == 3
    assert status["driver_fault_status_known"] is True
    assert status["driver_fault_codes"]["upper_arm_1_joint2"] == 0x00010002
    assert status["fault"] is True
    assert status["communication_ok"] is True
    assert status["safety_stopped"] is True
    # Fault discovery itself must not generate a disable-frame write.
    assert writer.sent[-1][1] is True


def test_faultsta_unavailable_keeps_mechpos_online_but_blocks_fault_confirmation():
    interface, writer, target = make_fake_live_can()
    writer.fail_fault_reads = True

    assert interface.poll_feedback() == pytest.approx(target)
    status = interface.status()
    assert status["online"] is True
    assert status["communication_ok"] is True
    assert status["fault"] is False
    assert status["driver_fault_register_supported"] is False
    assert status["driver_fault_status_known"] is False
    assert status["driver_fault_codes"] == {}
    assert "CAN ID 1 faultSta read unavailable" == status["fault_status_read_error"]
    # The unsupported probe is cached: later health polls still obtain all
    # position feedback but do not keep issuing a no-response register query.
    assert writer.fault_read_calls == 1
    assert interface.poll_feedback() == pytest.approx(target)
    assert writer.read_calls == 6
    assert writer.fault_read_calls == 1


def test_explicit_type2_stop_preflight_confirms_fault_state_without_motion_setup():
    interface, writer, _target = make_fake_live_can()

    assert interface.stop_and_probe_drive_state() == {name: 0 for name in PLANAR_JOINTS}

    status = interface.status()
    assert writer.stop_feedback_calls == 3
    assert status["driver_fault_status_known"] is True
    assert status["driver_fault_status_source"] == "type2_stop_feedback"
    assert status["driver_fault_codes"] == {name: 0 for name in PLANAR_JOINTS}
    assert status["drive_enabled"] is False
    assert status["safety_stopped"] is True
    writer.fail_fault_reads = True
    assert interface.poll_feedback() == pytest.approx(_target)
    assert interface.status()["driver_fault_codes"] == {
        name: 0 for name in PLANAR_JOINTS
    }


def test_type2_stop_preflight_latches_nonzero_drive_fault():
    interface, writer, _target = make_fake_live_can()
    writer.faults[3] = 0x04

    with pytest.raises(HardwareError, match="DRIVER_FAULT"):
        interface.stop_and_probe_drive_state()

    status = interface.status()
    assert status["driver_fault_status_known"] is True
    assert status["fault"] is True
    assert status["driver_fault_codes"]["upper_arm_1_end_effector_joint"] == 0x04


def test_id3_upper_host_zero_mapping_accepts_measured_ccw_pose():
    interface, writer, _target = make_fake_live_can()
    # Real read-only commissioning sample: with the operator-defined RS04 zero
    # as the centre pose, this is a counter-clockwise ID3 pose inside its
    # retained URDF range [-pi, 0], not an out-of-range coordinate.
    writer.feedback[3] = -0.9201583862304688

    measured = interface.poll_feedback()

    assert measured["upper_arm_1_end_effector_joint"] == pytest.approx(
        -0.6506379405644278
    )
    assert interface.status()["fault"] is False


def test_id3_feedback_wrap_near_two_pi_maps_to_its_equivalent_negative_angle():
    interface, writer, _target = make_fake_live_can()
    # A small negative raw displacement from the RS04 zero can be reported by
    # the drive as 2*pi minus that displacement.  It is still inside ID3's
    # source range and must not be converted into a false soft-limit fault.
    writer.feedback[3] = 6.283185307179586 - 0.50

    measured = interface.poll_feedback()

    assert measured["upper_arm_1_end_effector_joint"] == pytest.approx(-1.0707963267948966)
    assert interface.status()["fault"] is False


def test_id3_wrapped_feedback_home_uses_nearest_raw_reference_not_zero():
    interface, writer, _target = make_fake_live_can()
    raw_feedback = 6.283185307179586 - 0.50
    writer.feedback[3] = raw_feedback

    current = interface.poll_feedback()
    source_targets, raw_targets = interface._nearest_home_targets(
        current,
        interface.last_raw_mechpos_rad,
    )

    assert source_targets["upper_arm_1_end_effector_joint"] == pytest.approx(
        -1.5707963267948966
    )
    # The target is the literal wrapped feedback plus the short +0.50 rad raw
    # delta.  Writing 0.0 here would ask the drive to make an almost full turn.
    assert raw_targets["upper_arm_1_end_effector_joint"] == pytest.approx(
        6.283185307179586
    )


def test_out_of_range_feedback_keeps_raw_positions_and_faultsta_diagnostics():
    interface, writer, _target = make_fake_live_can()
    # No raw +/- 2*pi representation of this ID3 reading belongs to the
    # configured source range.  The bridge must fail closed, but should still
    # report all raw values and the official zero faultSta readings.
    writer.feedback[3] = 4.220710

    with pytest.raises(HardwareError, match="raw_mechPos_rad"):
        interface.poll_feedback()

    status = interface.status()
    assert status["communication_ok"] is True
    assert status["feedback_fresh"] is True
    assert status["driver_fault_status_known"] is True
    assert status["driver_fault_codes"] == {
        "upper_arm_1_joint1": 0,
        "upper_arm_1_joint2": 0,
        "upper_arm_1_end_effector_joint": 0,
    }
    assert status["last_raw_mechpos_rad"]["upper_arm_1_end_effector_joint"] == pytest.approx(
        4.220710
    )
    assert status["last_observed_source_positions_rad"][
        "upper_arm_1_end_effector_joint"
    ] == pytest.approx(0.49167898038469024)
    assert interface.last_feedback_positions is None


def test_mock_z_requires_home_and_enforces_range():
    device = MockLeadshineZ()
    device.homed = False
    with pytest.raises(HardwareError, match="NOT_HOMED"):
        device.move_endpoint(.1)
    device.home()
    device.move_endpoint(.1)
    assert device.read_position() == pytest.approx(.1)
    with pytest.raises(HardwareError, match="SOFT_LIMIT"):
        device.move_endpoint(.32)


def test_device_lock_rejects_second_owner(tmp_path):
    path = tmp_path / "can.lock"
    first = DeviceLock(path, "first")
    first.acquire()
    try:
        with pytest.raises(HardwareError, match="DEVICE_LOCKED"):
            DeviceLock(path, "second").acquire()
    finally:
        first.release()
    assert not path.exists()


def test_device_lock_reclaims_a_well_formed_dead_owner_pid(tmp_path):
    path = tmp_path / "can.lock"
    path.write_text("pid=999999999 owner=interrupted_bridge\n", encoding="utf-8")

    lock = DeviceLock(path, "replacement")
    lock.acquire()
    try:
        assert "owner=replacement" in path.read_text(encoding="utf-8")
    finally:
        lock.release()


def test_live_z_health_is_read_from_injected_writer_without_serial():
    writer = FakeLiftWriter(None, home_complete=True)
    axis = LeadshineZInterface(
        live_z_config(), "config/hardware_interface.yaml",
        writer_factory=lambda _args: writer,
    )
    axis.open()
    try:
        status = axis.refresh_status()
        assert writer.opened
        assert status["online"]
        assert status["fresh"]
        assert status["home_complete"]
        assert status["drive_home_complete"]
        # A retained drive bit cannot authorize a new bridge process to feed.
        assert not status["homed"]
        assert not status["fault"]
        assert axis.read_position() == pytest.approx(0.0)
    finally:
        axis.close()
    assert writer.closed


def test_live_z_endpoint_uses_pr_and_releases_force_with_injected_writer():
    writer = FakeLiftWriter(None, home_complete=True)
    axis = LeadshineZInterface(
        live_z_config(), "config/hardware_interface.yaml",
        writer_factory=lambda _args: writer,
    )
    axis.open()
    axis.home()
    writer.single_writes.clear()
    writer.pr_values.clear()
    result = axis.move_endpoint(0.1)
    assert result["actual_position_m"] == pytest.approx(0.1, abs=1e-6)
    assert len(writer.pr_values) == 1
    assert writer.single_writes.count((0x6002, 0x0010)) == 1
    assert writer.single_writes[0] == (0x000F, 1)
    assert writer.single_writes[-1] == (0x000F, 0)
    assert writer.stop_count == 0
    axis.close()


def test_live_z_cancel_stops_pr_and_releases_force_with_injected_writer():
    writer = FakeLiftWriter(None, home_complete=True, follow_endpoint=False)
    axis = LeadshineZInterface(
        live_z_config(), "config/hardware_interface.yaml",
        writer_factory=lambda _args: writer,
    )
    calls = 0

    def cancel_after_trigger():
        nonlocal calls
        calls += 1
        return calls > 1

    axis.open()
    axis.home()
    writer.single_writes.clear()
    writer.pr_values.clear()
    with pytest.raises(HardwareError, match="CANCELED"):
        axis.move_endpoint(0.1, cancel_event=cancel_after_trigger)
    assert writer.single_writes.count((0x6002, 0x0010)) == 1
    assert writer.single_writes.count((0x6002, 0x0040)) == 1
    assert writer.single_writes[-1] == (0x000F, 0)
    axis.close()


def test_live_z_home_is_explicit_and_checks_origin_input_injected_writer():
    writer = FakeLiftWriter(None, home_complete=False)
    axis = LeadshineZInterface(
        live_z_config(), "config/hardware_interface.yaml",
        writer_factory=lambda _args: writer,
    )
    axis.open()
    result = axis.home()
    assert result["position_m"] == pytest.approx(0.0)
    assert (0x600A, 0x0005) in writer.single_writes
    assert writer.single_writes.count((0x6002, 0x0020)) == 1
    assert writer.single_writes[-1] == (0x000F, 0)
    assert axis.status()["homed"]


def test_live_z_home_confirms_zero_after_force_release_settles():
    writer = FakeLiftWriter(
        None,
        home_complete=False,
        home_position_before_release=411,
    )
    axis = LeadshineZInterface(
        live_z_config(), "config/hardware_interface.yaml",
        writer_factory=lambda _args: writer,
        sleep=lambda _seconds: None,
    )
    axis.open()
    result = axis.home()

    assert result["position_counts"] == 20
    assert result["confirmation_samples"] == 3
    assert axis.status()["homed"]
    axis.close()


def test_live_z_home_remains_session_valid_when_force_release_clears_drive_bit():
    writer = FakeLiftWriter(
        None,
        home_complete=False,
        home_bit_clears_after_release=True,
    )
    axis = LeadshineZInterface(
        live_z_config(), "config/hardware_interface.yaml",
        writer_factory=lambda _args: writer,
        sleep=lambda _seconds: None,
    )
    axis.open()
    axis.home()

    status = axis.status()
    assert not status["drive_home_complete"]
    assert status["homed"]
    # A session-verified home permits a later PR endpoint even though the
    # driver's volatile home-complete status has cleared.
    axis.move_endpoint(0.1)
    axis.close()
