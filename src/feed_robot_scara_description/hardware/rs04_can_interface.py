"""Safe RS04 CAN abstraction used by the upper-arm-1 hardware bridge.

The USB-CAN wire format deliberately comes from
``play_upper_arm1_smooth_hardware.py``.  This module only owns the lifecycle,
safety state, and timing boundary around that proven implementation; it does
not introduce a second RS04 protocol.

There are two deliberately separate paths:

* :meth:`command_positions` sends exactly one three-axis CSP reference batch.
  It never requests motor feedback and has no sleep/retry work, so a caller
  can schedule it at a fixed 100 Hz.
* :meth:`poll_feedback` is a *low-frequency* health/feedback operation.  It
  may block for up to three RS04 parameter reads and must run outside the CSP
  sampling loop.

Construction and all mock tests are I/O-free.  A physical serial port can be
opened only when the caller passes ``allow_real_io=True`` explicitly.
"""

from __future__ import annotations

import math
import struct
import time
from types import SimpleNamespace
from typing import Any

from hardware_errors import HardwareError, require

PLANAR_JOINTS = (
    "upper_arm_1_joint1",
    "upper_arm_1_joint2",
    "upper_arm_1_end_effector_joint",
)
MOTOR_IDS = {
    "upper_arm_1_joint1": 1,
    "upper_arm_1_joint2": 2,
    "upper_arm_1_end_effector_joint": 3,
}
LIMITS = {
    "upper_arm_1_joint1": (-math.pi / 2.0, math.pi / 2.0),
    "upper_arm_1_joint2": (0.0, math.pi),
    "upper_arm_1_end_effector_joint": (-math.pi, 0.0),
}
# These raw targets are intentionally retained for compatibility with the
# previously validated home convention.  The live bridge does not command home
# through this interface until a separately reviewed real-home sequence exists.
HOME_RAW_TARGETS = {1: 3.1416, 2: 0.0, 3: 0.0}
HOME_SOURCE_TARGETS = {
    "upper_arm_1_joint1": -math.pi / 2.0,
    "upper_arm_1_joint2": math.pi,
    "upper_arm_1_end_effector_joint": -math.pi / 2.0,
}
POSITION_PARAMETER = 0x7019
# RS04 private protocol fault code.  The vendor manual defines the aggregate
# fault bitfield at 0x3022; 0x3023 is not a readable fault-status parameter
# on the deployed firmware and therefore never acknowledged our read frame.
FAULT_STATUS_PARAMETER = 0x3022
CSP_GAIN_PARAMETERS = {
    "loc_kp": 0x701E,
    "spd_kp": 0x701F,
    "spd_ki": 0x7020,
}


def validate_planar_limits(values: dict[str, float], *, epsilon: float = 0.001) -> None:
    """Reject a non-finite, incomplete, or out-of-range source command."""
    missing = [name for name in PLANAR_JOINTS if name not in values]
    if missing:
        raise HardwareError("UNSUPPORTED_TRAJECTORY", "missing joints: " + ", ".join(missing))
    require(epsilon >= 0.0, "CONFIGURATION_ERROR", "planar limit epsilon must be non-negative")
    for name in PLANAR_JOINTS:
        lower, upper = LIMITS[name]
        value = float(values[name])
        if not math.isfinite(value):
            raise HardwareError("UNSUPPORTED_TRAJECTORY", f"{name} is not finite")
        if value < lower - epsilon or value > upper + epsilon:
            raise HardwareError(
                "SOFT_LIMIT", f"{name}={value:.6f} outside [{lower:.6f}, {upper:.6f}]"
            )


def _copy_planar(values: dict[str, float], *, epsilon: float = 0.001) -> dict[str, float]:
    validate_planar_limits(values, epsilon=epsilon)
    return {name: float(values[name]) for name in PLANAR_JOINTS}


def _validate_csp_gains(gains: dict[str, float]) -> dict[str, float]:
    """Validate the only three loop gains exposed by the tuning workflow."""
    expected = set(CSP_GAIN_PARAMETERS)
    if set(gains) != expected:
        raise HardwareError(
            "CONFIGURATION_ERROR",
            "CSP gains must contain exactly: " + ", ".join(sorted(expected)),
        )
    values = {name: float(gains[name]) for name in CSP_GAIN_PARAMETERS}
    limits = {
        "loc_kp": (1.0, 200.0),
        "spd_kp": (1.0, 100.0),
        "spd_ki": (0.0, 1.0),
    }
    for name, value in values.items():
        lower, upper = limits[name]
        if not math.isfinite(value) or value < lower or value > upper:
            raise HardwareError(
                "CONFIGURATION_ERROR",
                f"{name}={value:.6g} outside safe tuning range [{lower:.6g}, {upper:.6g}]",
            )
    return values


def shortest_source_delta(current: float, target: float) -> float:
    """Return the signed shortest angular source-space delta in [-pi, pi)."""
    return (float(target) - float(current) + math.pi) % (2.0 * math.pi) - math.pi


def source_position_from_feedback(motor: dict[str, Any], raw_position: float) -> float:
    """
    Map one-turn RS04 feedback into the configured source-space interval.

    RS04 ``mechPos`` feedback is a single-turn angle on the deployed drives.
    Depending on which side of its zero crossing the drive is on, the same
    physical angle can therefore be reported as either a small negative value
    or a value close to ``2*pi``.  Commands deliberately retain their exact
    raw reference, but feedback must select the equivalent ``raw +/- 2*pi``
    representation compatible with the joint's finite mechanical range.

    This is a *representation* conversion only.  If none of the equivalent
    one-turn values fits the configured source limits, return the nearest one
    so the normal soft-limit validation still rejects the measurement.
    """
    raw = float(raw_position)
    scale = float(motor["scale"])
    offset = float(motor["offset"])
    lower = motor.get("source_lower")
    upper = motor.get("source_upper")
    candidates = [
        (raw + turns * 2.0 * math.pi - offset) / scale
        for turns in range(-2, 3)
    ]
    if lower is None or upper is None:
        return min(candidates, key=lambda value: abs(value))

    lower = float(lower)
    upper = float(upper)
    epsilon = 0.001
    valid = [
        value for value in candidates if lower - epsilon <= value <= upper + epsilon
    ]
    if valid:
        # A joint range is at most pi, so there can normally be only one valid
        # candidate.  Prefer the one closest to the interval centre at a
        # numerical boundary rather than silently selecting a wrapped path.
        centre = (lower + upper) / 2.0
        return min(valid, key=lambda value: abs(value - centre))

    def distance_to_interval(value: float) -> float:
        return max(lower - value, 0.0, value - upper)

    return min(candidates, key=distance_to_interval)


class MockRs04Can:
    """Deterministic in-memory CAN device; it cannot import or open serial."""

    def __init__(self):
        self.positions = {
            "upper_arm_1_joint1": -math.pi / 2.0,
            "upper_arm_1_joint2": math.pi,
            "upper_arm_1_end_effector_joint": -math.pi / 2.0,
        }
        self.last_command_positions: dict[str, float] | None = None
        self.last_feedback_positions = dict(self.positions)
        self.last_feedback_monotonic = time.monotonic()
        self.homed = True
        self.online = True
        self.fault = False
        self.fault_reason = ""
        self.communication_ok = True
        self.last_error = ""
        self.driver_fault_codes = {name: 0 for name in PLANAR_JOINTS}
        self.max_tracking_error = 0.0
        self.sent_samples = 0
        self.setup_count = 0
        self.disable_count = 0
        self.hold_count = 0
        self.csp_configured = False
        self.drive_enabled = False
        self.safety_stopped = False
        self.csp_gains = {
            1: {"loc_kp": 80.0, "spd_kp": 6.0, "spd_ki": 0.02},
            2: {"loc_kp": 60.0, "spd_kp": 30.0, "spd_ki": 0.02},
            3: {"loc_kp": 30.0, "spd_kp": 5.0, "spd_ki": 0.02},
        }

    def status(self) -> dict[str, Any]:
        return {
            "online": self.online and self.communication_ok,
            "transport_open": self.online,
            "communication_ok": self.communication_ok,
            "fault": self.fault,
            "fault_reason": self.fault_reason,
            "driver_fault_register_supported": True,
            "driver_fault_status_known": True,
            "driver_fault_codes": dict(self.driver_fault_codes),
            "homed": self.homed,
            "csp_configured": self.csp_configured,
            "drive_enabled": self.drive_enabled,
            "safety_stopped": self.safety_stopped,
            "last_error": self.last_error,
            "last_feedback_age_s": max(0.0, time.monotonic() - self.last_feedback_monotonic),
            "consecutive_failures": 0 if self.communication_ok else 1,
            "sent_samples": self.sent_samples,
        }

    def set_online(self, online: bool) -> None:
        self.online = bool(online)
        self.communication_ok = bool(online)
        if not online:
            self.last_error = "mock CAN offline"

    def set_fault(self, reason: str = "mock fault", code: int = 1) -> None:
        self.fault = True
        self.fault_reason = reason
        self.driver_fault_codes[PLANAR_JOINTS[0]] = int(code)
        self.safe_stop(reason)

    def poll_feedback(self) -> dict[str, float]:
        require(self.online, "COMMUNICATION_ERROR", "mock CAN offline")
        require(self.communication_ok, "COMMUNICATION_ERROR", "mock CAN communication failed")
        require(not self.fault, "DRIVER_FAULT", self.fault_reason or "mock CAN fault")
        self.last_feedback_positions = dict(self.positions)
        self.last_feedback_monotonic = time.monotonic()
        self._update_tracking_error(self.last_feedback_positions)
        return dict(self.last_feedback_positions)

    def read_positions(self) -> dict[str, float]:
        """Compatibility alias; callers must not invoke this in the 100 Hz loop."""
        return self.poll_feedback()

    def refresh_feedback(self) -> dict[str, float]:
        """Clear low-rate feedback name used by the bridge worker."""
        return self.poll_feedback()

    def get_last_positions(self, require_fresh: bool = False) -> dict[str, float]:
        if require_fresh:
            require(self.online and self.communication_ok, "STALE_FEEDBACK", "mock CAN offline")
        return dict(self.last_feedback_positions)

    def setup_csp(self, first_positions: dict[str, float]) -> None:
        _copy_planar(first_positions)
        require(self.online, "COMMUNICATION_ERROR", "mock CAN offline")
        require(not self.fault, "DRIVER_FAULT", self.fault_reason or "mock CAN fault")
        self.last_command_positions = _copy_planar(first_positions)
        self.csp_configured = True
        self.drive_enabled = True
        self.safety_stopped = False
        self.setup_count += 1

    def csp_motion_ready(self) -> bool:
        """Mirror the live interface's post-home CSP reuse predicate."""
        return bool(self.csp_configured and self.drive_enabled and not self.safety_stopped)

    def write_csp_gains(self, can_id: int, gains: dict[str, float]) -> dict[str, float]:
        can_id = int(can_id)
        require(can_id in self.csp_gains, "CONFIGURATION_ERROR", f"unknown CAN ID {can_id}")
        validated = _validate_csp_gains(gains)
        self.csp_gains[can_id] = dict(validated)
        return dict(validated)

    def command_positions(self, values: dict[str, float]) -> None:
        """One no-I/O feedback-free 100 Hz CSP sample in mock state."""
        target = _copy_planar(values)
        require(self.online and self.communication_ok, "COMMUNICATION_ERROR", "mock CAN offline")
        require(not self.fault, "DRIVER_FAULT", self.fault_reason or "mock CAN fault")
        require(
            self.csp_configured and self.drive_enabled and not self.safety_stopped,
            "MOTION_DISABLED",
            "CSP is not armed or has been safely stopped",
        )
        self.last_command_positions = target
        self.positions.update(target)
        self.sent_samples += 1

    def _update_tracking_error(self, measured: dict[str, float]) -> None:
        if self.last_command_positions is None:
            return
        error = max(
            abs(measured[name] - self.last_command_positions[name]) for name in PLANAR_JOINTS
        )
        self.max_tracking_error = max(self.max_tracking_error, error)

    def hold_position(self) -> dict[str, float]:
        """Keep the final CSP target asserted; mock implementation sends no I/O."""
        target = self.last_command_positions or self.last_feedback_positions
        require(target is not None, "STALE_FEEDBACK", "no target is available to hold")
        self.hold_count += 1
        return dict(target)

    def safe_stop(self, reason: str = "operator safety stop", *, disable: bool = False) -> None:
        """Stop streaming while retaining the last target unless disable is explicit."""
        if self.last_command_positions is not None:
            self.hold_position()
        self.safety_stopped = True
        if reason:
            self.last_error = reason
        if disable:
            self.disable_drives(reason)

    def disable_drives(self, reason: str = "operator disable") -> None:
        """Model an explicit RS04 type-4 disable action without any I/O."""
        self.drive_enabled = False
        self.csp_configured = False
        self.safety_stopped = True
        self.disable_count += len(PLANAR_JOINTS)
        if reason:
            self.last_error = reason

    def home(self) -> None:
        self.positions = {
            "upper_arm_1_joint1": -math.pi / 2.0,
            "upper_arm_1_joint2": math.pi,
            "upper_arm_1_end_effector_joint": -math.pi / 2.0,
        }
        self.last_feedback_positions = dict(self.positions)
        self.last_feedback_monotonic = time.monotonic()
        self.homed = True

    def home_to_targets(self, timeout_s: float, tolerance: float, cancel_event=None) -> dict[str, float]:
        """Mock host-home confirmation with the same public contract as live CAN."""
        require(timeout_s > 0.0, "UNSUPPORTED_TRAJECTORY", "home timeout must be positive")
        require(tolerance >= 0.0, "UNSUPPORTED_TRAJECTORY", "home tolerance must be non-negative")
        if cancel_event is not None and cancel_event.is_set():
            self.safe_stop("home canceled")
            raise HardwareError("CANCELED", "before mock CAN home")
        self.setup_csp(HOME_SOURCE_TARGETS)
        self.positions.update(HOME_SOURCE_TARGETS)
        confirmed = self.poll_feedback()
        maximum = max(abs(confirmed[name] - HOME_SOURCE_TARGETS[name]) for name in PLANAR_JOINTS)
        if maximum > tolerance:
            raise HardwareError("TRACKING_ERROR", f"mock home maximum error {maximum:.6f}")
        self.homed = True
        self.hold_position()
        return confirmed

    def close(self, *, disable: bool = False) -> None:
        if disable:
            self.disable_drives("mock interface closed")


class Rs04CanInterface:
    """Physical RS04 adapter with a fixed-rate command / low-rate feedback split.

    The object remains inert after construction.  ``open()`` also refuses to
    touch a port unless ``allow_real_io`` was supplied deliberately by the
    hardware bridge after all of its independent safety gates and locks pass.
    """

    def __init__(self, config: dict[str, Any], *, allow_real_io: bool = False):
        self.config = dict(config)
        self.allow_real_io = bool(allow_real_io)
        self.writer = None
        self.core = None
        self.homed = False
        self.max_tracking_error = 0.0
        self.last_command_positions: dict[str, float] | None = None
        self.last_command_monotonic: float | None = None
        self.last_feedback_positions: dict[str, float] | None = None
        self.last_feedback_monotonic: float | None = None
        # Preserve the most recent raw feedback separately from the last
        # *accepted* source positions.  An out-of-range reading must never be
        # published as /joint_states, but it is essential evidence when an
        # operator is deciding whether a mechanism is physically parked.
        self.last_raw_mechpos_rad: dict[str, float] = {}
        # ``loc_ref`` is an unwrapped RS04 reference even though ``mechPos``
        # feedback is one-turn.  Keep the exact branch last written to every
        # drive so a source-space trajectory never changes 2*pi branch merely
        # because its canonical raw conversion is numerically equivalent.
        self.last_command_raw_positions: dict[str, float] = {}
        self.last_observed_source_positions_rad: dict[str, float] = {}
        self.last_error = ""
        self.fault_reason = ""
        self.driver_fault_codes: dict[str, int] = {}
        self.driver_fault_status_known = False
        self.driver_fault_status_source = "unknown"
        self.driver_feedback_modes: dict[str, int] = {}
        # Some deployed RS04 firmware versions answer the documented mechPos
        # query but not the optional 0x3022 fault-code parameter read.  Cache a
        # negative probe for this bridge session so read-only health polling
        # does not repeatedly hammer an unsupported register.  Unknown fault
        # status is still a hard motion interlock in the bridge.
        self._fault_status_supported: bool | None = None
        self.fault_status_read_error = ""
        self._fault = False
        self._communication_ok = False
        self._consecutive_failures = 0
        self._csp_configured = False
        self._drive_enabled = False
        self._safety_stopped = False
        self.sent_samples = 0
        self.last_csp_gains: dict[int, dict[str, float]] = {}

    @property
    def command_frequency_hz(self) -> float:
        return float(self.config.get("command_frequency_hz", 100.0))

    @property
    def feedback_stale_s(self) -> float:
        return float(self.config.get("feedback_stale_s", 0.50))

    @property
    def maximum_consecutive_failures(self) -> int:
        return max(1, int(self.config.get("maximum_consecutive_failures", 3)))

    def open(self, *, allow_real_io: bool | None = None) -> None:
        """Open the USB-CAN serial transport only after an explicit opt-in."""
        if self.writer is not None:
            return
        allowed = self.allow_real_io if allow_real_io is None else bool(allow_real_io)
        require(
            allowed,
            "REAL_IO_DISABLED",
            "Rs04CanInterface.open requires explicit allow_real_io=True",
        )
        try:
            import play_upper_arm1_smooth_hardware as core

            args = SimpleNamespace(
                enable_bus=True,
                port=str(self.config["port"]),
                baudrate=int(self.config.get("baudrate", 921600)),
                frame_gap=float(self.config.get("frame_gap_s", 0.005)),
            )
            writer = core.UsbCanWriter(args)
        except Exception as exc:
            self._record_communication_failure(f"CAN open failed: {exc}")
            raise HardwareError("COMMUNICATION_ERROR", self.last_error) from exc
        self.core = core
        self.writer = writer
        self._communication_ok = False  # only a successful poll proves online.
        self._consecutive_failures = 0
        self._safety_stopped = False
        self.last_error = "awaiting first low-frequency feedback poll"

    def close(self, *, disable: bool = False) -> None:
        """Close the transport; type-4 disable is opt-in, never implicit.

        The drive retains its last CSP reference when ``disable`` is false.
        This is intentional: cancellation/error handling should first hold a
        known target, while a mechanical release is an explicit operator or
        bridge policy decision.
        """
        if self.writer is not None:
            if disable:
                try:
                    self.disable_drives("interface closed")
                except HardwareError:
                    # The handle still must be released after a failed disable.
                    pass
            try:
                self.writer.close()
            finally:
                self.writer = None
        self.core = None
        self._drive_enabled = False
        self._csp_configured = False

    def _feedback_age(self) -> float | None:
        if self.last_feedback_monotonic is None:
            return None
        return max(0.0, time.monotonic() - self.last_feedback_monotonic)

    def _feedback_is_fresh(self) -> bool:
        age = self._feedback_age()
        return age is not None and age <= self.feedback_stale_s

    def status(self) -> dict[str, Any]:
        transport_open = self.writer is not None
        feedback_fresh = self._feedback_is_fresh()
        return {
            "online": transport_open and self._communication_ok and feedback_fresh,
            "transport_open": transport_open,
            "communication_ok": self._communication_ok,
            "feedback_fresh": feedback_fresh,
            "last_feedback_age_s": self._feedback_age(),
            "last_raw_mechpos_rad": dict(self.last_raw_mechpos_rad),
            "last_command_raw_positions": dict(self.last_command_raw_positions),
            "last_observed_source_positions_rad": dict(
                self.last_observed_source_positions_rad
            ),
            "consecutive_failures": self._consecutive_failures,
            "fault": self._fault,
            "fault_reason": self.fault_reason,
            "driver_fault_register_supported": self._fault_status_supported is not False,
            "driver_fault_status_known": self.driver_fault_status_known,
            "driver_fault_status_source": self.driver_fault_status_source,
            "driver_fault_codes": dict(self.driver_fault_codes),
            "driver_feedback_modes": dict(self.driver_feedback_modes),
            "fault_status_read_error": self.fault_status_read_error,
            "homed": self.homed,
            "csp_configured": self._csp_configured,
            "drive_enabled": self._drive_enabled,
            "safety_stopped": self._safety_stopped,
            "last_error": self.last_error,
            "sent_samples": self.sent_samples,
        }

    def _record_communication_success(self) -> None:
        self._communication_ok = True
        self._consecutive_failures = 0
        if not self._fault:
            self.last_error = ""

    def _record_communication_failure(self, detail: str) -> None:
        self._consecutive_failures += 1
        self.last_error = detail
        if self._consecutive_failures >= self.maximum_consecutive_failures:
            self._communication_ok = False
            self._fault = True
            self.fault_reason = detail

    def _require_open(self) -> None:
        require(
            self.writer is not None and self.core is not None,
            "COMMUNICATION_ERROR",
            "CAN interface is not open",
        )

    def write_csp_gains(self, can_id: int, gains: dict[str, float]) -> dict[str, float]:
        """Write the three CSP loop gains without sending a motion reference.

        This method is deliberately outside the 100 Hz streaming path.  The
        caller must already own the bridge I/O lock and keep the motion gate
        closed, so a parameter change can never be interleaved with a move.
        """
        can_id = int(can_id)
        configured_ids = {
            int(value)
            for value in self.config.get(
                "motor_ids", tuple(motor["can_id"] for motor in self.core.MOTORS)
            )
        }
        require(can_id in configured_ids, "CONFIGURATION_ERROR", f"unknown CAN ID {can_id}")
        validated = _validate_csp_gains(gains)
        self._require_open()
        require(not self._fault, "DRIVER_FAULT", self.fault_reason or self.last_error)
        try:
            frames = [
                self.core.parameter_frame(can_id, CSP_GAIN_PARAMETERS[name], _pack_float(value))
                for name, value in validated.items()
            ]
            self.writer.send(frames, setup=True)
        except Exception as exc:
            self._record_communication_failure(f"CSP gain write failed: {exc}")
            raise HardwareError("COMMUNICATION_ERROR", self.last_error) from exc
        self._record_communication_success()
        self.last_csp_gains[can_id] = dict(validated)
        return dict(validated)

    def _read_u32_parameter(self, can_id: int, index: int, timeout: float) -> int | None:
        """Low-rate RS04 uint32 parameter read using the legacy packet format.

        ``UsbCanWriter`` currently exposes only ``read_float``.  This local
        decoder intentionally mirrors its proven framing/parsing behavior for
        the official ``0x3022 fault-code`` unsigned-32-bit register, rather than
        interpreting four status bytes as a float.  It is called only from
        :meth:`poll_feedback`, never from the 100 Hz CSP path.
        """
        if hasattr(self.writer, "read_u32"):
            value = self.writer.read_u32(can_id, index, timeout)
            return None if value is None else int(value)

        serial = getattr(self.writer, "serial", None)
        require(serial is not None, "COMMUNICATION_ERROR", "CAN serial is unavailable")
        try:
            serial.reset_input_buffer()
        except Exception:
            pass
        serial.write(self.core.read_parameter_frame(can_id, index))
        serial.flush()
        if hasattr(self.writer, "frames_sent"):
            self.writer.frames_sent += 1

        deadline = time.monotonic() + float(timeout)
        buffer = bytearray()
        while time.monotonic() < deadline:
            waiting = serial.in_waiting
            if not waiting:
                time.sleep(0.001)
                continue
            buffer.extend(serial.read(waiting))
            while True:
                start = buffer.find(b"AT")
                if start < 0:
                    if len(buffer) > 32:
                        del buffer[:-1]
                    break
                if start:
                    del buffer[:start]
                if len(buffer) < 17:
                    break
                packet = bytes(buffer[:17])
                del buffer[:17]
                if packet[-2:] != b"\r\n":
                    continue
                serial_can_id = struct.unpack(">I", packet[2:6])[0]
                response_can_id = serial_can_id >> 3
                response_motor_id = (response_can_id >> 8) & 0xFFFF
                data = packet[7:15]
                if response_motor_id != int(can_id):
                    continue
                if int.from_bytes(data[0:2], "little") != int(index):
                    continue
                return int.from_bytes(data[4:8], "little", signed=False)
        return None

    def get_last_positions(self, require_fresh: bool = True) -> dict[str, float]:
        """Return cached feedback only; this method never reads the transport."""
        require(self.last_feedback_positions is not None, "STALE_FEEDBACK", "no CAN feedback yet")
        if require_fresh:
            require(self._feedback_is_fresh(), "STALE_FEEDBACK", "CAN feedback is stale")
            require(self._communication_ok, "COMMUNICATION_ERROR", self.last_error)
        return dict(self.last_feedback_positions)

    def poll_feedback(self) -> dict[str, float]:
        """Perform one low-rate three-axis mechPos health poll.

        Do not call this method from the fixed 100 Hz CSP command loop.  A
        bridge timer or dedicated feedback worker should call it at a modest
        rate and the stream should use :meth:`get_last_positions` instead.
        """
        self._require_open()
        # A successful explicit type-4 stop preflight remains valid for this
        # bridge session.  Do not discard it merely because this firmware does
        # not expose an independent fault parameter through type-17 reads.
        if self.driver_fault_status_source != "type2_stop_feedback":
            self.driver_fault_status_known = False
        self.fault_status_read_error = ""
        try:
            positions = {}
            raw_mechpos = {}
            fault_codes = {}
            timeout = float(self.config.get("read_timeout_s", 0.25))
            read_attempts = max(1, int(self.config.get("feedback_read_attempts", 3)))
            retry_delay = max(0.0, float(self.config.get("feedback_retry_delay_s", 0.03)))
            feedback_limit_epsilon = max(
                0.0,
                float(self.config.get("feedback_limit_tolerance_rad", 0.003)),
            )
            for motor in self.core.MOTORS:
                raw = None
                for attempt in range(read_attempts):
                    raw = self.writer.read_float(
                        motor["can_id"], POSITION_PARAMETER, timeout
                    )
                    if raw is not None:
                        break
                    if attempt + 1 < read_attempts and retry_delay:
                        time.sleep(retry_delay)
                if raw is None:
                    raise HardwareError(
                        "COMMUNICATION_ERROR",
                        f"CAN ID {motor['can_id']} mechPos read after {read_attempts} attempts",
                    )
                raw_mechpos[motor["joint"]] = float(raw)
                positions[motor["joint"]] = source_position_from_feedback(motor, raw)
            # Read the documented fault register when this RS04 firmware
            # supports it.  A missing response here must not erase successful
            # mechPos evidence or pretend that the whole CAN transport is
            # offline.  It is deliberately *not* treated as safe: the bridge
            # requires driver_fault_status_known before it authorizes home or
            # trajectory execution.
            if self._fault_status_supported is not False:
                for motor in self.core.MOTORS:
                    fault_code = self._read_u32_parameter(
                        motor["can_id"], FAULT_STATUS_PARAMETER, timeout
                    )
                    if fault_code is None:
                        self._fault_status_supported = False
                        self.fault_status_read_error = (
                            f"CAN ID {motor['can_id']} faultSta read unavailable"
                        )
                        fault_codes = {}
                        break
                    fault_codes[motor["joint"]] = int(fault_code)
                else:
                    self._fault_status_supported = True
                    self.driver_fault_status_known = True
                    self.driver_fault_status_source = "parameter_0x3022"
            else:
                self.fault_status_read_error = (
                    "CAN faultSta read unavailable for this bridge session"
                )
            # A firmware without readable 0x3022 must not erase the explicit
            # type-2 stop-feedback result obtained by the operator-authorized
            # preflight.  Keep that zero/nonzero evidence for health reports
            # until a later supported parameter read supersedes it.
            if (
                self.driver_fault_status_source == "type2_stop_feedback"
                and self._fault_status_supported is False
            ):
                fault_codes = dict(self.driver_fault_codes)
            else:
                self.driver_fault_codes = fault_codes
            self.last_raw_mechpos_rad = raw_mechpos
            self.last_observed_source_positions_rad = dict(positions)
            # The transport succeeded even when the reading cannot be used as
            # a valid robot state.  Keep freshness/online diagnostics honest,
            # while leaving last_feedback_positions untouched until limits
            # have accepted every joint.
            self.last_feedback_monotonic = time.monotonic()
            self._record_communication_success()
            active_faults = {
                name: code for name, code in fault_codes.items() if int(code) != 0
            }
            if active_faults:
                detail = ", ".join(
                    f"{name}=0x{code:08X}" for name, code in active_faults.items()
                )
                self._fault = True
                self.fault_reason = f"RS04 faultSta {detail}"
                raise HardwareError("DRIVER_FAULT", self.fault_reason)
            try:
                validate_planar_limits(positions, epsilon=feedback_limit_epsilon)
            except HardwareError as exc:
                raw_detail = ", ".join(
                    f"{name}={value:+.6f}" for name, value in raw_mechpos.items()
                )
                raise HardwareError(
                    exc.code,
                    f"{exc.detail}; raw_mechPos_rad={{ {raw_detail} }}",
                ) from exc
        except HardwareError as exc:
            if exc.code in ("DRIVER_FAULT", "SOFT_LIMIT"):
                # A well-formed nonzero fault-code (or an out-of-range measured
                # position) proves communication worked; it is not a timeout.
                self._record_communication_success()
            else:
                self._record_communication_failure(str(exc))
            if exc.code == "SOFT_LIMIT":
                self._fault = True
                self.fault_reason = f"FEEDBACK_OUT_OF_RANGE: {exc.detail}"
            if self._fault:
                # A failed feedback poll must never start a second unverified
                # serial write.  Stop software streaming; an explicit caller
                # may later request type-4 disable_drives().
                self._safety_stopped = True
            raise
        except Exception as exc:
            error = HardwareError("COMMUNICATION_ERROR", f"CAN feedback failed: {exc}")
            self._record_communication_failure(str(error))
            if self._fault:
                self._safety_stopped = True
            raise error from exc
        self.last_feedback_positions = _copy_planar(
            positions,
            epsilon=feedback_limit_epsilon,
        )
        self.last_feedback_monotonic = time.monotonic()
        self._record_communication_success()
        self._update_tracking_error(self.last_feedback_positions)
        return dict(self.last_feedback_positions)

    def stop_and_probe_drive_state(self, timeout: float | None = None) -> dict[str, int]:
        """Explicitly stop each RS04 drive and verify type-2 fault feedback.

        This is intentionally separate from read-only health polling and is
        never called at construction, launch, or shutdown.  The caller must
        opt in through the bridge's dedicated safe-stop-preflight service.
        """
        self._require_open()
        require(
            hasattr(self.writer, "stop_and_read_feedback"),
            "COMMUNICATION_ERROR",
            "USB-CAN writer does not support type-2 stop feedback",
        )
        probe_timeout = float(
            timeout if timeout is not None else self.config.get("stop_feedback_timeout_s", 0.25)
        )
        require(probe_timeout > 0.0, "UNSUPPORTED_TRAJECTORY", "invalid stop feedback timeout")
        fault_codes: dict[str, int] = {}
        feedback_modes: dict[str, int] = {}
        try:
            for motor in self.core.MOTORS:
                reply = self.writer.stop_and_read_feedback(motor["can_id"], probe_timeout)
                if reply is None:
                    raise HardwareError(
                        "COMMUNICATION_ERROR",
                        f"CAN ID {motor['can_id']} type-4 stop feedback read",
                    )
                fault_codes[motor["joint"]] = int(reply["fault_code"])
                feedback_modes[motor["joint"]] = int(reply["mode_status"])
        except HardwareError:
            raise
        except Exception as exc:
            raise HardwareError("COMMUNICATION_ERROR", f"CAN stop preflight failed: {exc}") from exc

        self._drive_enabled = False
        self._csp_configured = False
        self._safety_stopped = True
        self.driver_fault_codes = fault_codes
        self.driver_feedback_modes = feedback_modes
        self.driver_fault_status_known = True
        self.driver_fault_status_source = "type2_stop_feedback"
        self._record_communication_success()
        active_faults = {name: code for name, code in fault_codes.items() if code != 0}
        if active_faults:
            detail = ", ".join(
                f"{name}=0x{code:02X}" for name, code in active_faults.items()
            )
            self._fault = True
            self.fault_reason = f"RS04 type-2 fault feedback {detail}"
            self.last_error = self.fault_reason
            raise HardwareError("DRIVER_FAULT", self.fault_reason)
        return dict(fault_codes)

    def read_positions(self) -> dict[str, float]:
        """Compatibility alias for low-rate callers; never use in a CSP loop."""
        return self.poll_feedback()

    def refresh_feedback(self) -> dict[str, float]:
        """Explicit name for bridge low-frequency health workers."""
        return self.poll_feedback()

    def _update_tracking_error(self, measured: dict[str, float]) -> None:
        if self.last_command_positions is None:
            return
        error = max(
            abs(measured[name] - self.last_command_positions[name]) for name in PLANAR_JOINTS
        )
        self.max_tracking_error = max(self.max_tracking_error, error)

    def _continuous_raw_targets(
        self, target: dict[str, float], context: str
    ) -> dict[str, float]:
        """Map source targets onto the nearest already-commanded raw branch.

        For example, ID3 home is source ``-pi/2``.  Depending on the physical
        turn when home was found, its safe RS04 reference can be either ``0``
        or ``2*pi``.  Both are source-equivalent, but writing ``0`` after a
        verified ``2*pi`` reference makes a finite joint take an unintended
        turn.  Preserve the nearest unwrapped branch for every streamed point.
        """
        raw_targets = {}
        period = 2.0 * math.pi
        for motor in self.core.MOTORS:
            name = motor["joint"]
            canonical = self.core.raw_position(motor, target[name], context)
            reference = self.last_command_raw_positions.get(
                name, self.last_raw_mechpos_rad.get(name, canonical)
            )
            raw_targets[name] = canonical + period * round((reference - canonical) / period)
        return raw_targets

    def _loc_ref_frames(self, raw_targets: dict[str, float]) -> list[bytes]:
        """Build exactly one loc_ref write per joint without touching transport."""
        frames = []
        for motor in self.core.MOTORS:
            frames.append(
                self.core.parameter_frame(
                    motor["can_id"],
                    0x7016,
                    _pack_float(raw_targets[motor["joint"]]),
                )
            )
        return frames

    def _setup_csp(
        self,
        first_positions: dict[str, float],
        *,
        raw_targets: dict[str, float] | None = None,
        context: str = "bridge first CSP point",
    ) -> None:
        """Configure CSP once, optionally using nearest-direction raw targets."""
        start = _copy_planar(first_positions)
        self._require_open()
        require(not self._fault, "DRIVER_FAULT", self.fault_reason or self.last_error)
        try:
            configured_raw_targets = {}
            for motor in self.core.MOTORS:
                raw_target = (
                    float(raw_targets[motor["joint"]])
                    if raw_targets is not None
                    else self.core.raw_position(motor, start[motor["joint"]], context)
                )
                configured_raw_targets[motor["joint"]] = raw_target
                self.writer.send(
                    self.core.setup_frames(motor, raw_target, motor["limit_spd"]), setup=True
                )
        except Exception as exc:
            self._record_communication_failure(f"CSP setup failed: {exc}")
            self._fault = True
            self.fault_reason = self.last_error
            self._safety_stopped = True
            raise HardwareError("COMMUNICATION_ERROR", self.last_error) from exc
        self.last_command_positions = start
        self.last_command_raw_positions = configured_raw_targets
        self.last_command_monotonic = time.monotonic()
        self._csp_configured = True
        self._drive_enabled = True
        self._safety_stopped = False

    def setup_csp(self, first_positions: dict[str, float]) -> None:
        """Configure CSP once and preload the first source-space point."""
        self._setup_csp(first_positions)

    def csp_motion_ready(self) -> bool:
        """Whether a previously configured CSP session can accept references.

        A successful CAN home already performs the RS04 disable/mode/speed/
        enable sequence and writes a verified home reference.  Repeating that
        sequence immediately before the first trajectory point is unnecessary
        and, on the deployed drives, can discard the first position stream
        while the drive is transitioning into CSP.  This predicate lets the
        bridge retain that verified session.  It intentionally returns false
        after any safe stop or explicit drive disable.
        """
        return bool(self._csp_configured and self._drive_enabled and not self._safety_stopped)

    def command_positions(self, values: dict[str, float]) -> None:
        """Send a single three-frame CSP batch with no feedback request.

        This is the only method that belongs in the bridge's fixed-rate 100 Hz
        path.  It creates three loc_ref writes and performs one transport
        ``send``; it never calls ``read_float`` or sleeps/retries.
        """
        target = _copy_planar(values)
        self._require_open()
        require(not self._fault, "DRIVER_FAULT", self.fault_reason or self.last_error)
        require(
            self._csp_configured and self._drive_enabled and not self._safety_stopped,
            "MOTION_DISABLED",
            "CSP is not armed or has been safely disabled",
        )
        try:
            raw_targets = self._continuous_raw_targets(target, "bridge CSP stream")
            frames = self._loc_ref_frames(raw_targets)
            # One write/flush for all three axes.  No serial read is permitted
            # here; feedback is intentionally handled by poll_feedback().
            self.writer.send(frames, setup=False)
        except Exception as exc:
            self._record_communication_failure(f"CSP stream write failed: {exc}")
            if self._fault:
                self._safety_stopped = True
            raise HardwareError("COMMUNICATION_ERROR", self.last_error) from exc
        self.last_command_positions = target
        self.last_command_raw_positions = raw_targets
        self.last_command_monotonic = time.monotonic()
        self.sent_samples += 1

    def hold_position(self) -> dict[str, float]:
        """Reassert the last command once, with no feedback read or delay."""
        target = self.last_command_positions or self.last_feedback_positions
        require(target is not None, "STALE_FEEDBACK", "no target is available to hold")
        self._require_open()
        require(not self._fault, "DRIVER_FAULT", self.fault_reason or self.last_error)
        require(
            self._csp_configured and self._drive_enabled,
            "MOTION_DISABLED",
            "CSP is not armed",
        )
        try:
            raw_targets = self._continuous_raw_targets(target, "bridge safety hold")
            self.writer.send(self._loc_ref_frames(raw_targets), setup=False)
        except Exception as exc:
            self._record_communication_failure(f"CAN hold write failed: {exc}")
            if self._fault:
                self._safety_stopped = True
            raise HardwareError("COMMUNICATION_ERROR", self.last_error) from exc
        self.last_command_monotonic = time.monotonic()
        self.last_command_raw_positions = raw_targets
        return dict(target)

    def safe_stop(self, reason: str = "operator safety stop", *, disable: bool = False) -> None:
        """Stop streaming and hold the last target; disable only when explicit."""
        try:
            if (
                self.last_command_positions is not None
                and self.writer is not None
                and self.core is not None
                and self._drive_enabled
                and not self._fault
            ):
                self.hold_position()
        finally:
            # Even if the hold write fails, no later software loop may continue
            # emitting new CSP samples.
            self._safety_stopped = True
            if reason:
                self.last_error = reason
        if disable:
            self.disable_drives(reason)

    def disable_drives(self, reason: str = "operator disable") -> None:
        """Explicit RS04 type-4 disable frame batch for all three drives."""
        self._drive_enabled = False
        self._csp_configured = False
        self._safety_stopped = True
        if reason:
            self.last_error = reason
        if self.writer is None or self.core is None:
            return
        try:
            self.writer.send(
                [self.core.disable_frame(MOTOR_IDS[name]) for name in PLANAR_JOINTS],
                setup=False,
            )
        except Exception as exc:
            self._record_communication_failure(f"CAN explicit disable failed: {exc}")
            raise HardwareError("COMMUNICATION_ERROR", self.last_error) from exc

    def latch_fault(self, reason: str, *, disable: bool = False) -> None:
        """Latch a software fault, hold if possible, and never auto-disable."""
        if not self._fault:
            try:
                self.safe_stop(f"fault: {reason}", disable=False)
            except HardwareError:
                # A failed hold must not erase the higher-priority fault latch.
                pass
        self._fault = True
        self.fault_reason = str(reason)
        self.last_error = str(reason)
        if disable:
            self.disable_drives(f"fault: {reason}")

    @staticmethod
    def _home_error(motor: dict[str, Any], current: float, target: float) -> float:
        """Use the shortest path unless that path escapes a physical soft range."""
        delta = shortest_source_delta(current, target)
        candidate = float(current) + delta
        lower = motor.get("source_lower")
        upper = motor.get("source_upper")
        if lower is not None and upper is not None:
            if candidate < float(lower) - 0.001 or candidate > float(upper) + 0.001:
                # A mathematically equivalent wrap can be mechanically unsafe.
                # The non-wrapping target is the only allowed nearest path in
                # this physical interval.
                delta = float(target) - float(current)
                candidate = float(current) + delta
            require(
                float(lower) - 0.001 <= candidate <= float(upper) + 0.001,
                "SOFT_LIMIT",
                f"home target for {motor['joint']} escapes physical range",
            )
        return delta

    def _nearest_home_targets(
        self,
        current_positions: dict[str, float],
        raw_feedback_positions: dict[str, float] | None = None,
    ) -> tuple[dict[str, float], dict[str, float]]:
        """Calculate source and raw home targets from fresh mechPos feedback.

        Raw targets are calculated as ``current_raw + delta * scale`` rather
        than blindly writing a canonical raw angle.  This retains the nearest
        permitted rotational direction while respecting all source soft limits.
        """
        source_targets = {}
        raw_targets = {}
        for motor in self.core.MOTORS:
            name = motor["joint"]
            current_source = float(current_positions[name])
            canonical_source = HOME_SOURCE_TARGETS[name]
            delta = self._home_error(motor, current_source, canonical_source)
            source_target = current_source + delta
            source_targets[name] = source_target
            # Preserve the literal raw feedback branch when it is available.
            # A one-turn report such as ID3=2*pi-0.71 is source-equivalent to
            # -0.71, but a CSP reference of 0 would make the drive travel the
            # long way around.  Adding the safe source delta to the literal
            # feedback instead yields the nearest equivalent reference 2*pi.
            current_raw = float(
                (raw_feedback_positions or {}).get(
                    name,
                    current_source * float(motor["scale"]) + float(motor["offset"]),
                )
            )
            raw_targets[name] = current_raw + delta * float(motor["scale"])
        _copy_planar(source_targets)
        return source_targets, raw_targets

    def home_to_targets(
        self, timeout_s: float, tolerance: float, cancel_event=None
    ) -> dict[str, float]:
        """Move to the established host-home targets and confirm low-rate feedback.

        This is not a physical limit/ORG homing sequence.  The bridge must call
        it only after its own explicit real-motion gates pass.  No disable is
        issued at completion or on timeout; the final safe action is to hold
        the last accepted CSP target.
        """
        require(timeout_s > 0.0, "UNSUPPORTED_TRAJECTORY", "home timeout must be positive")
        require(tolerance >= 0.0, "UNSUPPORTED_TRAJECTORY", "home tolerance must be non-negative")
        self._require_open()
        if cancel_event is not None and cancel_event.is_set():
            self.safe_stop("home canceled")
            raise HardwareError("CANCELED", "before CAN home")
        # Establishes a real feedback baseline before any home reference write.
        current = self.poll_feedback()
        self.homed = False
        home_targets, raw_targets = self._nearest_home_targets(
            current,
            self.last_raw_mechpos_rad,
        )
        self._setup_csp(
            home_targets,
            raw_targets=raw_targets,
            context="nearest-direction CAN home",
        )
        deadline = time.monotonic() + float(timeout_s)
        period = max(0.02, float(self.config.get("home_feedback_period_s", 0.20)))
        while time.monotonic() <= deadline:
            if cancel_event is not None and cancel_event.is_set():
                self.safe_stop("home canceled")
                raise HardwareError("CANCELED", "during CAN home")
            measured = self.poll_feedback()
            maximum = max(
                abs(self._home_error(
                    next(motor for motor in self.core.MOTORS if motor["joint"] == name),
                    measured[name],
                    HOME_SOURCE_TARGETS[name],
                ))
                for name in PLANAR_JOINTS
            )
            if maximum <= tolerance:
                self.homed = True
                self.hold_position()
                return measured
            time.sleep(min(period, max(0.0, deadline - time.monotonic())))
        self.safe_stop("CAN home timeout")
        raise HardwareError("HOME_TIMEOUT", "host-home targets were not confirmed")


def _pack_float(value: float) -> bytes:
    """Keep struct import local to this protocol-bound serialization point."""
    import struct

    return struct.pack("<f", float(value))
