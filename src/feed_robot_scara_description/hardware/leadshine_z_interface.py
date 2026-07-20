"""Safe Leadshine CL2C RS485 adapter for the upper-arm-1 Z axis.

The live implementation intentionally reuses :class:`UpperArm1LiftWriter`
from the previously validated player.  In particular, that writer sends every
PR register with Modbus function ``0x06`` and applies the required inter-frame
gap.  This module adds the safety ownership that a trajectory action needs:

* measured health, fault, and drive-reported home-complete state;
* an explicit (never automatic) origin-home operation;
* cancellable/timeout-bounded PR endpoint motion; and
* stop + ``release_force`` cleanup on every endpoint/home exit path.

There is deliberately no serial import at module import time.  Tests inject a
small fake writer, and production code can only open a port through the bridge
after all of its explicit hardware gates have passed.
"""

from __future__ import annotations

import math
import threading
import time
from types import SimpleNamespace
from typing import Any, Callable

from hardware_errors import HardwareError, require

Z_JOINT = "upper_arm_1_z_joint"
POSITION_SCALE = -1000000.0
POSITION_OFFSET = 20.0

# CL2C Modbus registers.  The values and home-bit interpretation match the
# existing ``home_upper_arm1_z_rs485.py`` and ``play_upper_arm1_smooth_hardware.py``
# tools; this file intentionally does not create another wire protocol.
STATUS_REGISTER = 0x1003
FAULT_REGISTER = 0x2203
FORCE_ENABLE_REGISTER = 0x000F
TRIGGER_REGISTER = 0x6002
HOME_MODE_REGISTER = 0x600A
HOME_HIGH_SPEED_REGISTER = 0x600F
HOME_LOW_SPEED_REGISTER = 0x6010
HOME_ACCEL_REGISTER = 0x6011
HOME_DECEL_REGISTER = 0x6012
HOME_OVERTRAVEL_REGISTER = 0x6015
WARNING_REGISTER = 0x601D
MOTOR_POSITION_REGISTER = 0x602C

HOME_COMPLETE_BIT = 1 << 6
FAULT_BIT = 1 << 0
IO_FUNCTION_REGISTERS = (0x0145, 0x0147, 0x0149, 0x014B, 0x014D, 0x014F, 0x0151)
ORIGIN_SIGNAL_FUNCTION = 0x27
POSITIVE_LIMIT_FUNCTION = 0x25
NEGATIVE_LIMIT_FUNCTION = 0x26


def source_to_counts(position_m: float) -> int:
    """Map robot +Z metres to the already verified CL2C raw count convention."""
    return int(round(float(position_m) * POSITION_SCALE + POSITION_OFFSET))


def counts_to_source(counts: int) -> float:
    """Map CL2C raw counts to robot +Z metres."""
    return (float(counts) - POSITION_OFFSET) / POSITION_SCALE


def _cancel_requested(cancel_requested: Any) -> bool:
    """Accept a callable, ``threading.Event``, or ``None`` cancellation source."""
    if cancel_requested is None:
        return False
    if callable(cancel_requested):
        return bool(cancel_requested())
    is_set = getattr(cancel_requested, "is_set", None)
    if callable(is_set):
        return bool(is_set())
    return bool(cancel_requested)


def _merged_cancel_source(cancel_requested: Any, cancel_event: Any) -> Any:
    """Combine the old callback spelling and the bridge's Event spelling."""
    if cancel_requested is None:
        return cancel_event
    if cancel_event is None:
        return cancel_requested
    return lambda: _cancel_requested(cancel_requested) or _cancel_requested(cancel_event)


class MockLeadshineZ:
    """Deterministic no-I/O PR endpoint interface used by tests and RViz mock mode."""

    def __init__(self, lower_m: float = 0.0, upper_m: float = 0.31):
        self.position_m = 0.0
        self.lower_m = float(lower_m)
        self.upper_m = float(upper_m)
        self.homed = True
        self.online = True
        self.fault = False
        self.last_target_counts = source_to_counts(0.0)
        self.last_error = ""
        self.motion_active = False

    def status(self) -> dict:
        return {
            "online": self.online,
            "fresh": self.online,
            "fault": self.fault,
            "fault_code": 0x0001 if self.fault else 0,
            "homed": self.homed and not self.fault,
            "home_complete": self.homed and not self.fault,
            "enabled": self.motion_active,
            "running": self.motion_active,
            "last_error": self.last_error,
        }

    def refresh_status(self) -> dict:
        return self.status()

    def read_position(self) -> float:
        require(self.online, "COMMUNICATION_ERROR", "mock RS485 offline")
        require(not self.fault, "DRIVER_FAULT", "mock RS485 fault")
        return self.position_m

    def move_endpoint(
        self,
        position_m: float,
        cancel_event: Any = None,
        *,
        cancel_requested: Any = None,
        timeout_s: float | None = None,
        label: str = "mock Z endpoint",
    ) -> dict:
        del timeout_s, label
        require(self.online, "COMMUNICATION_ERROR", "mock RS485 offline")
        require(not self.fault, "DRIVER_FAULT", "mock RS485 fault")
        require(self.homed, "NOT_HOMED", "Z axis must be homed")
        if _cancel_requested(_merged_cancel_source(cancel_requested, cancel_event)):
            raise HardwareError("CANCELED", "before mock Z endpoint command")
        if not self.lower_m <= position_m <= self.upper_m:
            raise HardwareError("SOFT_LIMIT", f"Z target {position_m:.6f} m")
        self.motion_active = True
        try:
            self.last_target_counts = source_to_counts(position_m)
            self.position_m = float(position_m)
            return {
                "target_counts": self.last_target_counts,
                "actual_counts": self.last_target_counts,
                "actual_position_m": self.position_m,
                "confirmation_samples": 1,
            }
        finally:
            self.motion_active = False

    def home(
        self,
        timeout_s: float | None = None,
        cancel_event: Any = None,
        *,
        cancel_requested: Any = None,
        **_unused: Any,
    ) -> dict:
        del timeout_s
        if _cancel_requested(_merged_cancel_source(cancel_requested, cancel_event)):
            raise HardwareError("CANCELED", "before mock Z home")
        require(self.online, "COMMUNICATION_ERROR", "mock RS485 offline")
        require(not self.fault, "DRIVER_FAULT", "mock RS485 fault")
        self.position_m = 0.0
        self.last_target_counts = source_to_counts(0.0)
        self.homed = True
        return {"position_counts": self.last_target_counts, "position_m": self.position_m}

    def close(self) -> None:
        self.motion_active = False

    def safe_stop(self) -> None:
        self.motion_active = False

    def release_force(self) -> None:
        self.motion_active = False


class LeadshineZInterface:
    """Live CL2C PR adapter with explicit ownership and safe exit behaviour.

    ``writer_factory`` is a test seam.  The default factory is only imported
    when :meth:`open` is explicitly called by the bridge's live-I/O path.
    ``clock`` and ``sleep`` make cancellation and timeout tests deterministic
    without importing or opening pyserial.
    """

    def __init__(
        self,
        config: dict,
        hardware_config: str,
        *,
        writer_factory: Callable[[SimpleNamespace], Any] | None = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ):
        self.config = dict(config)
        self.hardware_config = hardware_config
        self.writer = None
        self._writer_factory = writer_factory
        self._clock = clock
        self._sleep = sleep
        self._io_lock = threading.RLock()
        # ``homed`` is deliberately a bridge-session authorization, not a
        # copy of a possibly stale drive status bit.  It becomes true only
        # after this process's explicit ``home()`` call succeeds and verifies
        # the configured zero position.
        self.homed = False
        self.drive_home_complete = False
        self.fault = False
        self.last_error = ""
        self.last_cleanup_error = ""
        self.last_health: dict[str, Any] = {}
        self.motion_active = False
        self._force_owned = False

        self.lower_m = float(self.config.get("lower_m", 0.0))
        self.upper_m = float(self.config.get("upper_m", 0.31))
        self.position_scale = float(self.config.get("position_scale", POSITION_SCALE))
        self.position_offset = float(self.config.get("position_offset", POSITION_OFFSET))
        require(self.lower_m <= self.upper_m, "CONFIGURATION_ERROR", "invalid Z range")
        require(
            math.isclose(self.position_scale, POSITION_SCALE, abs_tol=1e-9)
            and math.isclose(self.position_offset, POSITION_OFFSET, abs_tol=1e-9),
            "CONFIGURATION_ERROR",
            "upper_arm_1_z_joint must retain scale=-1000000 and offset=20",
        )

    def _writer_args(self) -> SimpleNamespace:
        return SimpleNamespace(
            enable_bus=True,
            hardware_config=self.hardware_config,
            lift_port=str(self.config["port"]),
            lift_frame_gap=float(self.config.get("frame_gap_s", 0.03)),
            lift_play_speed_rpm=int(self.config.get("speed_rpm", 600)),
            lift_play_accel_ms_per_1000rpm=int(self.config.get("accel_ms_per_1000rpm", 50)),
            lift_play_decel_ms_per_1000rpm=int(self.config.get("decel_ms_per_1000rpm", 50)),
            lift_arrival_tolerance_pulses=int(self.config.get("arrival_tolerance_pulses", 200)),
            lift_arrival_timeout=float(self.config.get("motion_timeout_s", 30.0)),
            lift_arrival_poll=float(self.config.get("arrival_poll_s", 0.10)),
        )

    def _new_writer(self) -> Any:
        args = self._writer_args()
        if self._writer_factory is not None:
            return self._writer_factory(args)
        # This is intentionally local: importing this module never imports
        # pyserial, and no port opens until the bridge explicitly calls open().
        from play_upper_arm1_smooth_hardware import UpperArm1LiftWriter

        return UpperArm1LiftWriter(args)

    @staticmethod
    def _communication_error(exc: Exception, context: str) -> HardwareError:
        if isinstance(exc, HardwareError):
            return exc
        return HardwareError("COMMUNICATION_ERROR", f"{context}: {exc}")

    def open(self) -> None:
        """Open the explicitly authorised live writer; never called automatically."""
        with self._io_lock:
            if self.writer is not None:
                return
            writer = self._new_writer()
            try:
                writer.open()
            except Exception as exc:
                try:
                    writer.close()
                except Exception:
                    pass
                raise self._communication_error(exc, "RS485 open") from exc
            self.writer = writer
            # A drive may retain home-complete across a host restart.  Read it
            # for diagnostics, but reset the bridge-local authorization so a
            # fresh home/verify is mandatory before every feed run.
            self.homed = False
            self.drive_home_complete = False
            try:
                self._read_health_locked()
            except HardwareError:
                self.close()
                raise

    def close(self) -> None:
        """Release software force ownership before closing an opened writer."""
        with self._io_lock:
            self._release_force_locked()
            writer, self.writer = self.writer, None
            self.motion_active = False
            self.homed = False
            self.drive_home_complete = False
            if writer is not None:
                try:
                    writer.close()
                except Exception as exc:
                    self.last_error = f"COMMUNICATION_ERROR: RS485 close: {exc}"

    def _require_writer_locked(self) -> Any:
        require(self.writer is not None, "COMMUNICATION_ERROR", "RS485 interface is not open")
        return self.writer

    def _read_health_locked(self) -> dict:
        writer = self._require_writer_locked()
        try:
            status_word = int(writer.read_registers(STATUS_REGISTER, 1)[0])
            fault_code = int(writer.read_registers(FAULT_REGISTER, 1)[0])
        except Exception as exc:
            raise self._communication_error(exc, "RS485 health read") from exc
        fault = bool(status_word & FAULT_BIT) or fault_code != 0
        health = {
            "online": True,
            "fresh": True,
            "status_word": status_word,
            "fault": fault,
            "fault_code": fault_code,
            "enabled": bool(status_word & (1 << 1)),
            "running": bool(status_word & (1 << 2)),
            "command_complete": bool(status_word & (1 << 4)),
            "path_complete": bool(status_word & (1 << 5)),
            "home_complete": bool(status_word & HOME_COMPLETE_BIT),
        }
        self.drive_home_complete = bool(health["home_complete"])
        # On the deployed CL2C, releasing this process's software force
        # enable after a completed origin search clears the transient
        # home-complete status bit.  ``self.homed`` is therefore deliberately
        # a session authorization established by ``home()`` after both the
        # pre-release home indication and post-release zero-position checks;
        # it must not be erased merely because this volatile bit clears.
        if fault:
            self.homed = False
        health["drive_home_complete"] = self.drive_home_complete
        health["homed"] = bool(self.homed and not fault)
        self.fault = fault
        self.last_health = dict(health)
        self.last_error = ""
        return health

    def status(self) -> dict:
        """Return a fresh drive health snapshot; never manufacture data on failure."""
        with self._io_lock:
            if self.writer is None:
                return {
                    "online": False,
                    "fresh": False,
                    "fault": self.fault,
                    "fault_code": None,
                    "homed": False,
                    "home_complete": False,
                    "drive_home_complete": False,
                    "last_error": self.last_error,
                }
            try:
                health = self._read_health_locked()
            except HardwareError as exc:
                self.last_error = str(exc)
                # A stale previous home state must never make a failed read look
                # safe/ready to the bridge.
                return {
                    "online": False,
                    "fresh": False,
                    "fault": self.fault,
                    "fault_code": None,
                    "homed": False,
                    "home_complete": False,
                    "drive_home_complete": False,
                    "last_error": self.last_error,
                }
            health["last_error"] = self.last_error
            return health

    def refresh_status(self) -> dict:
        """Explicit name for callers that require a newly read status snapshot."""
        return self.status()

    def read_position(self) -> float:
        """Read a fresh actual position only after a successful health read."""
        with self._io_lock:
            health = self._read_health_locked()
            require(not health["fault"], "DRIVER_FAULT", f"Z fault 0x{health['fault_code']:04X}")
            try:
                counts = int(self._require_writer_locked().read_position_counts())
            except Exception as exc:
                raise self._communication_error(exc, "RS485 position read") from exc
            return counts_to_source(counts)

    def _assert_force_locked(self) -> None:
        writer = self._require_writer_locked()
        # Set ownership before I/O.  A response may be lost after the CL2C has
        # accepted 0x000F=1; cleanup must then still attempt 0x000F=0.
        self._force_owned = True
        try:
            writer.enable_force()
        except Exception as exc:
            raise self._communication_error(exc, "assert RS485 software force enable") from exc

    def _release_force_locked(self) -> None:
        """Return only software enable ownership; this is not a physical brake."""
        if not self._force_owned:
            return
        self._force_owned = False
        if self.writer is None:
            return
        try:
            if bool(getattr(self.writer, "force_enabled", False)):
                self.writer.release_force()
            else:
                # UpperArm1LiftWriter's release helper intentionally does
                # nothing when its local flag is false.  On an uncertain
                # enable-write acknowledgement, directly send the same 0x06
                # force-release register write rather than trusting that flag.
                self.writer.write_single(FORCE_ENABLE_REGISTER, 0)
        except Exception as exc:
            self.last_cleanup_error = f"release_force failed: {exc}"
            self.last_error = f"COMMUNICATION_ERROR: {self.last_cleanup_error}"

    def _stop_motion_locked(self) -> None:
        """Request the documented CL2C stop trigger before releasing force."""
        if not self.motion_active or self.writer is None:
            return
        try:
            self.writer.write_single(TRIGGER_REGISTER, 0x0040)
        except Exception as exc:
            self.last_cleanup_error = f"stop trigger failed: {exc}"
        finally:
            self.motion_active = False

    def _cleanup_motion_locked(self, *, stop: bool) -> str:
        self.last_cleanup_error = ""
        if stop:
            self._stop_motion_locked()
        self.motion_active = False
        self._release_force_locked()
        return self.last_cleanup_error

    def safe_stop(self) -> None:
        """Best-effort stop followed by release of this process's force-enable."""
        with self._io_lock:
            self._cleanup_motion_locked(stop=True)

    def release_force(self) -> None:
        """Release only this process's software force-enable ownership."""
        with self._io_lock:
            self._release_force_locked()

    def _raise_after_cleanup_locked(self, error: HardwareError, *, stop: bool) -> None:
        cleanup_error = self._cleanup_motion_locked(stop=stop)
        if cleanup_error:
            raise HardwareError(error.code, f"{error.detail}; cleanup: {cleanup_error}") from error
        raise error

    def _validate_target(self, position_m: float) -> float:
        target = float(position_m)
        if not self.lower_m <= target <= self.upper_m:
            raise HardwareError("SOFT_LIMIT", f"Z target {target:.6f} m")
        return target

    def _endpoint_values(self, target_counts: int) -> tuple[int, ...]:
        target_u32 = int(target_counts) & 0xFFFFFFFF
        return (
            0x0001,
            (target_u32 >> 16) & 0xFFFF,
            target_u32 & 0xFFFF,
            int(self.config.get("speed_rpm", 600)),
            int(self.config.get("accel_ms_per_1000rpm", 50)),
            int(self.config.get("decel_ms_per_1000rpm", 50)),
            0,
            0,
        )

    def _write_endpoint_locked(self, target_counts: int) -> None:
        writer = self._require_writer_locked()
        try:
            # ``write_pr_registers`` in UpperArm1LiftWriter deliberately sends
            # eight individual 0x06 writes, never a 0x10 batch frame.
            writer.write_pr_registers(self._endpoint_values(target_counts))
            writer.write_single(TRIGGER_REGISTER, 0x0010)
        except Exception as exc:
            raise self._communication_error(exc, "write Z PR endpoint") from exc

    def _wait_for_endpoint_locked(
        self,
        target_counts: int,
        *,
        timeout_s: float,
        cancel_requested: Any,
    ) -> dict:
        tolerance = int(self.config.get("arrival_tolerance_pulses", 200))
        confirmations_needed = int(self.config.get("arrival_confirmation_count", 3))
        poll_s = float(self.config.get("arrival_poll_s", 0.10))
        require(timeout_s > 0.0, "CONFIGURATION_ERROR", "Z endpoint timeout must be positive")
        require(tolerance >= 0, "CONFIGURATION_ERROR", "Z arrival tolerance must be non-negative")
        require(confirmations_needed >= 1, "CONFIGURATION_ERROR", "Z confirmation count must be positive")
        require(poll_s > 0.0, "CONFIGURATION_ERROR", "Z arrival poll must be positive")

        deadline = self._clock() + timeout_s
        stable_samples = 0
        last_counts: int | None = None
        while self._clock() <= deadline:
            if _cancel_requested(cancel_requested):
                raise HardwareError("CANCELED", "during Z endpoint confirmation")
            health = self._read_health_locked()
            if health["fault"]:
                raise HardwareError("DRIVER_FAULT", f"Z fault 0x{health['fault_code']:04X}")
            try:
                last_counts = int(self._require_writer_locked().read_position_counts())
            except Exception as exc:
                raise self._communication_error(exc, "RS485 endpoint position read") from exc
            if abs(last_counts - target_counts) <= tolerance:
                stable_samples += 1
                if stable_samples >= confirmations_needed:
                    return {
                        "target_counts": target_counts,
                        "actual_counts": last_counts,
                        "actual_position_m": counts_to_source(last_counts),
                        "confirmation_samples": stable_samples,
                    }
            else:
                stable_samples = 0
            self._sleep(poll_s)
        raise HardwareError(
            "MOTION_TIMEOUT",
            f"Z endpoint target={target_counts}, last={last_counts}, timeout={timeout_s:.3f}s",
        )

    def move_endpoint(
        self,
        position_m: float,
        cancel_event: Any = None,
        *,
        cancel_requested: Any = None,
        timeout_s: float | None = None,
        label: str = "hardware bridge Z endpoint",
    ) -> dict:
        """Run one absolute PR endpoint command with cancellation and cleanup.

        This operation is synchronous by design: the caller receives success
        only after fresh drive position feedback is within tolerance for the
        configured number of samples.  Any cancel, timeout, fault, or
        communication failure requests the CL2C stop trigger and releases
        software force-enable before returning an error.
        """
        del label  # retained for compatibility with the prior player API.
        cancel_source = _merged_cancel_source(cancel_requested, cancel_event)
        with self._io_lock:
            self.last_cleanup_error = ""
            self._validate_target(position_m)
            if _cancel_requested(cancel_source):
                raise HardwareError("CANCELED", "before Z endpoint command")
            try:
                health = self._read_health_locked()
                require(not health["fault"], "DRIVER_FAULT", f"Z fault 0x{health['fault_code']:04X}")
                require(
                    self.homed,
                    "NOT_HOMED",
                    "this bridge session has not completed Z home/verify",
                )
                # A fresh actual read immediately before the trigger prevents
                # using a stale status packet as motion-start evidence.
                self.read_position()
                target_counts = source_to_counts(position_m)
                self._assert_force_locked()
                # Treat a partially acknowledged PR write as potentially live:
                # if the trigger frame was transmitted but its response was
                # lost, cleanup must still issue the stop trigger.
                self.motion_active = True
                self._write_endpoint_locked(target_counts)
                result = self._wait_for_endpoint_locked(
                    target_counts,
                    timeout_s=float(
                        self.config.get("motion_timeout_s", 30.0)
                        if timeout_s is None else timeout_s
                    ),
                    cancel_requested=cancel_source,
                )
            except HardwareError as exc:
                self._raise_after_cleanup_locked(exc, stop=self.motion_active)
            except Exception as exc:
                error = self._communication_error(exc, "Z endpoint")
                self._raise_after_cleanup_locked(error, stop=self.motion_active)
            else:
                self._cleanup_motion_locked(stop=False)
                return result

    @staticmethod
    def _home_mode_value(home_source: str, direction: str) -> int:
        value = 1 if direction == "positive" else 0
        if home_source == "origin":
            value |= 1 << 2
        return value

    @staticmethod
    def _expected_input_function(home_source: str, direction: str) -> int:
        if home_source == "origin":
            return ORIGIN_SIGNAL_FUNCTION
        return POSITIVE_LIMIT_FUNCTION if direction == "positive" else NEGATIVE_LIMIT_FUNCTION

    def _verify_home_input_locked(self, home_source: str, direction: str) -> None:
        writer = self._require_writer_locked()
        expected = self._expected_input_function(home_source, direction)
        try:
            configured = {
                int(writer.read_registers(register, 1)[0]) & 0x7F
                for register in IO_FUNCTION_REGISTERS
            }
        except Exception as exc:
            raise self._communication_error(exc, "read Z home input mapping") from exc
        if expected not in configured:
            raise HardwareError(
                "HOME_INPUT_UNCONFIGURED",
                f"requested {home_source}/{direction}; expected DI function 0x{expected:02X}",
            )

    def _start_home_locked(self, home_source: str, direction: str) -> None:
        writer = self._require_writer_locked()
        try:
            writer.write_single(HOME_MODE_REGISTER, self._home_mode_value(home_source, direction))
            writer.write_single(HOME_HIGH_SPEED_REGISTER, int(self.config.get("home_high_speed_rpm", 30)))
            writer.write_single(HOME_LOW_SPEED_REGISTER, int(self.config.get("home_low_speed_rpm", 10)))
            writer.write_single(HOME_ACCEL_REGISTER, int(self.config.get("home_accel_ms_per_1000rpm", 1000)))
            writer.write_single(HOME_DECEL_REGISTER, int(self.config.get("home_decel_ms_per_1000rpm", 1000)))
            writer.write_single(HOME_OVERTRAVEL_REGISTER, int(self.config.get("home_overtravel_tenths_rev", 500)))
            writer.write_single(TRIGGER_REGISTER, 0x0020)
        except Exception as exc:
            raise self._communication_error(exc, "start Z home") from exc

    def _wait_for_home_locked(
        self,
        *,
        timeout_s: float,
        cancel_requested: Any,
    ) -> dict:
        poll_s = float(self.config.get("home_poll_s", 0.10))
        require(timeout_s > 0.0, "CONFIGURATION_ERROR", "Z home timeout must be positive")
        require(poll_s > 0.0, "CONFIGURATION_ERROR", "Z home poll must be positive")
        deadline = self._clock() + timeout_s
        last_warning = None
        while self._clock() <= deadline:
            if _cancel_requested(cancel_requested):
                raise HardwareError("CANCELED", "during Z homing")
            health = self._read_health_locked()
            if health["fault"]:
                raise HardwareError("DRIVER_FAULT", f"Z fault 0x{health['fault_code']:04X}")
            try:
                last_warning = int(self._require_writer_locked().read_registers(WARNING_REGISTER, 1)[0])
            except Exception as exc:
                raise self._communication_error(exc, "read Z home warning") from exc
            if last_warning in (0x0100, 0x0102):
                raise HardwareError("HOME_FAILED", f"Z PR warning 0x{last_warning:04X}")
            if health["home_complete"]:
                try:
                    counts = int(self._require_writer_locked().read_position_counts())
                except Exception as exc:
                    raise self._communication_error(exc, "read Z home position") from exc
                # The CL2C can raise its home-complete bit while force enable
                # is still asserted and before the physical brake/axis has
                # settled.  Final zero validation belongs after the caller
                # releases its software force ownership.
                return {"position_counts": counts, "position_m": counts_to_source(counts)}
            self._sleep(poll_s)
        raise HardwareError(
            "MOTION_TIMEOUT",
            f"Z home timed out after {timeout_s:.3f}s; warning={last_warning}",
        )

    def _confirm_home_position_after_release_locked(self) -> dict:
        """
        Confirm a stable zero position after force enable has been released.
        """
        tolerance = int(self.config.get("home_position_tolerance_pulses", 200))
        confirmations_needed = int(
            self.config.get("home_position_confirmation_count", 3)
        )
        settle_s = float(self.config.get("home_post_release_settle_s", 0.30))
        timeout_s = float(self.config.get("home_position_settle_timeout_s", 3.0))
        poll_s = float(self.config.get("home_poll_s", 0.10))
        require(tolerance >= 0, "CONFIGURATION_ERROR", "Z home tolerance must be non-negative")
        require(confirmations_needed >= 1, "CONFIGURATION_ERROR", "Z home confirmation count")
        require(settle_s >= 0.0, "CONFIGURATION_ERROR", "Z home post-release settle")
        require(timeout_s > 0.0, "CONFIGURATION_ERROR", "Z home settle timeout")
        require(poll_s > 0.0, "CONFIGURATION_ERROR", "Z home poll must be positive")

        if settle_s:
            self._sleep(settle_s)
        expected = source_to_counts(0.0)
        deadline = self._clock() + timeout_s
        stable_samples = 0
        last_counts: int | None = None
        while self._clock() <= deadline:
            health = self._read_health_locked()
            require(not health["fault"], "DRIVER_FAULT", f"Z fault 0x{health['fault_code']:04X}")
            # ``_wait_for_home_locked`` already observed home_complete before
            # force release.  The drive clears that volatile bit on some
            # firmware after release, so post-release validation must use the
            # stable physical zero position and fault state instead.
            try:
                last_counts = int(self._require_writer_locked().read_position_counts())
            except Exception as exc:
                raise self._communication_error(exc, "read settled Z home position") from exc
            if abs(last_counts - expected) <= tolerance:
                stable_samples += 1
                if stable_samples >= confirmations_needed:
                    self.homed = True
                    return {
                        "position_counts": last_counts,
                        "position_m": counts_to_source(last_counts),
                        "confirmation_samples": stable_samples,
                    }
            else:
                stable_samples = 0
            self._sleep(poll_s)
        raise HardwareError(
            "HOME_POSITION_MISMATCH",
            f"home={last_counts}, expected={expected}, tolerance={tolerance}",
        )

    def home(
        self,
        timeout_s: float | None = None,
        cancel_event: Any = None,
        *,
        home_source: str | None = None,
        direction: str | None = None,
        cancel_requested: Any = None,
    ) -> dict:
        """Explicitly start and verify a CL2C home cycle; never invoked by ``open``.

        The caller must deliberately select a source/direction, either through
        arguments or corresponding configuration values.  Homing is refused if
        its DI mapping does not match that selection.
        """
        home_source = str(home_source or self.config.get("home_source", ""))
        direction = str(direction or self.config.get("home_direction", ""))
        require(home_source in {"origin", "limit"}, "HOME_CONFIGURATION_MISSING", "home_source")
        require(direction in {"positive", "negative"}, "HOME_CONFIGURATION_MISSING", "direction")
        cancel_source = _merged_cancel_source(cancel_requested, cancel_event)
        if _cancel_requested(cancel_source):
            raise HardwareError("CANCELED", "before Z home")
        with self._io_lock:
            self.last_cleanup_error = ""
            try:
                health = self._read_health_locked()
                require(not health["fault"], "DRIVER_FAULT", f"Z fault 0x{health['fault_code']:04X}")
                self._verify_home_input_locked(home_source, direction)
                self._assert_force_locked()
                # Same conservative rule as PR endpoint motion: an uncertain
                # command-frame acknowledgement is treated as motion-active.
                self.motion_active = True
                self._start_home_locked(home_source, direction)
                self._wait_for_home_locked(
                    timeout_s=float(
                        self.config.get("home_timeout_s", 60.0)
                        if timeout_s is None else timeout_s
                    ),
                    cancel_requested=cancel_source,
                )
            except HardwareError as exc:
                self._raise_after_cleanup_locked(exc, stop=self.motion_active)
            except Exception as exc:
                error = self._communication_error(exc, "Z home")
                self._raise_after_cleanup_locked(error, stop=self.motion_active)
            else:
                self._cleanup_motion_locked(stop=False)
                return self._confirm_home_position_after_release_locked()
