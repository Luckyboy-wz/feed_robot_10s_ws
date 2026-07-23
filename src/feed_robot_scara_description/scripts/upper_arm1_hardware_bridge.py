#!/usr/bin/python3
"""Safe real-hardware Action bridge for upper_arm_1 CAN + RS485 Z.

This process is the sole owner of the upper-arm-1 USB-CAN and RS485 ports
while it is running.  It has three deliberately separate modes:

* default: no port is opened and no motor command can be generated;
* ``--allow-real-io``: ports may be opened for read-only health feedback;
* ``--allow-real-motion --operator-confirmed``: explicit home and Action
  motion are possible only when the execution YAML and runtime motion gate
  also agree.

Opening a serial port never enables, homes, or moves an axis.  Every live
session starts unhomed and must complete this bridge's explicit Z ORG home
plus CAN host-home verification before an Action is accepted for execution.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

import rclpy
import yaml
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

SCRIPT_DIR = Path(__file__).resolve().parent
SOURCE_ROOT = SCRIPT_DIR.parent if SCRIPT_DIR.name == "scripts" else SCRIPT_DIR
HARDWARE_ROOT = next(
    (path for path in (SOURCE_ROOT / "hardware", SCRIPT_DIR / "hardware") if path.exists()),
    SOURCE_ROOT / "hardware",
)
for item in (str(HARDWARE_ROOT), str(SCRIPT_DIR)):
    if item not in sys.path:
        sys.path.insert(0, item)

from hardware_errors import HardwareError  # noqa: E402
from hardware_lock import DeviceLock  # noqa: E402
from leadshine_z_interface import LeadshineZInterface, MockLeadshineZ, Z_JOINT  # noqa: E402
from rs04_can_interface import (  # noqa: E402
    MockRs04Can,
    PLANAR_JOINTS,
    Rs04CanInterface,
    validate_planar_limits,
)
from trajectory_sampler import (  # noqa: E402
    resample_linear,
    validate_kinematic_envelope,
    validate_trajectory,
)

ALL_JOINTS = (Z_JOINT, *PLANAR_JOINTS)


def resolve_config(path_text: str) -> Path:
    requested = Path(path_text).expanduser()
    candidates = (
        requested,
        Path.cwd() / "src/feed_robot_scara_description" / requested,
        SOURCE_ROOT / requested,
    )
    return next((path for path in candidates if path.exists()), requested)


def _offline_status(detail: str = "hardware I/O is not open") -> dict[str, Any]:
    return {
        "online": False,
        "fresh": False,
        "fault": False,
        "homed": False,
        "last_error": detail,
    }


class UpperArm1HardwareBridge(Node):
    """Own the physical ports and expose only safe, phase-specific Actions."""

    def __init__(self, args):
        super().__init__("upper_arm1_hardware_bridge")
        self.args = args
        config_path = resolve_config(args.config)
        if not config_path.exists():
            raise RuntimeError(f"hardware configuration does not exist: {config_path}")
        with config_path.open(encoding="utf-8") as stream:
            self.config = yaml.safe_load(stream) or {}

        self.plan_only = bool(self.config.get("plan_only", True))
        self.execute_on_hardware = bool(self.config.get("execute_on_hardware", False))
        self.require_operator_confirmation = bool(
            self.config.get("require_operator_confirmation", True)
        )
        self._mock = bool(args.mock)
        self._real_io = bool(args.allow_real_io)
        self._real_motion = bool(args.allow_real_motion)
        self._operator_confirmed = bool(args.operator_confirmed)
        self._safe_stop_preflight_enabled = bool(args.allow_safe_stop_preflight)
        self._validate_runtime_mode()

        # A software motion gate is intentionally false at every process
        # startup.  It never maps directly to a drive enable/disable bit.
        self.motion_enabled = False
        self._motion_gate_deadline: float | None = None
        self._cancel = threading.Event()
        self._safe_stop_complete = threading.Event()
        self._safe_stop_complete.set()
        self._state_lock = threading.RLock()
        self._io_lock = threading.RLock()
        self._active = False
        self._goal_reserved = False
        self._home_in_progress = False
        self._last_error = ""
        self._last_operation = "startup"
        self._csp_gain_results: dict[str, dict[str, Any]] = {}
        self._last_health_monotonic: float | None = None
        self._latest_positions: dict[str, float] = {}
        # Only upper_arm_1 + its Z lift are measured by this bridge.  MoveIt
        # nevertheless needs a complete robot state to collision-check this
        # arm against the body, cages and parked sibling arms.  The declared
        # values below are deliberately labelled *assumed*, never presented
        # as sensor feedback.  Real motion needs a separate explicit operator
        # acknowledgement that the physical passive/uncontrolled axes are at
        # these configured parked values.
        raw_parked = self.config.get("assumed_parked_joint_positions", {})
        if not isinstance(raw_parked, dict):
            raise RuntimeError("assumed_parked_joint_positions must be a mapping")
        self._assumed_parked_joint_positions = {
            str(name): float(value) for name, value in raw_parked.items()
        }
        duplicate_parked = set(self._assumed_parked_joint_positions).intersection(ALL_JOINTS)
        if duplicate_parked:
            raise RuntimeError(
                "assumed_parked_joint_positions must not replace measured joints: "
                + ", ".join(sorted(duplicate_parked))
            )
        non_finite_parked = [
            name
            for name, value in self._assumed_parked_joint_positions.items()
            if not math.isfinite(value)
        ]
        if non_finite_parked:
            raise RuntimeError(
                "assumed_parked_joint_positions contains non-finite values: "
                + ", ".join(sorted(non_finite_parked))
            )
        self._assumed_parked_required = bool(
            self.config.get("require_assumed_parked_joint_confirmation", True)
        )
        self._assumed_parked_confirmed = bool(
            self._mock or args.assumed_parked_joints_confirmed
        )
        self._can_status_cache = _offline_status()
        self._rs485_status_cache = _offline_status()
        # These flags belong to this bridge process, not to stale drive state
        # from an earlier program or power cycle.
        self._can_homed_session = bool(self._mock)
        self._z_homed_session = bool(self._mock)
        self.can_lock: DeviceLock | None = None
        self.rs485_lock: DeviceLock | None = None

        self.can = None
        self.z_axis = None
        if self._mock:
            self.can = MockRs04Can()
            self.z_axis = MockLeadshineZ(
                float(self.config.get("z_safe_min_m", 0.0)),
                float(self.config.get("z_safe_max_m", 0.31)),
            )
        elif self._real_io:
            self._open_live_interfaces()

        self.status_pub = self.create_publisher(
            String, "/feed_robot/upper_arm1/hardware_status", 20
        )
        self.csp_gain_result_pub = self.create_publisher(
            String, "/feed_robot/upper_arm1/csp_gain_result", 10
        )
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 20)
        group = ReentrantCallbackGroup()
        self.action = ActionServer(
            self,
            FollowJointTrajectory,
            "/upper_arm1_hardware_controller/follow_joint_trajectory",
            execute_callback=self._execute,
            goal_callback=self._goal,
            cancel_callback=self._cancel_goal,
            callback_group=group,
        )
        self.motion_service = self.create_service(
            SetBool,
            "/feed_robot/upper_arm1/set_motion_enabled",
            self._set_motion_enabled,
            callback_group=group,
        )
        self.home_service = self.create_service(
            Trigger, "/feed_robot/upper_arm1/home", self._home, callback_group=group
        )
        self.health_service = self.create_service(
            Trigger,
            "/feed_robot/upper_arm1/health_check",
            self._health_check,
            callback_group=group,
        )
        self.stop_service = self.create_service(
            Trigger, "/feed_robot/upper_arm1/stop", self._stop, callback_group=group
        )
        self.safe_stop_preflight_service = self.create_service(
            Trigger,
            "/feed_robot/upper_arm1/safe_stop_preflight",
            self._safe_stop_preflight,
            callback_group=group,
        )
        self.csp_gain_command_sub = self.create_subscription(
            String,
            "/feed_robot/upper_arm1/csp_gain_command",
            self._on_csp_gain_command,
            10,
            callback_group=group,
        )
        self.create_timer(0.20, self._publish_status)
        self.create_timer(
            max(0.10, float(self.config.get("health_poll_period_s", 0.50))),
            self._background_health_refresh,
        )

        if self.can is not None and self.z_axis is not None:
            # This is read-only for both mock and live interfaces.  Failure is
            # represented in status; it does not issue a recovery command.
            self._refresh_hardware_health("startup")

        mode = (
            "MOCK"
            if self._mock
            else "REAL-READ-ONLY" if self._real_io and not self._real_motion
            else "REAL-MOTION-ARMABLE" if self._real_motion
            else "NO-I/O"
        )
        self.get_logger().warn(
            f"Hardware bridge started in {mode} mode; motion_enabled=false; "
            "no home or motor command was sent at startup."
        )

    def _validate_runtime_mode(self) -> None:
        if self._mock and (
            self._real_io
            or self._real_motion
            or self._operator_confirmed
            or self._safe_stop_preflight_enabled
        ):
            raise RuntimeError("SAFETY_REFUSAL mock mode cannot be combined with real-I/O flags")
        if self._real_motion and not self._real_io:
            raise RuntimeError("SAFETY_REFUSAL --allow-real-motion requires --allow-real-io")
        if self._operator_confirmed and not self._real_motion:
            raise RuntimeError(
                "SAFETY_REFUSAL --operator-confirmed requires --allow-real-motion"
            )
        if self._safe_stop_preflight_enabled and not self._real_io:
            raise RuntimeError(
                "SAFETY_REFUSAL --allow-safe-stop-preflight requires --allow-real-io"
            )
        if self._real_motion:
            if self.plan_only or not self.execute_on_hardware:
                raise RuntimeError(
                    "SAFETY_REFUSAL real motion requires plan_only=false and "
                    "execute_on_hardware=true in the selected YAML"
                )
            if self.require_operator_confirmation and not self._operator_confirmed:
                raise RuntimeError(
                    "SAFETY_REFUSAL real motion requires --operator-confirmed because "
                    "require_operator_confirmation=true"
                )

    def destroy_node(self):
        # A read-only bridge must never produce a write merely because it is
        # shutting down.  A motion-capable bridge only issues a safe hold/stop
        # when a home/action was actually active.
        if self._real_motion and (self._active or self._home_in_progress or self.motion_enabled):
            self._safe_stop("bridge shutdown")
        self.action.destroy()
        if self.can is not None and hasattr(self.can, "close"):
            self.can.close()
        if self.z_axis is not None and hasattr(self.z_axis, "close"):
            self.z_axis.close()
        if self.can_lock is not None:
            self.can_lock.release()
        if self.rs485_lock is not None:
            self.rs485_lock.release()
        return super().destroy_node()

    def _open_live_interfaces(self) -> None:
        """Acquire both locks before opening either explicitly enabled port."""
        can_config = dict(self.config["can"])
        rs485_config = dict(self.config["rs485"])
        rs485_config["lower_m"] = float(self.config["z_safe_min_m"])
        rs485_config["upper_m"] = float(self.config["z_safe_max_m"])
        self.can_lock = DeviceLock(can_config["lock_file"], "upper_arm1_hardware_bridge CAN")
        self.rs485_lock = DeviceLock(
            rs485_config["lock_file"], "upper_arm1_hardware_bridge RS485"
        )
        try:
            self.can_lock.acquire()
            self.rs485_lock.acquire()
            self.can = Rs04CanInterface(can_config, allow_real_io=True)
            self.z_axis = LeadshineZInterface(
                rs485_config,
                str(self.config.get("hardware_interface_config", "config/hardware_interface.yaml")),
            )
            # open() is transport only.  The following interfaces explicitly
            # guarantee they do not enable, home, or move an axis here.
            self.can.open(allow_real_io=True)
            self.z_axis.open()
        except Exception:
            if self.can is not None:
                self.can.close()
            if self.z_axis is not None:
                self.z_axis.close()
            self.can = None
            self.z_axis = None
            if self.can_lock is not None:
                self.can_lock.release()
            if self.rs485_lock is not None:
                self.rs485_lock.release()
            raise

    def _session_status(self, source: dict[str, Any], session_homed: bool) -> dict[str, Any]:
        status = dict(source)
        status["drive_reported_homed"] = bool(status.get("homed", False))
        status["session_homed"] = bool(session_homed)
        status["homed"] = bool(session_homed)
        return status

    def _hardware_status(self) -> dict[str, Any]:
        can = self._session_status(self._can_status_cache, self._can_homed_session)
        rs485 = self._session_status(self._rs485_status_cache, self._z_homed_session)
        positions_age = (
            None
            if self._last_health_monotonic is None
            else max(0.0, time.monotonic() - self._last_health_monotonic)
        )
        position_fresh = bool(
            self._latest_positions
            and positions_age is not None
            and positions_age <= float(self.config.get("joint_state_timeout_s", 1.0))
        )
        can_fault_known = bool(can.get("driver_fault_status_known", self._mock))
        ready_reasons = []
        if self.can is None or self.z_axis is None:
            ready_reasons.append("INTERFACES_NOT_OPEN")
        if not bool(can.get("online", False)):
            ready_reasons.append("CAN_OFFLINE")
        if not bool(rs485.get("online", False)):
            ready_reasons.append("RS485_OFFLINE")
        if bool(can.get("fault", False)):
            ready_reasons.append("CAN_FAULT")
        if bool(rs485.get("fault", False)):
            ready_reasons.append("RS485_FAULT")
        if not can_fault_known:
            ready_reasons.append("CAN_FAULT_STATUS_UNKNOWN")
        if not self._can_homed_session:
            ready_reasons.append("CAN_NOT_HOMED_THIS_SESSION")
        if not self._z_homed_session:
            ready_reasons.append("Z_NOT_HOMED_THIS_SESSION")
        if not position_fresh:
            ready_reasons.append("JOINT_STATE_STALE")
        if not self._assumed_parked_joint_positions:
            ready_reasons.append("PARKED_JOINT_POSITIONS_UNCONFIGURED")
        elif (
            not self._mock
            and self._assumed_parked_required
            and not self._assumed_parked_confirmed
        ):
            ready_reasons.append("PARKED_JOINT_POSITIONS_NOT_CONFIRMED")
        return {
            "backend": "upper_arm1_hardware",
            "mock": self._mock,
            "real_io_enabled": self._real_io,
            "real_motion_authorized": self._real_motion,
            "safe_stop_preflight_enabled": self._safe_stop_preflight_enabled,
            "operator_confirmed_at_startup": self._operator_confirmed,
            "plan_only": self.plan_only,
            "execute_on_hardware": self.execute_on_hardware,
            "hardware_motion_enabled": self.motion_enabled,
            "motion_gate_remaining_s": (
                None
                if self._motion_gate_deadline is None
                else max(0.0, self._motion_gate_deadline - time.monotonic())
            ),
            "hardware_ready": not ready_reasons,
            "ready_reasons": ready_reasons,
            "homed": bool(self._can_homed_session and self._z_homed_session),
            "can": can,
            "rs485": rs485,
            "joint_state_fresh": position_fresh,
            "joint_state_age_s": positions_age,
            "assumed_parked_joint_positions": dict(self._assumed_parked_joint_positions),
            "assumed_parked_joint_positions_confirmed": self._assumed_parked_confirmed,
            "assumed_parked_joint_positions_required": self._assumed_parked_required,
            "active": self._active,
            "home_in_progress": self._home_in_progress,
            "last_operation": self._last_operation,
            "last_error": self._last_error,
        }

    def _publish_status(self) -> None:
        self._expire_motion_gate_if_needed()
        message = String()
        message.data = json.dumps(self._hardware_status(), separators=(",", ":"))
        self.status_pub.publish(message)
        self._publish_cached_joint_state()

    def _publish_cached_joint_state(self) -> None:
        if not all(name in self._latest_positions for name in ALL_JOINTS):
            return
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        names = list(ALL_JOINTS) + sorted(self._assumed_parked_joint_positions)
        message.name = names
        message.position = [
            self._latest_positions[name]
            if name in self._latest_positions
            else self._assumed_parked_joint_positions[name]
            for name in names
        ]
        self.joint_pub.publish(message)

    def _background_health_refresh(self) -> None:
        with self._state_lock:
            active = self._active or self._home_in_progress
        if not active:
            self._refresh_hardware_health("background")

    def _refresh_hardware_health(self, context: str) -> bool:
        """Refresh both buses only while no CSP/PR motion is active.

        CAN feedback may wait for several serial replies, so this method is
        intentionally never called from the 100 Hz CSP loop.  It only caches
        readings for status and joint-state publication.
        """
        if self.can is None or self.z_axis is None:
            return False
        errors = []
        planar = None
        z_position = None
        with self._io_lock:
            try:
                planar = self.can.refresh_feedback()
                self._can_status_cache = dict(self.can.status())
            except HardwareError as exc:
                self._can_status_cache = dict(self.can.status())
                # A valid feedback frame can report a drive fault or a
                # source-space soft-limit violation.  Those conditions must
                # latch motion off, but they are not a physical CAN outage;
                # retain the interface's online diagnosis and raw evidence.
                # Only transport/feedback failures are reported as offline.
                if exc.code in ("COMMUNICATION_ERROR", "STALE_FEEDBACK"):
                    self._can_status_cache["online"] = False
                self._can_status_cache["last_error"] = str(exc)
                errors.append(str(exc))
            except Exception as exc:
                self._can_status_cache = _offline_status(f"COMMUNICATION_ERROR: {exc}")
                errors.append(self._can_status_cache["last_error"])
            try:
                self._rs485_status_cache = dict(self.z_axis.refresh_status())
                z_position = self.z_axis.read_position()
                self._rs485_status_cache = dict(self.z_axis.status())
            except HardwareError as exc:
                self._rs485_status_cache = dict(self.z_axis.status())
                self._rs485_status_cache["online"] = False
                self._rs485_status_cache["last_error"] = str(exc)
                errors.append(str(exc))
            except Exception as exc:
                self._rs485_status_cache = _offline_status(f"COMMUNICATION_ERROR: {exc}")
                errors.append(self._rs485_status_cache["last_error"])
        if planar is not None and z_position is not None:
            self._latest_positions = {Z_JOINT: float(z_position), **planar}
            self._last_health_monotonic = time.monotonic()
            self._publish_cached_joint_state()
        if errors:
            self._last_error = f"{context}: " + " | ".join(errors)
            return False
        return True

    def _health_check(self, _request, response):
        with self._state_lock:
            if self._active or self._home_in_progress:
                response.success = False
                response.message = "BUSY: health check is deferred while motion/home is active"
                return response
        ok = self._refresh_hardware_health("manual health check")
        response.success = ok
        response.message = json.dumps(self._hardware_status(), separators=(",", ":"))
        return response

    def _on_csp_gain_command(self, message: String) -> None:
        """Apply one explicitly requested ID2 gain set while motion is disarmed."""
        request_id = ""
        result: dict[str, Any] = {"success": False}
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                raise HardwareError("INVALID_GAIN_REQUEST", "JSON object expected")
            request_id = str(payload.get("request_id", "")).strip()
            if not request_id:
                raise HardwareError("INVALID_GAIN_REQUEST", "request_id is required")
            cached = self._csp_gain_results.get(request_id)
            if cached is not None:
                output = String()
                output.data = json.dumps(cached, ensure_ascii=False, separators=(",", ":"))
                self.csp_gain_result_pub.publish(output)
                return
            can_id = int(payload.get("can_id", 2))
            configured_ids = self.config.get("csp_tuning_can_ids")
            if configured_ids is None:
                allowed_can_ids = (int(self.config.get("csp_tuning_can_id", 2)),)
            elif isinstance(configured_ids, (list, tuple)):
                allowed_can_ids = tuple(int(value) for value in configured_ids)
            else:
                allowed_can_ids = (int(configured_ids),)
            if can_id not in allowed_can_ids:
                raise HardwareError(
                    "INVALID_GAIN_REQUEST",
                    f"only configured tuning CAN IDs {list(allowed_can_ids)} are allowed",
                )
            gains = payload.get("gains")
            if not isinstance(gains, dict):
                raise HardwareError("INVALID_GAIN_REQUEST", "gains object is required")
            with self._state_lock:
                if self._active or self._home_in_progress or self._goal_reserved:
                    raise HardwareError("BUSY", "gain changes are unavailable during home/action")
            if self.motion_enabled:
                raise HardwareError("MOTION_ENABLED", "disarm motion before changing CSP gains")
            self._require_runtime_motion_authorization()
            if self.can is None:
                raise HardwareError("HARDWARE_NOT_READY", "CAN interface is not open")
            with self._io_lock:
                applied = self.can.write_csp_gains(can_id, gains)
                self._can_status_cache = dict(self.can.status())
            self._last_operation = "set_csp_gains"
            self._last_error = ""
            result = {
                "success": True,
                "can_id": can_id,
                "gains": applied,
                "message": "CSP gains written; no position command was sent",
            }
        except (HardwareError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self._last_error = str(exc)
            result["message"] = str(exc)
        result["request_id"] = request_id
        if request_id:
            self._csp_gain_results[request_id] = dict(result)
            while len(self._csp_gain_results) > 16:
                self._csp_gain_results.pop(next(iter(self._csp_gain_results)))
        output = String()
        output.data = json.dumps(result, ensure_ascii=False, separators=(",", ":"))
        self.csp_gain_result_pub.publish(output)
        self._publish_status()

    def _safe_stop_preflight(self, _request, response):
        """Explicit type-4 stop plus type-2 fault-feedback inspection.

        This service is deliberately unavailable unless the launch included
        --allow-safe-stop-preflight.  It performs no enable, position, home,
        or fault-reset command, but a type-4 stop may release joint holding
        torque and therefore remains an operator-authorized physical action.
        """
        with self._state_lock:
            if self._active or self._home_in_progress or self._goal_reserved:
                response.success = False
                response.message = "BUSY: safe-stop preflight is unavailable during motion/home"
                return response
        if not self._safe_stop_preflight_enabled:
            response.success = False
            response.message = (
                "SAFE_STOP_PREFLIGHT_DISABLED: restart with "
                "--allow-safe-stop-preflight after confirming the mechanism is supported"
            )
            return response
        if self.can is None:
            response.success = False
            response.message = "HARDWARE_NOT_READY: CAN interface is not open"
            return response
        try:
            with self._io_lock:
                fault_codes = self.can.stop_and_probe_drive_state(
                    timeout=float(self.config["can"].get("stop_feedback_timeout_s", 0.25))
                )
                self._can_status_cache = dict(self.can.status())
            if not self._refresh_hardware_health("safe-stop preflight verification"):
                raise HardwareError("HARDWARE_NOT_READY", self._last_error)
            can_status = self._can_status_cache
            if bool(can_status.get("fault", False)):
                raise HardwareError("DRIVER_FAULT", str(can_status.get("fault_reason", "CAN fault")))
            if not bool(can_status.get("driver_fault_status_known", False)):
                raise HardwareError("FAULT_STATUS_UNKNOWN", "type-2 stop feedback was not confirmed")
            self._last_operation = "safe_stop_preflight"
            self._last_error = ""
            response.success = True
            response.message = json.dumps(
                {"event": "safe_stop_preflight_complete", "fault_codes": fault_codes},
                separators=(",", ":"),
            )
        except HardwareError as exc:
            self._last_error = str(exc)
            response.success = False
            response.message = str(exc)
        return response

    def _require_runtime_motion_authorization(self) -> None:
        if self._mock:
            return
        if not self._real_io:
            raise HardwareError("REAL_IO_DISABLED", "start with --allow-real-io")
        if not self._real_motion:
            raise HardwareError(
                "REAL_MOTION_DISABLED", "start with --allow-real-motion after read-only checks"
            )
        if self.require_operator_confirmation and not self._operator_confirmed:
            raise HardwareError("OPERATOR_CONFIRMATION_REQUIRED", "--operator-confirmed is required")
        if not self._assumed_parked_joint_positions:
            raise HardwareError(
                "PARKED_JOINT_POSITIONS_UNCONFIGURED",
                "selected YAML must declare every unmeasured parked joint",
            )
        if self._assumed_parked_required and not self._assumed_parked_confirmed:
            raise HardwareError(
                "PARKED_JOINT_POSITIONS_NOT_CONFIRMED",
                "start with --assumed-parked-joints-confirmed only after visual verification",
            )
        if self.plan_only:
            raise HardwareError("PLAN_ONLY", "selected YAML has plan_only=true")
        if not self.execute_on_hardware:
            raise HardwareError("MOTION_DISABLED", "selected YAML has execute_on_hardware=false")

    def _set_motion_enabled(self, request, response):
        if not request.data:
            self.motion_enabled = False
            self._motion_gate_deadline = None
            self._cancel.set()
            with self._state_lock:
                active = self._active or self._home_in_progress
            if not active:
                self._safe_stop("motion gate disabled")
            response.success = True
            response.message = (
                "motion gate disabled; active operation cancellation requested"
                if active
                else "motion gate disabled; axes requested to hold/release safely"
            )
            self._publish_status()
            return response
        try:
            self._require_runtime_motion_authorization()
            if not self._refresh_hardware_health("motion-gate preflight"):
                raise HardwareError("HARDWARE_NOT_READY", self._last_error)
            status = self._hardware_status()
            if not status["hardware_ready"]:
                raise HardwareError(
                    "HARDWARE_NOT_READY", ",".join(status["ready_reasons"])
                )
            with self._state_lock:
                if self._active or self._home_in_progress:
                    raise HardwareError("BUSY", "cannot arm while an operation is active")
            self._cancel.clear()
            self.motion_enabled = True
            timeout_s = float(self.config.get("motion_gate_timeout_s", 60.0))
            if timeout_s <= 0.0:
                raise HardwareError("CONFIGURATION_ERROR", "motion_gate_timeout_s must be positive")
            self._motion_gate_deadline = time.monotonic() + timeout_s
            response.success = True
            response.message = (
                "motion gate enabled for one explicitly confirmed task "
                f"for at most {timeout_s:.1f}s"
            )
        except HardwareError as exc:
            self.motion_enabled = False
            self._motion_gate_deadline = None
            response.success = False
            response.message = str(exc)
        # Publish the service result immediately rather than waiting for the
        # periodic status timer. This keeps the task manager's gate cache in
        # the same state as the successful SetBool response.
        self._publish_status()
        return response

    def _home(self, _request, response):
        with self._state_lock:
            if self._active or self._home_in_progress or self._goal_reserved:
                response.success = False
                response.message = "BUSY: action or home already active"
                return response
            self._home_in_progress = True
        self._safe_stop_complete.clear()
        self.motion_enabled = False
        self._motion_gate_deadline = None
        self._cancel.clear()
        self._can_homed_session = False
        self._z_homed_session = False
        self._last_operation = "home"
        try:
            if not self._mock:
                self._require_runtime_motion_authorization()
            if self.can is None or self.z_axis is None:
                raise HardwareError("HARDWARE_NOT_READY", "interfaces are not open")
            # Existing validated bench order: first find/verify the physical Z
            # origin, then place all three CAN joints at host-defined home.
            self.z_axis.home(
                home_source=str(self.config["rs485"].get("home_source", "origin")),
                direction=str(self.config["rs485"].get("home_direction", "positive")),
                timeout_s=float(self.config["rs485"].get("home_timeout_s", 60.0)),
                cancel_event=self._cancel,
            )
            if self._cancel.is_set():
                raise HardwareError("CANCELED", "after Z home")
            self.can.home_to_targets(
                timeout_s=float(self.config["can"].get("home_timeout_s", 75.0)),
                tolerance=float(self.config["can"].get("home_tolerance_rad", 0.035)),
                cancel_event=self._cancel,
            )
            if self._cancel.is_set():
                raise HardwareError("CANCELED", "after CAN home")
            if not self._refresh_hardware_health("post-home verification"):
                raise HardwareError("HOME_VERIFY_FAILED", self._last_error)
            can_status = self._can_status_cache
            z_status = self._rs485_status_cache
            if bool(can_status.get("fault", False)) or bool(z_status.get("fault", False)):
                raise HardwareError("HOME_VERIFY_FAILED", "fault reported after home")
            if not bool(can_status.get("driver_fault_status_known", self._mock)):
                raise HardwareError("HOME_VERIFY_FAILED", "CAN fault status is unknown")
            self._can_homed_session = True
            self._z_homed_session = True
            response.success = True
            response.message = "home complete: Z ORG verified; CAN host-home verified; motion remains disarmed"
            self._last_error = ""
        except HardwareError as exc:
            self._last_error = str(exc)
            self._safe_stop(f"home failed: {exc}")
            response.success = False
            response.message = str(exc)
        except Exception as exc:
            self._last_error = f"COMMUNICATION_ERROR: {exc}"
            self._safe_stop(f"home exception: {exc}")
            response.success = False
            response.message = self._last_error
        finally:
            self.motion_enabled = False
            with self._state_lock:
                self._home_in_progress = False
            self._safe_stop_complete.set()
        return response

    def _stop(self, _request, response):
        self.motion_enabled = False
        self._motion_gate_deadline = None
        self._cancel.set()
        with self._state_lock:
            active = self._active or self._home_in_progress
        if not active:
            self._safe_stop("operator stop")
            self._safe_stop_complete.set()
        timeout_s = float(self.config.get("safe_stop_wait_s", 2.0))
        acknowledged = self._safe_stop_complete.wait(timeout=max(0.0, timeout_s))
        response.success = acknowledged
        response.message = (
            "safe stop acknowledged; CAN held its last reference and Z force was released"
            if acknowledged
            else "SAFE_STOP_PENDING: cancellation was requested; inspect hardware_status before retrying"
        )
        return response

    def _expire_motion_gate_if_needed(self) -> None:
        """Fail closed if an armed task was never started or runs too long."""
        with self._state_lock:
            deadline = self._motion_gate_deadline
            if (
                not self.motion_enabled
                or deadline is None
                or time.monotonic() < deadline
            ):
                return
            self.motion_enabled = False
            self._motion_gate_deadline = None
            self._cancel.set()
            active = self._active or self._home_in_progress
        self._last_error = "MOTION_GATE_EXPIRED"
        if not active:
            self._safe_stop("motion gate expired")

    def _safe_stop(self, reason: str) -> None:
        """End software motion without silently dropping a loaded arm.

        The CAN adapter reasserts the last CSP target by default.  It sends a
        type-4 drive disable only when the configuration explicitly asks for
        it.  Physical torque removal remains the external emergency-stop
        function.  The Z adapter sends its documented PR stop and releases
        only this process's software force-enable ownership.
        """
        errors = []
        with self._io_lock:
            if self.can is not None:
                try:
                    self.can.safe_stop(
                        reason,
                        disable=bool(self.config.get("stop_disables_can", False)),
                    )
                except Exception as exc:
                    errors.append(f"CAN safe stop: {exc}")
            if self.z_axis is not None:
                try:
                    self.z_axis.safe_stop()
                except Exception as exc:
                    errors.append(f"Z safe stop: {exc}")
        if errors:
            self._last_error = f"{reason}; " + " | ".join(errors)

    def _classify(self, trajectory):
        names = tuple(trajectory.joint_names)
        if set(names) == {Z_JOINT} and len(names) == 1:
            return "z", validate_trajectory(trajectory, (Z_JOINT,))
        if set(names) == set(PLANAR_JOINTS) and len(names) == len(PLANAR_JOINTS):
            return "can", validate_trajectory(trajectory, PLANAR_JOINTS)
        raise HardwareError(
            "UNSUPPORTED_TRAJECTORY",
            "only exactly Z or exactly upper_arm_1 planar three joints are accepted",
        )

    def _goal(self, request):
        try:
            self._classify(request.trajectory)
        except HardwareError as exc:
            self.get_logger().error(str(exc))
            return GoalResponse.REJECT
        with self._state_lock:
            if self._active or self._home_in_progress or self._goal_reserved:
                return GoalResponse.REJECT
            self._goal_reserved = True
        return GoalResponse.ACCEPT

    def _cancel_goal(self, _goal_handle):
        self._cancel.set()
        return CancelResponse.ACCEPT

    def _require_motion_gates(self) -> None:
        self._expire_motion_gate_if_needed()
        self._require_runtime_motion_authorization()
        if not self.motion_enabled:
            raise HardwareError("MOTION_DISABLED", "operator motion gate is false")
        status = self._hardware_status()
        if not status["hardware_ready"]:
            raise HardwareError("HARDWARE_NOT_READY", ",".join(status["ready_reasons"]))

    @staticmethod
    def _result(goal_handle, success: bool, message: str):
        result = FollowJointTrajectory.Result()
        result.error_code = (
            FollowJointTrajectory.Result.SUCCESSFUL
            if success
            else FollowJointTrajectory.Result.INVALID_GOAL
        )
        result.error_string = message
        if success:
            goal_handle.succeed()
        # ``GoalHandle.canceled()`` is legal only after the *client* has
        # requested cancellation and the Action state is CANCELING.  A local
        # operator /stop, a disabled motion gate, or a hardware fault is a
        # server-side abort instead.  Treating those cases as ``canceled``
        # leaves an EXECUTING ROS Action in an invalid terminal transition,
        # which in turn can strand the station manager waiting for a result.
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _execute(self, goal_handle):
        with self._state_lock:
            self._goal_reserved = False
            self._active = True
        self._safe_stop_complete.clear()
        self._cancel.clear()
        self._last_operation = "action"
        succeeded = False
        result_message = ""
        try:
            # One fresh, low-rate feedback pass before movement is permitted.
            if not self._refresh_hardware_health("action preflight"):
                raise HardwareError("HARDWARE_NOT_READY", self._last_error)
            self._require_motion_gates()
            kind, points = self._classify(goal_handle.request.trajectory)
            if kind == "z":
                result_message = self._execute_z(goal_handle, points)
            else:
                result_message = self._execute_can(goal_handle, points)
            succeeded = True
        except HardwareError as exc:
            result_message = str(exc)
            self._last_error = result_message
        except Exception as exc:
            result_message = f"COMMUNICATION_ERROR: {exc}"
            self._last_error = result_message
        finally:
            if not succeeded:
                self._safe_stop(f"action stopped: {result_message}")
            # Feedback occurs only after the CSP/PR action has ended.
            self._refresh_hardware_health("post-action")
            with self._state_lock:
                self._active = False
            # Publish this freshly sampled terminal state before completing
            # the Action.  The manager records hardware health in its JSON
            # result immediately after the final phase; waiting only for the
            # periodic 200 ms publisher could otherwise make a healthy,
            # completed task look stale in that record.
            self._publish_status()
            self._safe_stop_complete.set()
        return self._result(goal_handle, succeeded, result_message)

    def _check_start(
        self, kind: str, expected: tuple[float, ...], actual: tuple[float, ...]
    ) -> None:
        tolerance = float(
            self.config.get(
                "z_start_position_tolerance_m" if kind == "z" else "planar_start_position_tolerance_rad",
                0.002 if kind == "z" else 0.035,
            )
        )
        maximum = max(abs(a - b) for a, b in zip(expected, actual))
        if maximum > tolerance:
            raise HardwareError(
                "START_POSITION_MISMATCH",
                f"kind={kind} maximum_error={maximum:.6f} tolerance={tolerance:.6f}",
            )

    def _execute_z(self, goal_handle, points) -> str:
        actual = self.z_axis.read_position()
        self._check_start("z", points[0][1], (actual,))
        target = points[-1][1][0]
        if goal_handle.is_cancel_requested or self._cancel.is_set() or not self.motion_enabled:
            raise HardwareError("CANCELED", "before Z endpoint command")
        result = self.z_axis.move_endpoint(
            target,
            timeout_s=float(self.config["rs485"].get("motion_timeout_s", 30.0)),
            cancel_event=self._cancel,
            label="upper_arm_1 Z Action endpoint",
        )
        confirmed = float(result.get("actual_position_m", self.z_axis.read_position()))
        tolerance = float(self.config.get("z_tracking_tolerance_m", 0.002))
        if abs(confirmed - target) > tolerance:
            raise HardwareError(
                "TRACKING_ERROR",
                f"Z endpoint error={abs(confirmed - target):.6f} tolerance={tolerance:.6f}",
            )
        return "Z endpoint complete"

    def _execute_can(self, goal_handle, points) -> str:
        # This one low-rate position read happens before, never during, the
        # fixed-rate CSP stream.
        actual = self.can.get_last_positions(require_fresh=True)
        self._check_start("can", points[0][1], tuple(actual[name] for name in PLANAR_JOINTS))
        samples = resample_linear(points, float(self.config["can"]["command_frequency_hz"]))
        reference_envelope = self.config["can"].get("trajectory_reference_envelope")
        if reference_envelope is not None:
            measured_envelope = validate_kinematic_envelope(
                samples,
                PLANAR_JOINTS,
                dict(reference_envelope.get("velocity_rad_s", {})),
                dict(reference_envelope.get("acceleration_rad_s2", {})),
            )
            self.get_logger().info(
                "CAN reference envelope accepted: "
                + json.dumps(measured_envelope, separators=(",", ":"), sort_keys=True)
            )
        if goal_handle.is_cancel_requested or self._cancel.is_set() or not self.motion_enabled:
            raise HardwareError("CANCELED", "before CAN CSP setup")
        first_target = dict(zip(PLANAR_JOINTS, samples[0][1]))
        validate_planar_limits(first_target)
        # A successful host-home already puts each RS04 drive in CSP and
        # writes the verified home reference.  Preserve that session for the
        # first trajectory instead of disabling/re-enabling it again just
        # before streaming.  The former direct player used this exact order:
        # home -> settle -> stream.  Reconfiguring CSP at this point can make
        # deployed drives ignore the subsequent references during mode entry.
        if self.can.csp_motion_ready():
            self.get_logger().info("CAN CSP already armed from verified home; reusing it")
        else:
            # Setup is intentionally before the clock starts: its per-frame
            # gaps cannot contaminate the subsequent 100 Hz reference timing.
            self.can.setup_csp(first_target)
            settle_s = max(0.0, float(self.config["can"].get("csp_arm_settle_s", 5.0)))
            if settle_s:
                self.get_logger().info(
                    f"CAN CSP freshly armed; holding initial reference for {settle_s:.2f}s"
                )
                if self._cancel.wait(settle_s):
                    raise HardwareError("CANCELED", "during CAN CSP arm settle")
        started = time.monotonic()
        maximum_lag = float(self.config["can"].get("max_command_lag_s", 0.030))
        for sample_time, values in samples:
            if goal_handle.is_cancel_requested or self._cancel.is_set() or not self.motion_enabled:
                raise HardwareError("CANCELED", "CAN stream stopped by cancellation or motion gate")
            deadline = started + sample_time
            remaining = deadline - time.monotonic()
            if remaining > 0.0 and self._cancel.wait(remaining):
                raise HardwareError("CANCELED", "CAN stream interrupted while waiting")
            lag = time.monotonic() - deadline
            if lag > maximum_lag:
                raise HardwareError(
                    "COMMAND_TIMING_OVERRUN",
                    f"CSP sample lag={lag:.6f}s maximum={maximum_lag:.6f}s",
                )
            target = dict(zip(PLANAR_JOINTS, values))
            validate_planar_limits(target)
            self.can.command_positions(target)
        # One final hold is intentional.  It is a write-only CSP reference,
        # not a telemetry read, and retains the completed target between
        # manager phases.
        self.can.hold_position()
        tolerance = float(self.config.get("planar_tracking_tolerance_rad", 0.035))
        settle_timeout_s = max(
            0.0,
            float(self.config["can"].get("endpoint_settle_timeout_s", 0.0)),
        )
        settle_poll_s = max(
            0.01,
            float(self.config["can"].get("endpoint_settle_poll_s", 0.10)),
        )
        confirmations_required = max(
            1,
            int(self.config["can"].get("endpoint_settle_confirmations", 1)),
        )
        deadline = time.monotonic() + settle_timeout_s
        confirmations = 0
        endpoint_errors = {}
        error = float("inf")
        while True:
            if goal_handle.is_cancel_requested or self._cancel.is_set() or not self.motion_enabled:
                raise HardwareError("CANCELED", "while verifying CAN endpoint")
            measured = self.can.poll_feedback()
            endpoint_errors = {
                name: abs(measured[name] - samples[-1][1][index])
                for index, name in enumerate(PLANAR_JOINTS)
            }
            error = max(endpoint_errors.values())
            self.can.max_tracking_error = max(self.can.max_tracking_error, error)
            if error <= tolerance:
                confirmations += 1
                if confirmations >= confirmations_required:
                    self.get_logger().info(
                        "CAN endpoint settled: "
                        + ", ".join(
                            f"{name}={value:.6f}" for name, value in endpoint_errors.items()
                        )
                        + f"; confirmations={confirmations}/{confirmations_required}"
                    )
                    break
            else:
                confirmations = 0
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise HardwareError(
                    "TRACKING_ERROR",
                    "CAN endpoint errors={ "
                    + ", ".join(f"{name}={value:.6f}" for name, value in endpoint_errors.items())
                    + f" }} maximum={error:.6f} tolerance={tolerance:.6f}; "
                    + f"settle_timeout_s={settle_timeout_s:.3f} "
                    + f"confirmations={confirmations}/{confirmations_required}",
                )
            if self._cancel.wait(min(settle_poll_s, remaining)):
                raise HardwareError("CANCELED", "while waiting for CAN endpoint settling")
        return "CAN CSP stream complete"


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/single_station_hardware.yaml")
    parser.add_argument(
        "--mock",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Use in-memory devices. Required for automated tests and safe RViz preview.",
    )
    parser.add_argument(
        "--allow-real-io",
        action="store_true",
        help="Explicitly allow opening physical ports for read-only health feedback.",
    )
    parser.add_argument(
        "--allow-real-motion",
        action="store_true",
        help="Explicitly permit home/Action motion after every YAML and runtime gate passes.",
    )
    parser.add_argument(
        "--allow-safe-stop-preflight",
        action="store_true",
        help=(
            "Allow only the explicit safe_stop_preflight service to send RS04 type-4 "
            "stop frames and inspect their type-2 feedback; no home or motion is enabled."
        ),
    )
    parser.add_argument(
        "--operator-confirmed",
        action="store_true",
        help="Acknowledge that the physical safety checklist was completed before real motion.",
    )
    parser.add_argument(
        "--assumed-parked-joints-confirmed",
        action="store_true",
        help=(
            "Confirm that every unmeasured axis is physically parked at the "
            "assumed_parked_joint_positions values in the selected YAML."
        ),
    )
    return parser.parse_args(remove_ros_args(args=argv))


def main(argv=None):
    raw = sys.argv[1:] if argv is None else argv
    rclpy.init(args=raw)
    node = None
    executor = None
    try:
        node = UpperArm1HardwareBridge(parse_args(raw))
        # A blocking Action must not prevent the stop/home/motion-gate service
        # callbacks from running concurrently.
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            try:
                executor.shutdown()
            except KeyboardInterrupt:
                pass
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
