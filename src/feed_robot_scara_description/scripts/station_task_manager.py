#!/usr/bin/python3
"""Gazebo-first online feeding task for one upper_arm_1 station.

This node accepts a runtime PoseStamped target, validates it, plans each phase
from the latest joint state, and submits complete four-axis trajectories to a
standard FollowJointTrajectory controller.  It never opens CAN or RS485.
"""

from __future__ import annotations

import argparse
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import sys
import threading
import time

import rclpy
import yaml
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from station_planner import OnlineStationPlanner, UPPER_ARM_1_JOINTS, solve_upper_arm_1_feed_joints
from task_result_store import TaskResultStore
from target_validator import TargetValidator


class TaskState:
    IDLE = "IDLE"
    HARDWARE_CHECK = "HARDWARE_CHECK"
    HOME_OR_READY_CHECK = "HOME_OR_READY_CHECK"
    WAIT_TARGET = "WAIT_TARGET"
    VALIDATE_TARGET = "VALIDATE_TARGET"
    PLAN_Z_RAISE = "PLAN_Z_RAISE"
    EXECUTE_Z_RAISE = "EXECUTE_Z_RAISE"
    PLAN_APPROACH = "PLAN_APPROACH"
    EXECUTE_APPROACH = "EXECUTE_APPROACH"
    VERIFY_FEED_POSE = "VERIFY_FEED_POSE"
    FEED_HOLD = "FEED_HOLD"
    PLAN_RETRACT = "PLAN_RETRACT"
    EXECUTE_RETRACT = "EXECUTE_RETRACT"
    PLAN_Z_LOWER = "PLAN_Z_LOWER"
    EXECUTE_Z_LOWER = "EXECUTE_Z_LOWER"
    SAVE_RESULT = "SAVE_RESULT"
    DONE = "DONE"
    ERROR = "ERROR"
    CANCELED = "CANCELED"


def resolve_config(path_text: str) -> Path:
    requested = Path(path_text).expanduser()
    candidates = [requested]
    if not requested.is_absolute():
        candidates.extend(
            (
                Path.cwd() / "src" / "feed_robot_scara_description" / requested,
                Path(__file__).resolve().parents[1] / requested,
            )
        )
    return next((item for item in candidates if item.exists()), requested)


def resolve_result_directory(path_text: str) -> Path:
    requested = Path(path_text).expanduser()
    return requested if requested.is_absolute() else Path.cwd() / requested


def trajectory_fingerprint(trajectory) -> dict:
    """Return a compact, deterministic record proving a fresh plan was used."""
    rows = []
    for point in trajectory.points:
        rows.append(
            {
                "t": point.time_from_start.sec + point.time_from_start.nanosec * 1e-9,
                "p": [round(float(value), 9) for value in point.positions],
            }
        )
    encoded = json.dumps(
        {"joints": list(trajectory.joint_names), "points": rows},
        separators=(",", ":"),
        sort_keys=True,
    ).encode("utf-8")
    return {
        "sha256": hashlib.sha256(encoded).hexdigest(),
        "point_count": len(rows),
        "endpoint": rows[-1]["p"] if rows else [],
    }


def trajectory_time_seconds(point: JointTrajectoryPoint) -> float:
    return float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1.0e-9


def set_trajectory_time(point: JointTrajectoryPoint, seconds: float) -> None:
    """Write a non-negative ROS duration without cumulative float drift."""
    total_ns = int(round(float(seconds) * 1.0e9))
    point.time_from_start.sec = total_ns // 1_000_000_000
    point.time_from_start.nanosec = total_ns % 1_000_000_000


def concatenate_feed_cycle(approach, retract, hold_s: float):
    """Join two collision-checked planar paths into one timed feed action.

    Both inputs have already been quintic-retimed by the planner.  Joining
    them before submission keeps the CSP reference stream continuous: there
    is no Action completion, endpoint feedback wait, or new planning request
    between the outbound stroke, the feed dwell, and the return stroke.
    """
    if hold_s < 0.0:
        raise RuntimeError("INVALID_FEED_HOLD_TIME")
    if list(approach.joint_names) != list(retract.joint_names):
        raise RuntimeError("STRICT_CYCLE_JOINT_SET_MISMATCH")
    if len(approach.points) < 2 or len(retract.points) < 2:
        raise RuntimeError("STRICT_CYCLE_REQUIRES_MULTIPOINT_PATHS")
    boundary_error = max(
        abs(float(before) - float(after))
        for before, after in zip(approach.points[-1].positions, retract.points[0].positions)
    )
    if boundary_error > 1.0e-9:
        raise RuntimeError(
            f"STRICT_CYCLE_BOUNDARY_MISMATCH error={boundary_error:.9f}"
        )
    approach_end_s = trajectory_time_seconds(approach.points[-1])
    if approach_end_s <= 0.0:
        raise RuntimeError("STRICT_CYCLE_INVALID_APPROACH_DURATION")
    if abs(trajectory_time_seconds(retract.points[0])) > 1.0e-6:
        raise RuntimeError("STRICT_CYCLE_RETRACT_MUST_START_AT_ZERO")

    result = JointTrajectory()
    result.header = approach.header
    result.joint_names = list(approach.joint_names)
    for source in approach.points:
        result.points.append(deepcopy(source))

    # The second copy of the feed endpoint supplies the two-second hold.  The
    # t=0 retract point is intentionally omitted, because it would duplicate
    # this timestamp and violate FollowJointTrajectory's strictly-increasing
    # time requirement.
    hold = deepcopy(approach.points[-1])
    set_trajectory_time(hold, approach_end_s + float(hold_s))
    result.points.append(hold)
    for source in retract.points[1:]:
        point = deepcopy(source)
        set_trajectory_time(point, approach_end_s + float(hold_s) + trajectory_time_seconds(source))
        result.points.append(point)
    return result


class StationTaskManager(Node):
    def __init__(self, args):
        super().__init__("upper_arm1_station_task_manager")
        self.args = args
        config_path = resolve_config(args.config)
        if not config_path.exists():
            raise RuntimeError(f"Station config does not exist: {config_path}")
        with config_path.open(encoding="utf-8") as stream:
            self.config = yaml.safe_load(stream) or {}
        self.backend = str(self.config.get("backend", "gazebo"))
        if self.backend not in ("gazebo", "hardware"):
            raise RuntimeError(f"UNSUPPORTED_BACKEND {self.backend}")
        self.plan_only = bool(self.config.get("plan_only", False))
        self.require_operator_confirmation = bool(
            self.config.get("require_operator_confirmation", False)
        )
        self.operator_confirmation_ttl_s = float(
            self.config.get("operator_confirmation_ttl_s", 30.0)
        )
        if self.backend == "gazebo" and not bool(self.config.get("execute_in_gazebo", False)):
            raise RuntimeError("Gazebo backend requires execute_in_gazebo=true")
        if self.backend == "hardware" and bool(self.config.get("auto_publish_target", False)):
            raise RuntimeError("SAFETY_REFUSAL hardware backend forbids auto_publish_target")

        self.validator = TargetValidator(self.config)
        self.planner = OnlineStationPlanner(self, self.config)
        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            str(self.config.get("trajectory_action_name") or self.config.get("controller_action")),
        )
        self.status_pub = self.create_publisher(String, str(self.config["status_topic"]), 20)
        result_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.result_pub = self.create_publisher(
            String, str(self.config["result_topic"]), result_qos
        )
        self.joint_sub = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 50
        )
        self.target_request_topic = str(self.config.get("target_request_topic", "")).strip()
        self.accept_legacy_target_topics = bool(
            self.config.get("accept_legacy_target_topics", self.backend != "hardware")
        )
        if self.backend == "hardware" and not self.target_request_topic:
            raise RuntimeError(
                "SAFETY_REFUSAL hardware backend requires target_request_topic for atomic target input"
            )
        self.target_sub = self.create_subscription(
            PoseStamped, str(self.config["target_topic"]), self._on_target, 10
        )
        self.cancel_sub = self.create_subscription(
            Bool, str(self.config["cancel_topic"]), self._on_cancel, 10
        )
        self.target_valid_sub = self.create_subscription(
            Bool,
            str(self.config["target_valid_topic"]),
            self._on_target_valid,
            10,
        )
        self.target_request_sub = None
        if self.target_request_topic:
            self.target_request_sub = self.create_subscription(
                String, self.target_request_topic, self._on_target_request, 10
            )
        self._hardware_status = {}
        self.hardware_status_sub = None
        if self.backend == "hardware":
            self.hardware_status_sub = self.create_subscription(
                String,
                str(
                    self.config.get(
                        "hardware_status_topic", "/feed_robot/upper_arm1/hardware_status"
                    )
                ),
                self._on_hardware_status,
                10,
            )
        self.start_service = self.create_service(
            Trigger, str(self.config["start_service"]), self._on_start_service
        )
        self.target_ready_service = self.create_service(
            Trigger,
            str(
                self.config.get(
                    "target_ready_service", "/feed_robot/single_station/target_ready"
                )
            ),
            self._on_target_ready,
        )
        self.confirm_service = None
        self.motion_gate_client = None
        self.stop_client = None
        if self.backend == "hardware":
            self.confirm_service = self.create_service(
                Trigger,
                str(
                    self.config.get(
                        "confirm_service", "/feed_robot/single_station/confirm_next_task"
                    )
                ),
                self._on_confirm_next_task,
            )
            self.motion_gate_client = self.create_client(
                SetBool, "/feed_robot/upper_arm1/set_motion_enabled"
            )
            self.stop_client = self.create_client(Trigger, "/feed_robot/upper_arm1/stop")
        self.timer = self.create_timer(0.05, self._on_timer)

        self._lock = threading.Lock()
        self._joint_positions = {}
        self._joint_state_monotonic = None
        self._target = None
        self._target_monotonic = None
        self._target_is_valid = False
        self._target_request_id = None
        self._target_request_identity = None
        self._task_confirmation_deadline = None
        self._task_thread = None
        self._cancel_event = threading.Event()
        self._active_goal_handle = None
        # A hardware task starts only after the bridge motion gate has been
        # explicitly armed.  While it is running, an unsolicited true ->
        # false transition is an operator stop / gate expiry, including when
        # no FollowJointTrajectory Action happens to be active (planning,
        # pose verification, or feed hold).  The manager then cancels its
        # work immediately instead of continuing toward another command.
        self._hardware_gate_watch_armed = False
        self._hardware_gate_watch_not_before = 0.0
        self._expected_motion_gate_disarm = False
        self._started_once = False
        self._run_metrics = None
        self._last_result_path = None
        self.state = TaskState.IDLE
        self.result_store = TaskResultStore(
            resolve_result_directory(str(self.config["result_directory"]))
        )
        self.transition(TaskState.WAIT_TARGET, "waiting for a runtime PoseStamped target")

    def transition(self, state: str, detail: str = "", progress: float = 0.0):
        self.state = state
        payload = {
            "station_id": self.config.get("station_id"),
            "target_id": self.config.get("target_id"),
            "state": state,
            "progress": progress,
            "detail": detail,
            "timestamp_ns": self.get_clock().now().nanoseconds,
        }
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.status_pub.publish(message)
        self.get_logger().info(f"{state}: {detail}")

    def _on_joint_state(self, msg: JointState):
        positions = {name: float(value) for name, value in zip(msg.name, msg.position)}
        if not all(name in positions for name in UPPER_ARM_1_JOINTS):
            return
        with self._lock:
            self._joint_positions = positions
            self._joint_state_monotonic = time.monotonic()

    def _on_target(self, msg: PoseStamped):
        if not self.accept_legacy_target_topics:
            return
        with self._lock:
            self._target = deepcopy(msg)
            self._target_monotonic = time.monotonic()
            # A Bool validity message applies only to the current target.  A
            # newly received hardware target must never inherit an old true.
            self._target_is_valid = False
            self._task_confirmation_deadline = None
            self._target_request_id = None
            self._target_request_identity = None

    def _on_target_valid(self, msg: Bool):
        if not self.accept_legacy_target_topics:
            return
        with self._lock:
            self._target_is_valid = bool(msg.data) and self._target is not None

    def _on_target_request(self, msg: String):
        """Accept a timestamped target and its validity in one ROS message.

        DDS does not promise ordering across the old PoseStamped and Bool
        topics.  Real hardware therefore accepts only this atomic envelope.
        It carries no motor command: normal validation, motion gates and the
        one-task operator confirmation remain mandatory.
        """
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                raise ValueError("request must be a JSON object")
            if payload.get("schema") != "feed_robot_single_station_target_v1":
                raise ValueError("unsupported target request schema")
            frame_id = payload.get("frame_id")
            if not isinstance(frame_id, str) or not frame_id.strip():
                raise ValueError("frame_id must be a nonempty string")
            xyz = payload.get("xyz_m")
            if not isinstance(xyz, list) or len(xyz) != 3:
                raise ValueError("xyz_m must contain exactly three values")
            xyz = [float(value) for value in xyz]
            if not all(math.isfinite(value) for value in xyz):
                raise ValueError("xyz_m must be finite")
            valid = payload.get("valid")
            if not isinstance(valid, bool):
                raise ValueError("valid must be a JSON boolean")
            request_id = payload.get("request_id")
            if not isinstance(request_id, str) or not request_id.strip():
                raise ValueError("request_id must be a nonempty string")
            stamp_ns = int(payload.get("stamp_ns", 0))
            if stamp_ns <= 0:
                raise ValueError("stamp_ns must be positive")
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().warn(f"TARGET_REQUEST_REJECTED: {exc}")
            return

        target = PoseStamped()
        target.header.stamp.sec = stamp_ns // 1_000_000_000
        target.header.stamp.nanosec = stamp_ns % 1_000_000_000
        target.header.frame_id = frame_id
        target.pose.position.x, target.pose.position.y, target.pose.position.z = xyz
        target.pose.orientation.w = 1.0
        identity = (frame_id, tuple(xyz), valid)
        with self._lock:
            if (
                self._target_request_id == request_id
                and self._target_request_identity is not None
                and self._target_request_identity != identity
            ):
                self.get_logger().warn(
                    "TARGET_REQUEST_REJECTED: request_id was reused with different target data"
                )
                return
            is_new_request = self._target_request_id != request_id
            self._target = target
            self._target_monotonic = time.monotonic()
            self._target_is_valid = valid
            self._target_request_id = request_id
            self._target_request_identity = identity
            # Retransmissions of one request carry a refreshed timestamp but
            # must not consume a just-issued approval.  A different request ID
            # always invalidates the old one-task confirmation.
            if is_new_request:
                self._task_confirmation_deadline = None

    def _on_hardware_status(self, msg: String):
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn("ignoring invalid hardware status JSON")
            return
        with self._lock:
            previous_motion_enabled = bool(
                self._hardware_status.get("hardware_motion_enabled", False)
            )
            self._hardware_status = status
            gate_dropped = (
                self.backend == "hardware"
                and self._hardware_gate_watch_armed
                and time.monotonic()
                >= float(getattr(self, "_hardware_gate_watch_not_before", 0.0))
                and previous_motion_enabled
                and not bool(status.get("hardware_motion_enabled", False))
                and not self._expected_motion_gate_disarm
            )
        if gate_dropped:
            self._request_task_cancel(
                "hardware motion gate closed; task cancellation requested"
            )

    def _task_running(self) -> bool:
        return self._task_thread is not None and self._task_thread.is_alive()

    def start_task(self, origin: str) -> tuple[bool, str]:
        with self._lock:
            target_available = self._target is not None
            confirmation_deadline = self._task_confirmation_deadline
        if self._task_running():
            return False, "TASK_ALREADY_RUNNING"
        if not target_available:
            return False, "TARGET_NOT_RECEIVED"
        if (
            self.backend == "hardware"
            and not self.plan_only
            and self.require_operator_confirmation
        ):
            if confirmation_deadline is None or time.monotonic() > confirmation_deadline:
                return False, "TASK_CONFIRMATION_REQUIRED_OR_EXPIRED"
            # The approval is consumed by this one start and cannot carry over
            # to a later goal or task retry.
            with self._lock:
                self._task_confirmation_deadline = None
        with self._lock:
            # Confirmation normally ensures this is true.  Latch it per task
            # so an external bridge stop is caught even in a non-Action phase.
            self._hardware_gate_watch_armed = bool(
                self.backend == "hardware"
                and not self.plan_only
                and self._hardware_status.get("hardware_motion_enabled", False)
            )
            # The bridge status topic is periodic. A queued pre-arm ``false``
            # sample can arrive immediately after the synchronous SetBool
            # service response and otherwise look like a true->false operator
            # stop. During this short period the bridge still independently
            # rejects every Action unless its real motion gate is true.
            settle_s = max(0.0, float(self.config.get("motion_gate_status_settle_s", 1.0)))
            self._hardware_gate_watch_not_before = time.monotonic() + settle_s
            self._expected_motion_gate_disarm = False
        self._cancel_event.clear()
        self._task_thread = threading.Thread(
            target=self._run_task,
            args=(origin,),
            daemon=True,
        )
        self._task_thread.start()
        return True, "TASK_STARTED"

    def _on_start_service(self, request, response):
        del request
        response.success, response.message = self.start_task("service")
        return response

    def _on_target_ready(self, _request, response):
        """Provide an acknowledgement barrier for one-shot target publishers."""
        try:
            _target, age_s, valid = self.current_target()
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
            return response
        if not valid:
            response.success = False
            response.message = "TARGET_INVALID"
            return response
        if age_s > float(self.config["target_timeout_s"]):
            response.success = False
            response.message = f"STALE_TARGET age={age_s:.3f}s"
            return response
        response.success = True
        response.message = f"TARGET_READY age={age_s:.3f}s"
        return response

    def _on_confirm_next_task(self, _request, response):
        """Arm one hardware start for a short, explicit operator window."""
        if self.backend != "hardware" or self.plan_only:
            response.success = False
            response.message = "TASK_CONFIRMATION_NOT_REQUIRED_FOR_THIS_BACKEND"
            return response
        with self._lock:
            target_ready = self._target is not None and self._target_is_valid
            hardware_ready = bool(self._hardware_status.get("hardware_ready", False))
            motion_enabled = bool(
                self._hardware_status.get("hardware_motion_enabled", False)
            )
        if self._task_running():
            response.success = False
            response.message = "TASK_ALREADY_RUNNING"
            return response
        if not target_ready:
            response.success = False
            response.message = "TARGET_NOT_READY: publish stamped target then valid=true"
            return response
        try:
            _target, target_age_s, _valid = self.current_target()
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
            return response
        if target_age_s > float(self.config["target_timeout_s"]):
            response.success = False
            response.message = f"STALE_TARGET age={target_age_s:.3f}s"
            return response
        if not hardware_ready:
            response.success = False
            response.message = "HARDWARE_NOT_READY"
            return response
        if not motion_enabled:
            response.success = False
            response.message = "MOTION_GATE_DISABLED"
            return response
        ttl = max(1.0, self.operator_confirmation_ttl_s)
        with self._lock:
            self._task_confirmation_deadline = time.monotonic() + ttl
        response.success = True
        response.message = f"one task confirmed; call start within {ttl:.1f}s"
        return response

    def _request_task_cancel(self, detail: str) -> bool:
        """Cancel the manager and bridge after an operator/safety event."""
        # This helper is intentionally safe to call more than once: both the
        # cancel topic and a bridge gate-close status sample may describe the
        # same physical stop event.
        if not self._task_running():
            self.get_logger().warn(f"cancel ignored because no task is running: {detail}")
            return False
        self._cancel_event.set()
        with self._lock:
            self._hardware_gate_watch_armed = False
            goal_handle = self._active_goal_handle
        if goal_handle is not None:
            goal_handle.cancel_goal_async()
        self._request_hardware_stop_async()
        self.transition(TaskState.CANCELED, detail)
        return True

    def _on_cancel(self, msg: Bool):
        if not msg.data:
            return
        self._request_task_cancel("cancel request received")

    def _on_timer(self):
        if not self.args.auto_start or self._started_once:
            return
        if not self._task_running():
            self._started_once = True
            started, detail = self.start_task("auto")
            if not started:
                self._started_once = False
                self.get_logger().debug(f"auto start deferred: {detail}")

    def current_joint_positions(self, timeout_s: float):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                positions = dict(self._joint_positions)
                age = (
                    None
                    if self._joint_state_monotonic is None
                    else time.monotonic() - self._joint_state_monotonic
                )
            ready = all(name in positions for name in UPPER_ARM_1_JOINTS)
            if ready and age is not None and age <= timeout_s:
                return positions
            if self._cancel_event.is_set():
                raise RuntimeError("CANCELED_WAITING_FOR_JOINT_STATES")
            time.sleep(0.02)
        raise RuntimeError("JOINT_STATES_STALE_OR_INCOMPLETE")

    def current_target(self):
        with self._lock:
            target = deepcopy(self._target)
            received = self._target_monotonic
            target_is_valid = self._target_is_valid
        if target is None or received is None:
            raise RuntimeError("TARGET_NOT_RECEIVED")
        stamp = target.header.stamp
        stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        now_ns = self.get_clock().now().nanoseconds
        if self.backend == "hardware" and stamp_ns <= 0:
            raise RuntimeError("TARGET_TIMESTAMP_REQUIRED_FOR_HARDWARE")
        if stamp_ns > 0 and now_ns >= stamp_ns:
            return target, (now_ns - stamp_ns) * 1e-9, target_is_valid
        # A zero or future timestamp can occur during Gazebo clock startup.
        # Fall back to local receipt age, while still preserving a finite
        # freshness bound for all target sources.
        return target, max(0.0, time.monotonic() - received), target_is_valid

    def wait_future(self, future, timeout_s: float, description: str):
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            if self._cancel_event.is_set():
                raise RuntimeError(f"CANCELED_{description}")
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError(f"TIMEOUT_{description}")
        return future.result()

    @staticmethod
    def wait_future_uninterruptible(future, timeout_s: float, description: str):
        """Wait for safety cleanup even after the task cancel event is set."""
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError(f"TIMEOUT_{description}")
        return future.result()

    def _request_hardware_stop_async(self) -> None:
        if self.backend != "hardware" or self.plan_only or self.stop_client is None:
            return
        if not self.stop_client.wait_for_service(timeout_sec=0.0):
            self.get_logger().error("hardware stop service is unavailable")
            return
        future = self.stop_client.call_async(Trigger.Request())

        def _log_stop(done):
            try:
                result = done.result()
                if result is None or not result.success:
                    self.get_logger().error(
                        "hardware stop was not acknowledged: "
                        + ("no response" if result is None else result.message)
                    )
            except Exception as exc:
                self.get_logger().error(f"hardware stop service failed: {exc}")

        future.add_done_callback(_log_stop)

    def _request_hardware_stop_wait(self, reason: str) -> None:
        if self.backend != "hardware" or self.plan_only or self.stop_client is None:
            return
        if not self.stop_client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"SAFE_STOP_SERVICE_UNAVAILABLE {reason}")
        result = self.wait_future_uninterruptible(
            self.stop_client.call_async(Trigger.Request()),
            float(self.config.get("safe_stop_wait_s", 2.0)) + 1.0,
            "HARDWARE_STOP",
        )
        if result is None or not result.success:
            raise RuntimeError(
                "SAFE_STOP_NOT_ACKNOWLEDGED "
                + ("no response" if result is None else result.message)
            )

    def _disarm_hardware_motion(self, reason: str) -> None:
        """Close the software gate after every terminal hardware task state."""
        if self.backend != "hardware" or self.plan_only or self.motion_gate_client is None:
            return
        # This transition is made by this manager during terminal cleanup,
        # rather than an external safety stop.  Keep the gate watcher quiet
        # until this task thread has finished publishing its result.
        with self._lock:
            self._expected_motion_gate_disarm = True
        if not self.motion_gate_client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"MOTION_GATE_SERVICE_UNAVAILABLE {reason}")
        request = SetBool.Request()
        request.data = False
        result = self.wait_future_uninterruptible(
            self.motion_gate_client.call_async(request),
            float(self.config.get("safe_stop_wait_s", 2.0)) + 1.0,
            "MOTION_GATE_DISABLE",
        )
        if result is None or not result.success:
            raise RuntimeError(
                "MOTION_GATE_DISABLE_FAILED "
                + ("no response" if result is None else result.message)
            )
        # The bridge publishes authoritative status asynchronously.  Preserve
        # the terminal result's truthfulness even if the next status topic
        # sample has not arrived yet.
        with self._lock:
            self._hardware_status["hardware_motion_enabled"] = False

    def execute_trajectory(self, trajectory, stage: str):
        if self.plan_only:
            self.get_logger().info(f"{stage}: plan-only; action goal was not sent")
            return
        if self.backend == "hardware" and stage in {"z_raise", "z_lower"}:
            # Do not turn sub-millimetre ORG/encoder repeatability into two
            # blocking RS485 moves.  Verify the entire Z plan is negligible,
            # not merely its final point, before safely skipping it.
            current = self.current_joint_positions(float(self.config["joint_state_timeout_s"]))
            z_index = list(trajectory.joint_names).index("upper_arm_1_z_joint")
            z_tolerance = float(self.config.get("z_no_motion_tolerance_m", 0.0))
            z_deltas = [
                abs(float(point.positions[z_index]) - float(current["upper_arm_1_z_joint"]))
                for point in trajectory.points
            ]
            if z_deltas and max(z_deltas) <= z_tolerance:
                self.get_logger().info(
                    f"{stage}: verified negligible Z plan; action skipped "
                    f"(maximum_delta={max(z_deltas):.6f} m)"
                )
                return
        if self.backend == "hardware" and len(trajectory.points) < 2:
            # A one-point MoveIt response is safe to skip only when its
            # endpoint is truly already at the current physical position.  Do
            # not silently turn a small-but-real Z correction into no motion:
            # the hardware bridge cannot execute an under-specified one-point
            # FollowJointTrajectory safely.
            if not trajectory.points:
                raise RuntimeError(f"UNSAFE_EMPTY_TRAJECTORY stage={stage}")
            current = self.current_joint_positions(
                float(self.config["joint_state_timeout_s"])
            )
            endpoint = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
            differences = {
                name: abs(float(endpoint[name]) - float(current[name]))
                for name in trajectory.joint_names
            }
            no_motion_tolerance = {
                name: float(
                    self.config.get(
                        "z_no_motion_tolerance_m"
                        if name == "upper_arm_1_z_joint"
                        else "planar_no_motion_tolerance_rad",
                        self.config["joint_goal_tolerance"],
                    )
                )
                for name in trajectory.joint_names
            }
            if all(differences[name] <= no_motion_tolerance[name] for name in differences):
                self.get_logger().info(
                    f"{stage}: verified no-motion plan; action goal was not sent"
                )
                return
            raise RuntimeError(
                f"UNSAFE_SINGLE_POINT_TRAJECTORY stage={stage} "
                f"maximum_delta={max(differences.values()):.6f}"
            )
        if not self.action_client.wait_for_server(
            timeout_sec=float(self.config["moveit_timeout_s"])
        ):
            raise RuntimeError("CONTROLLER_ACTION_UNAVAILABLE")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = self.hardware_backend_trajectory(trajectory, stage)
        send_future = self.action_client.send_goal_async(goal)
        goal_handle = self.wait_future(
            send_future, float(self.config["execution_timeout_s"]), f"ACTION_ACCEPT_{stage}"
        )
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"ACTION_REJECTED stage={stage}")
        with self._lock:
            self._active_goal_handle = goal_handle
        try:
            result_future = goal_handle.get_result_async()
            try:
                result_wrap = self.wait_future(
                    result_future,
                    float(self.config["execution_timeout_s"]),
                    f"ACTION_RESULT_{stage}",
                )
            except RuntimeError as exc:
                # A manager-side timeout/cancel must first request cancellation
                # of the Action and receive the bridge's safe-stop ACK before
                # this task is allowed to report a terminal state.
                goal_handle.cancel_goal_async()
                self._request_hardware_stop_wait(f"{stage}: {exc}")
                raise
            result = result_wrap.result
            if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
                # A bridge-local operator stop deliberately aborts the ROS
                # Action (the client did not necessarily send a ROS Action
                # cancel request), but its error string is still an explicit
                # cancellation condition.  Preserve that distinction so the
                # task reaches a prompt CANCELED result rather than waiting
                # for its normal execution timeout or reporting a misleading
                # generic action failure.
                if str(result.error_string).startswith(("CANCELED", "MOTION_DISABLED")):
                    raise RuntimeError(
                        f"CANCELED_ACTION stage={stage} message={result.error_string}"
                    )
                raise RuntimeError(
                    f"ACTION_FAILED stage={stage} code={result.error_code} "
                    f"message={result.error_string}"
                )
        finally:
            with self._lock:
                self._active_goal_handle = None

    def hardware_backend_trajectory(self, trajectory, stage: str):
        """Project MoveIt's four-axis group trajectory for the hardware Action.

        The real bridge deliberately accepts only a Z-only or a planar-only
        trajectory.  MoveIt still plans the complete group so it can apply the
        same collision model and state constraints as Gazebo; this method is
        the single, explicit boundary that selects the phase's moving axes.
        """
        if self.backend != "hardware":
            return trajectory
        z_only_stages = {"z_raise", "z_lower"}
        planar_stages = {"approach", "retract", "feed_cycle"}
        if stage in z_only_stages:
            names = ("upper_arm_1_z_joint",)
        elif stage in planar_stages:
            names = tuple(name for name in UPPER_ARM_1_JOINTS if name != "upper_arm_1_z_joint")
        else:
            raise RuntimeError(f"UNSUPPORTED_TRAJECTORY stage={stage}")
        source_names = list(trajectory.joint_names)
        if any(name not in source_names for name in names):
            raise RuntimeError(f"UNSUPPORTED_TRAJECTORY missing phase joints stage={stage}")
        indexes = [source_names.index(name) for name in names]
        projected = JointTrajectory()
        projected.header = trajectory.header
        projected.joint_names = list(names)
        for source in trajectory.points:
            point = JointTrajectoryPoint()
            point.positions = [source.positions[index] for index in indexes]
            if len(source.velocities) == len(source_names):
                point.velocities = [source.velocities[index] for index in indexes]
            if len(source.accelerations) == len(source_names):
                point.accelerations = [source.accelerations[index] for index in indexes]
            point.time_from_start = source.time_from_start
            projected.points.append(point)
        return projected

    def verify_goal(self, goal, stage: str):
        deadline = time.monotonic() + float(self.config["execution_timeout_s"])
        planar_tolerance = float(
            self.config.get("planar_tracking_tolerance_rad", self.config["joint_tracking_tolerance"])
        )
        z_tolerance = float(
            self.config.get("z_tracking_tolerance_m", self.config["joint_tracking_tolerance"])
        )
        while time.monotonic() < deadline:
            current = self.current_joint_positions(float(self.config["joint_state_timeout_s"]))
            errors = {
                name: abs(float(current[name]) - float(goal[name]))
                for name in UPPER_ARM_1_JOINTS
            }
            accepted = all(
                error <= (z_tolerance if name == "upper_arm_1_z_joint" else planar_tolerance)
                for name, error in errors.items()
            )
            if accepted:
                self.get_logger().info(
                    f"{stage}: verified maximum joint error {max(errors.values()):.6f}"
                )
                return current
            if self._cancel_event.is_set():
                raise RuntimeError(f"CANCELED_VERIFY_{stage}")
            time.sleep(0.05)
        raise RuntimeError(f"TRACKING_ERROR stage={stage}")

    def plan_execute_verify(
        self,
        current,
        goal,
        plan_state: str,
        execute_state: str,
        label: str,
        progress: float,
        fixed_z: float | None = None,
        fixed_joints: dict[str, float] | None = None,
    ):
        self.transition(plan_state, label, progress)
        started = time.monotonic()
        trajectory = self.planner.plan(
            current,
            goal,
            label,
            self._cancel_event,
            fixed_z=fixed_z,
            fixed_joints=fixed_joints,
        )
        self.get_logger().info(
            f"{label}: planned {len(trajectory.points)} points in "
            f"{time.monotonic() - started:.3f}s"
        )
        self._run_metrics["trajectories"][label] = trajectory_fingerprint(trajectory)
        self._run_metrics["planning_s"] += time.monotonic() - started
        self.transition(execute_state, label, progress)
        execution_started = time.monotonic()
        self.execute_trajectory(trajectory, label)
        self._run_metrics["execution_s"] += time.monotonic() - execution_started
        if self.plan_only:
            return dict(goal)
        return self.verify_goal(goal, label)

    def plan_timed_planar_cycle(self, current, feed_goal, retract_goal):
        """Collision-check each planar leg, then submit one exact-timed cycle."""
        self.transition(TaskState.PLAN_APPROACH, "strict timed planar cycle", 0.48)
        started = time.monotonic()
        fixed_z = float(feed_goal["upper_arm_1_z_joint"])
        approach = self.planner.plan(
            current, feed_goal, "approach", self._cancel_event, fixed_z=fixed_z
        )
        # Plan the return from the exact terminal point of the already
        # accepted outbound path, not merely from the nominal IK goal.  This
        # removes a goal-tolerance-sized position step at the 5 s / 7 s
        # boundary of the combined 12-second reference.
        retract_start = dict(current)
        approach_names = list(approach.joint_names)
        retract_start.update(
            {
                name: float(approach.points[-1].positions[approach_names.index(name)])
                for name in UPPER_ARM_1_JOINTS
            }
        )
        retract = self.planner.plan(
            retract_start, retract_goal, "retract", self._cancel_event, fixed_z=fixed_z
        )
        cycle = concatenate_feed_cycle(
            approach, retract, float(self.config["feed_hold_time_s"])
        )
        elapsed_planning = time.monotonic() - started
        expected_duration = (
            float(self.config["stage_duration_s"]["approach"])
            + float(self.config["feed_hold_time_s"])
            + float(self.config["stage_duration_s"]["retract"])
        )
        actual_duration = trajectory_time_seconds(cycle.points[-1])
        if abs(actual_duration - expected_duration) > 1.0e-6:
            raise RuntimeError(
                f"STRICT_CYCLE_DURATION_MISMATCH actual={actual_duration:.6f} "
                f"expected={expected_duration:.6f}"
            )
        self.get_logger().info(
            f"strict feed cycle: {len(cycle.points)} points, duration={actual_duration:.3f}s"
        )
        self._run_metrics["trajectories"]["approach"] = trajectory_fingerprint(approach)
        self._run_metrics["trajectories"]["retract"] = trajectory_fingerprint(retract)
        self._run_metrics["trajectories"]["feed_cycle"] = trajectory_fingerprint(cycle)
        self._run_metrics["planning_s"] += elapsed_planning
        self.transition(TaskState.EXECUTE_APPROACH, "strict timed planar cycle", 0.58)
        execution_started = time.monotonic()
        self.execute_trajectory(cycle, "feed_cycle")
        self._run_metrics["execution_s"] += time.monotonic() - execution_started
        if self.plan_only:
            return dict(retract_goal)
        self._run_metrics["simulated_feed_executed"] = True
        return self.verify_goal(retract_goal, "strict_feed_cycle")

    def publish_result(
        self,
        success: bool,
        stage: str,
        message: str,
        started: float,
        target=None,
        failed_stage: str = "",
    ):
        ended_wall_ns = time.time_ns()
        start_joints = self._run_metrics.get("start_joints", {})
        end_joints = self._run_metrics.get("end_joints", {})
        payload = {
            "run_id": self._run_metrics["run_id"],
            "mission_id": self._run_metrics["run_id"],
            "station_id": self.config.get("station_id"),
            "target_id": self.config.get("target_id"),
            "arm_name": self.config.get("arm_name"),
            "success": bool(success),
            "stage": stage,
            "message": message,
            "error_code": "" if success else message.split(" ", 1)[0],
            "error_message": "" if success else message,
            "failed_stage": failed_stage,
            "canceled": stage == TaskState.CANCELED,
            "simulated_feed_executed": self._run_metrics["simulated_feed_executed"],
            "start_wall_time_ns": self._run_metrics["start_wall_time_ns"],
            "end_wall_time_ns": ended_wall_ns,
            "elapsed_s": time.monotonic() - started,
            "planning_s": self._run_metrics["planning_s"],
            "execution_s": self._run_metrics["execution_s"],
            "trajectories": self._run_metrics["trajectories"],
            "timestamp_ns": self.get_clock().now().nanoseconds,
            "start_joint_positions": start_joints,
            "end_joint_positions": end_joints,
            "backend": self.backend,
            "plan_only": self.plan_only,
            "hardware_motion_enabled": bool(
                self._hardware_status.get("hardware_motion_enabled", False)
            ),
            "hardware_ready": bool(self._hardware_status.get("hardware_ready", False)),
            "maximum_tracking_error": float(
                self._hardware_status.get("can", {}).get("max_tracking_error", 0.0)
            ),
            "can_communication_status": self._hardware_status.get("can", {}).get("online", None),
            "rs485_communication_status": self._hardware_status.get("rs485", {}).get(
                "online", None
            ),
            "homed": bool(self._hardware_status.get("homed", False)),
        }
        if target is not None:
            payload["frame_id"] = target.frame_id
            payload["target_xyz_m"] = list(target.xyz)
            payload["feed_xyz_m"] = list(target.feed_xyz)
            payload["target_offset_m"] = target.offset_from_nominal_m
        try:
            path = self.result_store.write(payload)
            payload["result_path"] = str(path)
            self._last_result_path = path
        except Exception as exc:
            payload["result_persistence_error"] = str(exc)
            self.get_logger().error(f"result persistence failed: {exc}")
        output = String()
        output.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.result_pub.publish(output)

    def _run_task(self, origin: str):
        started = time.monotonic()
        validated_target = None
        self._run_metrics = {
            "run_id": self.result_store.new_run_id(),
            "origin": origin,
            "start_wall_time_ns": time.time_ns(),
            "start_joints": {},
            "end_joints": {},
            "planning_s": 0.0,
            "execution_s": 0.0,
            "trajectories": {},
            "simulated_feed_executed": False,
        }
        try:
            check_detail = (
                "Gazebo controller and MoveIt availability check"
                if self.backend == "gazebo"
                else "hardware backend status and MoveIt availability check"
            )
            self.transition(TaskState.HARDWARE_CHECK, check_detail, 0.02)
            self.planner.wait_ready(float(self.config["moveit_timeout_s"]))
            if not self.plan_only and not self.action_client.wait_for_server(
                timeout_sec=float(self.config["moveit_timeout_s"])
            ):
                raise RuntimeError("CONTROLLER_ACTION_UNAVAILABLE")
            if self.backend == "hardware" and not self.plan_only:
                with self._lock:
                    hardware_status = dict(self._hardware_status)
                if not hardware_status.get("hardware_ready", False):
                    raise RuntimeError("HARDWARE_NOT_READY")

            self.transition(
                TaskState.HOME_OR_READY_CHECK,
                "reading current four-axis joint state",
                0.05,
            )
            current = self.current_joint_positions(float(self.config["joint_state_timeout_s"]))
            self._run_metrics["start_joints"] = {
                name: float(current[name]) for name in UPPER_ARM_1_JOINTS
            }
            base_position = current.get("base_linear_joint")
            if base_position is not None:
                base_error = abs(base_position - float(self.config["station_base_x_m"]))
                if base_error > 0.01:
                    raise RuntimeError(
                        f"STATION_BASE_MISMATCH current={base_position:.4f} "
                        f"expected={self.config['station_base_x_m']:.4f}"
                    )

            self.transition(TaskState.VALIDATE_TARGET, "validating runtime target", 0.10)
            target_msg, age, target_is_valid = self.current_target()
            validated_target = self.validator.validate(target_msg, age, target_is_valid)
            feed_goal = solve_upper_arm_1_feed_joints(
                validated_target.feed_xyz,
                float(self.config["station_base_x_m"]),
                float(self.config["z_safe_min_m"]),
                float(self.config["z_safe_max_m"]),
            )

            z_goal = {name: float(current[name]) for name in UPPER_ARM_1_JOINTS}
            z_goal["upper_arm_1_z_joint"] = feed_goal["upper_arm_1_z_joint"]
            current = self.plan_execute_verify(
                current,
                z_goal,
                TaskState.PLAN_Z_RAISE,
                TaskState.EXECUTE_Z_RAISE,
                "z_raise",
                0.25,
                fixed_joints={
                    name: float(current[name])
                    for name in UPPER_ARM_1_JOINTS
                    if name != "upper_arm_1_z_joint"
                },
            )
            # The Z phase is completed before the planar phase.  Read back
            # the *actual* Z position and hold that exact value in every
            # planar MoveIt request.  Holding the requested target instead
            # can make OMPL reject the plan when the measured Z error is still
            # within the physical tracking tolerance but outside MoveIt's much
            # tighter goal tolerance.  It would also make the planar-only
            # hardware Action ignore an unexecuted Z correction.
            planar_feed_goal = dict(feed_goal)
            planar_feed_goal["upper_arm_1_z_joint"] = float(
                current["upper_arm_1_z_joint"]
            )
            retract_goal = {
                # Keep the measured Z state fixed during the planar stroke;
                # see the matching approach rationale above.
                "upper_arm_1_z_joint": float(planar_feed_goal["upper_arm_1_z_joint"]),
                **{
                    name: float(value)
                    for name, value in self.config["retracted_joint_positions"].items()
                },
            }
            if bool(self.config.get("strict_planar_cycle_timing", False)):
                # Both legs remain independently collision-checked.  Only
                # their action submission changes: one CSP stream carries the
                # exact 5 s / 2 s / 5 s timing without a hand-off pause.
                current = self.plan_timed_planar_cycle(
                    current, planar_feed_goal, retract_goal
                )
            else:
                current = self.plan_execute_verify(
                    current,
                    planar_feed_goal,
                    TaskState.PLAN_APPROACH,
                    TaskState.EXECUTE_APPROACH,
                    "approach",
                    0.48,
                    fixed_z=planar_feed_goal["upper_arm_1_z_joint"],
                )

                self.transition(
                    TaskState.VERIFY_FEED_POSE, "verifying planned feed joint goal", 0.58
                )
                if self.plan_only:
                    current = dict(feed_goal)
                    self.transition(TaskState.FEED_HOLD, "plan-only: feed hold skipped", 0.65)
                else:
                    current = self.verify_goal(feed_goal, "feed_pose")
                    self.transition(TaskState.FEED_HOLD, "simulated feeding hold", 0.65)
                    hold_deadline = time.monotonic() + float(self.config["feed_hold_time_s"])
                    while time.monotonic() < hold_deadline:
                        if self._cancel_event.is_set():
                            raise RuntimeError("CANCELED_FEED_HOLD")
                        time.sleep(0.02)
                    self._run_metrics["simulated_feed_executed"] = True
                current = self.plan_execute_verify(
                    current,
                    retract_goal,
                    TaskState.PLAN_RETRACT,
                    TaskState.EXECUTE_RETRACT,
                    "retract",
                    0.78,
                    fixed_z=retract_goal["upper_arm_1_z_joint"],
                )
            # Retract verification uses the hardware tracking tolerance. Its
            # measured planar endpoint can therefore differ from the nominal
            # YAML retract point by a few 1e-4 rad, while MoveIt's fixed-joint
            # planning tolerance is deliberately much tighter. For the final
            # Z-only descent, lock the *measured* post-retract planar pose and
            # change only Z; otherwise the goal and path constraints can have
            # no overlap even though retract succeeded safely.
            lower_goal = {name: float(current[name]) for name in UPPER_ARM_1_JOINTS}
            lower_goal["upper_arm_1_z_joint"] = float(self.config["z_lower_m"])
            current = self.plan_execute_verify(
                current,
                lower_goal,
                TaskState.PLAN_Z_LOWER,
                TaskState.EXECUTE_Z_LOWER,
                "z_lower",
                0.92,
                fixed_joints={
                    name: float(current[name])
                    for name in UPPER_ARM_1_JOINTS
                    if name != "upper_arm_1_z_joint"
                },
            )
            # A completed multi-phase task must not leave the software gate
            # armed for a later accidental start.  This preserves CAN's final
            # holding reference; it is not a drive-disable command.
            self._disarm_hardware_motion("successful task")
            self.transition(TaskState.SAVE_RESULT, "publishing successful station result", 0.98)
            self._run_metrics["end_joints"] = {
                name: float(current[name]) for name in UPPER_ARM_1_JOINTS
            }
            self.publish_result(
                True, TaskState.DONE, "single station completed", started, validated_target
            )
            self.transition(TaskState.DONE, "single station completed", 1.0)
        except Exception as exc:
            message = str(exc)
            cleanup_errors = []
            if self.backend == "hardware" and not self.plan_only:
                try:
                    self._request_hardware_stop_wait(f"task terminal: {message}")
                except Exception as cleanup_exc:
                    cleanup_errors.append(str(cleanup_exc))
                try:
                    self._disarm_hardware_motion("failed or canceled task")
                except Exception as cleanup_exc:
                    cleanup_errors.append(str(cleanup_exc))
            if cleanup_errors:
                message += "; SAFETY_CLEANUP=" + " | ".join(cleanup_errors)
            canceled = message.startswith("CANCELED") or self._cancel_event.is_set()
            state = TaskState.CANCELED if canceled else TaskState.ERROR
            try:
                current = self.current_joint_positions(
                    float(self.config["joint_state_timeout_s"])
                )
                self._run_metrics["end_joints"] = {
                    name: float(current[name]) for name in UPPER_ARM_1_JOINTS
                }
            except Exception:
                pass
            self.publish_result(
                False,
                state,
                message,
                started,
                validated_target,
                failed_stage=self.state,
            )
            self.transition(state, message, 1.0)
        finally:
            with self._lock:
                self._task_confirmation_deadline = None
                self._hardware_gate_watch_armed = False
                self._hardware_gate_watch_not_before = 0.0
                self._expected_motion_gate_disarm = False


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/single_station_test.yaml")
    parser.add_argument(
        "--auto-start",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Start once after receiving a valid target. Default is true for Gazebo integration.",
    )
    return parser.parse_args(remove_ros_args(args=argv))


def main(argv=None):
    raw = sys.argv[1:] if argv is None else argv
    rclpy.init(args=raw)
    node = None
    try:
        node = StationTaskManager(parse_args(raw))
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
