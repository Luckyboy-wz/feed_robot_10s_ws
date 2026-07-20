#!/usr/bin/python3

import argparse
import csv
import json
import math
from pathlib import Path
import struct
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


SCRIPT_DIR = Path(__file__).resolve().parent
SOURCE_ROOT = SCRIPT_DIR.parent if SCRIPT_DIR.name == "scripts" else SCRIPT_DIR
HARDWARE_ROOT = next(
    (path for path in (SOURCE_ROOT / "hardware", SCRIPT_DIR / "hardware") if path.exists()),
    SOURCE_ROOT / "hardware",
)
if str(HARDWARE_ROOT) not in sys.path:
    sys.path.insert(0, str(HARDWARE_ROOT))

from hardware_lock import DeviceLock  # noqa: E402


DEFAULT_CAN_LOCK_FILE = "/tmp/feed_robot_upper_arm1_can.lock"


class Rs04UsbcanSerialDriver(Node):
    def __init__(self, args):
        super().__init__("rs04_usbcan_serial_driver")
        self.args = args
        self.serial = None
        self.device_lock = None
        self.frame_count = 0
        self.current_raw_targets = {}
        self.telemetry_file = None
        self.telemetry_writer = None
        self.telemetry_start_time = time.monotonic()
        self.telemetry_previous_time = {}
        self.telemetry_previous_source_velocity = {}
        self.telemetry_sample_count = 0
        self.telemetry_deferred_count = 0
        self.last_stream_command_time = None
        self.telemetry_can_ids = self.resolve_telemetry_can_ids()
        self.telemetry_can_index = 0
        self.telemetry_joint_map = self.load_telemetry_joint_map()
        self.stale_stream_command_count = 0
        self.stream_timing_file = None
        self.stream_timing_writer = None
        self.stream_timing_start = time.monotonic()
        try:
            if args.enable_bus:
                self.serial = self.open_serial()
            # A trajectory stream must never replay a backlog of old position
            # references.  Keep only the newest pending message while the serial
            # callback is busy.
            self.sub = self.create_subscription(String, args.topic, self.on_command, 1)
            self.status_pub = self.create_publisher(String, args.status_topic, 10)
            if self.telemetry_can_ids and args.telemetry_rate > 0.0:
                self.setup_telemetry()
            self.setup_stream_timing()
            mode = "BUS ENABLED" if args.enable_bus else "dry-run"
            self.get_logger().info(
                f"RS04 USB-CAN serial driver listening on {args.topic} ({mode})"
            )
        except Exception:
            self.close_transport()
            raise

    def setup_telemetry(self):
        if self.serial is None:
            self.get_logger().warn("Telemetry requested but bus is not enabled; no samples will be recorded")
            return

        output_path = Path(self.args.telemetry_output).expanduser()
        if not output_path.is_absolute():
            output_path = Path.cwd() / output_path
        output_path.parent.mkdir(parents=True, exist_ok=True)
        self.telemetry_file = output_path.open("w", newline="", encoding="utf-8")
        self.telemetry_writer = csv.writer(self.telemetry_file)
        self.telemetry_writer.writerow(
            [
                "time_s",
                "can_id",
                "joint_name",
                "raw_position_rad",
                "raw_velocity_rad_s",
                "source_position_rad",
                "source_velocity_rad_s",
                "source_acceleration_rad_s2",
                "source_target_rad",
                "position_error_rad",
            ]
        )
        total_sample_rate = self.args.telemetry_rate * len(self.telemetry_can_ids)
        self.telemetry_timer = self.create_timer(
            1.0 / total_sample_rate,
            self.sample_telemetry,
        )
        self.get_logger().info(
            "Telemetry enabled: "
            "CAN IDs " + ",".join(str(item) for item in self.telemetry_can_ids) + ", "
            f"{self.args.telemetry_rate:.1f} Hz per motor -> {output_path}"
        )

    def setup_stream_timing(self):
        path_text = str(self.args.stream_timing_output).strip()
        if not path_text:
            return
        output_path = Path(path_text).expanduser()
        if not output_path.is_absolute():
            output_path = Path.cwd() / output_path
        output_path.parent.mkdir(parents=True, exist_ok=True)
        self.stream_timing_file = output_path.open("w", newline="", encoding="utf-8")
        self.stream_timing_writer = csv.writer(self.stream_timing_file)
        self.stream_timing_writer.writerow(["time_s", "can_id", "raw_target_rad"])
        self.get_logger().info(f"Streaming command timing -> {output_path}")

    def sample_telemetry(self):
        now = time.monotonic()
        if self.telemetry_guard_active(
            self.last_stream_command_time,
            now,
            self.args.telemetry_stream_guard,
        ):
            # Parameter reads are synchronous on this adapter and can occupy the
            # single ROS/serial callback for tens of milliseconds.  Defer them
            # while CSP references are active so measurement cannot disturb the
            # control stream it is intended to observe.
            self.telemetry_deferred_count += 1
            return

        can_id = self.telemetry_can_ids[self.telemetry_can_index]
        self.telemetry_can_index = (self.telemetry_can_index + 1) % len(self.telemetry_can_ids)
        raw_position = self.read_rs04_parameter(
            can_id,
            0x7019,
            "float",
            self.args.telemetry_timeout,
        )
        raw_velocity = self.read_rs04_parameter(
            can_id,
            0x701B,
            "float",
            self.args.telemetry_timeout,
        )
        if raw_position is None or raw_velocity is None:
            self.get_logger().warn(
                f"telemetry CAN ID {can_id}: read failed "
                f"pos={raw_position is not None}, vel={raw_velocity is not None}"
            )
            return

        now = time.monotonic()
        time_s = now - self.telemetry_start_time
        joint_config = self.telemetry_joint_map.get(can_id, {})
        joint_name = str(joint_config.get("joint_name", f"can_id_{can_id}"))
        scale = float(joint_config.get("position_scale", self.args.telemetry_position_scale))
        offset = float(joint_config.get("position_offset", self.args.telemetry_position_offset))
        period = abs(float(self.args.telemetry_zero_period))
        if abs(scale) <= 1.0e-9:
            source_position = raw_position
            source_velocity = raw_velocity
        else:
            source_position = self.normalize_source_position((raw_position - offset) / scale, period)
            source_velocity = raw_velocity / scale

        source_acceleration = 0.0
        previous_time = self.telemetry_previous_time.get(can_id)
        previous_velocity = self.telemetry_previous_source_velocity.get(can_id)
        if previous_time is not None and previous_velocity is not None:
            dt = now - previous_time
            if dt > 1.0e-6:
                source_acceleration = (
                    source_velocity - previous_velocity
                ) / dt

        self.telemetry_previous_time[can_id] = now
        self.telemetry_previous_source_velocity[can_id] = source_velocity
        self.telemetry_sample_count += 1

        raw_target = self.current_raw_targets.get(can_id)
        if raw_target is None or abs(scale) <= 1.0e-9:
            source_target = None
            position_error = None
        else:
            source_target = self.normalize_source_position((raw_target - offset) / scale, period)
            position_error = self.shortest_delta(source_position, source_target, period)

        if self.telemetry_writer is not None:
            self.telemetry_writer.writerow(
                [
                    f"{time_s:.6f}",
                    can_id,
                    joint_name,
                    f"{raw_position:.8f}",
                    f"{raw_velocity:.8f}",
                    f"{source_position:.8f}",
                    f"{source_velocity:.8f}",
                    f"{source_acceleration:.8f}",
                    "" if source_target is None else f"{source_target:.8f}",
                    "" if position_error is None else f"{position_error:.8f}",
                ]
            )
            if (
                self.args.telemetry_flush_every > 0
                and self.telemetry_sample_count % self.args.telemetry_flush_every == 0
            ):
                self.telemetry_file.flush()

        if (
            self.args.telemetry_log_every > 0
            and self.telemetry_sample_count % self.args.telemetry_log_every == 0
        ):
            self.get_logger().info(
                f"telemetry CAN ID {can_id}: "
                f"source_pos={source_position:+.4f} rad, "
                f"source_vel={source_velocity:+.4f} rad/s, "
                f"source_acc={source_acceleration:+.4f} rad/s^2"
                + (
                    ""
                    if position_error is None
                    else f", track_err={position_error:+.4f} rad"
                )
            )

    def resolve_telemetry_can_ids(self):
        text = str(self.args.telemetry_can_ids).strip()
        if text:
            can_ids = []
            for item in text.split(","):
                item = item.strip()
                if not item:
                    continue
                can_id = int(item, 0)
                if can_id < 1 or can_id > 127:
                    raise RuntimeError(f"Telemetry CAN ID out of range: {can_id}")
                if can_id not in can_ids:
                    can_ids.append(can_id)
            return can_ids
        if self.args.telemetry_can_id > 0:
            return [int(self.args.telemetry_can_id)]
        return []

    def load_telemetry_joint_map(self):
        path_text = str(self.args.telemetry_hardware_config).strip()
        if not path_text:
            return {}
        path = Path(path_text).expanduser()
        if not path.exists():
            raise RuntimeError(f"Telemetry hardware config does not exist: {path}")
        with path.open("r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}
        mapping = {}
        for joint_name, joint_config in config.get("can", {}).get("joints", {}).items():
            can_id = joint_config.get("can_id")
            if can_id is None:
                continue
            mapping[int(can_id)] = {
                "joint_name": joint_name,
                "position_scale": float(joint_config.get("position_scale", 1.0)),
                "position_offset": float(joint_config.get("position_offset", 0.0)),
            }
        return mapping

    def open_serial(self):
        self.device_lock = DeviceLock(DEFAULT_CAN_LOCK_FILE, "rs04_usbcan_serial_driver")
        self.device_lock.acquire()
        try:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError("pyserial is required for --enable-bus") from exc

            return serial.Serial(
                port=self.args.port,
                baudrate=self.args.baudrate,
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=self.args.timeout,
            )
        except Exception:
            self.close_transport()
            raise

    def close_transport(self):
        try:
            if self.serial is not None:
                self.serial.close()
                self.serial = None
        finally:
            if self.device_lock is not None:
                self.device_lock.release()
                self.device_lock = None

    def destroy_node(self):
        self.close_transport()
        return super().destroy_node()

    def on_command(self, msg):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f"Invalid JSON command: {exc}")
            return

        if self.should_drop_stale_stream_command(payload):
            return

        command_ok = True
        for command in payload.get("commands", []):
            for frame in command.get("protocol_frames", []):
                if frame.get("protocol") != "rs04_private_can":
                    continue
                if frame.get("operation") == "smart_home":
                    result = self.handle_smart_home(frame)
                    command_ok = result is not False and command_ok
                    continue
                if frame.get("operation") == "smart_position":
                    result = self.handle_smart_position(frame)
                    command_ok = result is not False and command_ok
                    continue
                if frame.get("operation") == "read_feedback":
                    self.handle_read_feedback(frame)
                    continue
                if frame.get("operation") == "wait_home_complete":
                    self.handle_wait_home_complete(frame)
                    continue
                if frame.get("operation") == "write_parameter" and frame.get("index") in (
                    "0x7017",
                    "0x7024",
                    "0x7025",
                ):
                    result = self.send_float_motion_param_with_verify(frame)
                    command_ok = result is not False and command_ok
                    continue
                raw = self.build_usbcan_frame(frame)
                self.send_or_log(frame, raw)
        self.publish_command_completion(payload, command_ok)

    def should_drop_stale_stream_command(self, payload):
        if self.args.max_stream_command_age <= 0.0 or payload.get("completion_token"):
            return False
        is_streaming = any(
            frame.get("operation") == "smart_position" or frame.get("streaming")
            for command in payload.get("commands", [])
            for frame in command.get("protocol_frames", [])
        )
        if not is_streaming:
            return False
        stamp = payload.get("stamp", {})
        if "sec" not in stamp or "nanosec" not in stamp:
            return False
        stamp_ns = int(stamp["sec"]) * 1_000_000_000 + int(stamp["nanosec"])
        age = (self.get_clock().now().nanoseconds - stamp_ns) / 1.0e9
        if age <= self.args.max_stream_command_age:
            return False
        self.stale_stream_command_count += 1
        if self.stale_stream_command_count == 1 or self.stale_stream_command_count % 100 == 0:
            self.get_logger().warn(
                f"Dropped stale CSP command age={age * 1000.0:.1f} ms "
                f"(count={self.stale_stream_command_count})"
            )
        return True

    def publish_command_completion(self, payload, ok):
        token = payload.get("completion_token")
        if token is None:
            return
        msg = String()
        msg.data = json.dumps(
            {
                "event": str(payload.get("completion_event", "command_complete")),
                "token": str(token),
                "ok": bool(ok),
                "segment_index": payload.get("segment_index"),
                "point_index": payload.get("point_index"),
            },
            separators=(",", ":"),
        )
        self.status_pub.publish(msg)

    def handle_smart_home(self, frame):
        if not self.args.enable_bus:
            self.get_logger().warn("smart_home ignored in dry-run mode")
            return False

        can_id = int(frame["can_id"])
        base_target = float(frame.get("target_position", 0.0))
        source_target = frame.get("source_target")
        position_offset = frame.get("position_offset")
        position_scale = frame.get("position_scale", 1.0)
        source_target = float(source_target) if source_target is not None else None
        position_offset = float(position_offset) if position_offset is not None else None
        position_scale = float(position_scale)
        limit_spd = float(frame.get("limit_spd", 0.08))
        period = abs(float(frame.get("zero_period", 2.0 * math.pi)))
        feedback_timeout = float(frame.get("feedback_timeout", 0.25))
        lower_limit = frame.get("lower_limit")
        upper_limit = frame.get("upper_limit")
        lower_limit = float(lower_limit) if lower_limit is not None else None
        upper_limit = float(upper_limit) if upper_limit is not None else None

        current = self.read_rs04_parameter(can_id, 0x7019, "float", feedback_timeout)
        if current is None:
            self.get_logger().error(
                f"smart_home CAN ID {can_id}: cannot read mechPos; home command not sent"
            )
            return False

        if source_target is not None and position_offset is not None and abs(position_scale) > 1.0e-9:
            current_source = self.normalize_source_position(
                (current - position_offset) / position_scale,
                period,
            )
            delta = self.shortest_delta(current_source, source_target, period)
            target = current + delta * position_scale
            current_for_log = current_source
            target_for_log = source_target
            log_label = "source"
        else:
            current_for_log = self.normalize_joint_position(current, lower_limit, upper_limit, period)
            delta = self.shortest_delta(current_for_log, base_target, period)
            target = current + delta
            target_for_log = base_target
            log_label = "raw"
        if abs(delta) < 1.0e-4:
            direction = "already_at_home"
        elif delta > 0.0:
            direction = "positive"
        else:
            direction = "negative"

        self.get_logger().info(
            "smart_home CAN ID "
            f"{can_id}: mechPos={current:+.4f} rad, "
            f"{log_label}Pos={current_for_log:+.4f} rad, "
            f"{log_label}Home={target_for_log:+.4f} rad, "
            f"target_raw={target:+.4f} rad, "
            f"delta_source={delta:+.4f} rad, "
            f"scale={position_scale:+.4f}, direction={direction}"
        )

        for setup_frame in self.make_rs04_zero_frames(can_id, target, limit_spd):
            raw = self.build_usbcan_frame(setup_frame)
            self.send_or_log(setup_frame, raw)
        self.current_raw_targets[can_id] = target
        return True

    def handle_smart_position(self, frame):
        can_id = int(frame.get("can_id", self.target_id_from_extended(frame["can_id_extended"])))
        source_target = float(frame["source_position"])
        position_offset = float(frame.get("position_offset", 0.0))
        position_scale = float(frame.get("position_scale", 1.0))
        period = abs(float(frame.get("zero_period", 2.0 * math.pi)))
        feedback_timeout = float(frame.get("feedback_timeout", 0.05))

        current = self.current_raw_targets.get(can_id)
        if current is None:
            if not self.args.enable_bus:
                current = float(frame.get("target_position", 0.0))
            else:
                current = self.read_rs04_parameter(can_id, 0x7019, "float", feedback_timeout)
        if current is None:
            self.get_logger().error(
                f"smart_position CAN ID {can_id}: cannot read mechPos; loc_ref not sent"
            )
            return False
        if abs(position_scale) <= 1.0e-9:
            self.get_logger().error(
                f"smart_position CAN ID {can_id}: invalid position_scale={position_scale}"
            )
            return False

        current_source = self.normalize_source_position(
            (current - position_offset) / position_scale,
            period,
        )
        delta_source = self.shortest_delta(current_source, source_target, period)
        target = current + delta_source * position_scale

        smart_frame = dict(frame)
        smart_frame["operation"] = "write_parameter"
        smart_frame["description"] = "set continuous loc_ref"
        smart_frame["streaming"] = True
        data = bytearray(int(value) & 0xFF for value in smart_frame.get("data", []))
        if len(data) != 8:
            data = bytearray(8)
            data[0:2] = (0x7016).to_bytes(2, byteorder="little", signed=False)
        data[4:8] = struct.pack("<f", float(target))
        smart_frame["data"] = list(data)

        self.current_raw_targets[can_id] = target
        raw = self.build_usbcan_frame(smart_frame)
        self.send_or_log(smart_frame, raw)
        return True

    def handle_read_feedback(self, frame):
        if not self.args.enable_bus:
            self.get_logger().warn("read_feedback ignored in dry-run mode")
            return

        can_id = int(frame["can_id"])
        tag = frame.get("tag", "feedback")
        source_target = frame.get("source_target")
        position_offset = float(frame.get("position_offset", 0.0))
        position_scale = float(frame.get("position_scale", 1.0))
        period = abs(float(frame.get("zero_period", 2.0 * math.pi)))
        timeout = float(frame.get("feedback_timeout", 0.08))
        current = self.read_rs04_parameter(can_id, 0x7019, "float", timeout)
        if current is None:
            self.get_logger().error(f"{tag} CAN ID {can_id}: cannot read mechPos")
            return
        if abs(position_scale) <= 1.0e-9:
            self.get_logger().error(f"{tag} CAN ID {can_id}: invalid position_scale={position_scale}")
            return

        source_pos = self.normalize_source_position(
            (current - position_offset) / position_scale,
            period,
        )
        if source_target is None:
            self.get_logger().info(
                f"{tag} CAN ID {can_id}: mechPos={current:+.4f} rad, "
                f"sourcePos={source_pos:+.4f} rad, scale={position_scale:+.4f}"
            )
            return

        source_target = float(source_target)
        error_source = self.shortest_delta(source_pos, source_target, period)
        nearest_raw_target = current + error_source * position_scale
        tracked_raw_target = self.current_raw_targets.get(can_id)
        tracked_text = "" if tracked_raw_target is None else f", trackedRaw={tracked_raw_target:+.4f} rad"
        self.get_logger().info(
            f"{tag} CAN ID {can_id}: mechPos={current:+.4f} rad, "
            f"sourcePos={source_pos:+.4f} rad, sourceTarget={source_target:+.4f} rad, "
            f"err_source={error_source:+.4f} rad ({math.degrees(error_source):+.1f} deg), "
            f"nearestRawTarget={nearest_raw_target:+.4f} rad{tracked_text}"
        )

    def handle_wait_home_complete(self, frame):
        token = str(frame.get("token", ""))
        label = str(frame.get("label", "home"))
        joints = frame.get("joints", [])
        timeout = float(frame.get("timeout", 75.0))
        poll_period = float(frame.get("poll_period", 0.5))
        default_tolerance = float(frame.get("tolerance", 0.035))
        feedback_timeout = float(frame.get("feedback_timeout", 0.08))
        period = abs(float(frame.get("zero_period", 2.0 * math.pi)))

        if not self.args.enable_bus:
            self.publish_status(
                {
                    "event": "home_complete",
                    "token": token,
                    "label": label,
                    "ok": True,
                    "dry_run": True,
                }
            )
            return
        if not joints:
            self.publish_status(
                {
                    "event": "home_complete",
                    "token": token,
                    "label": label,
                    "ok": False,
                    "error": "no joints supplied",
                }
            )
            return

        deadline = time.monotonic() + timeout
        last_status = []
        while time.monotonic() <= deadline:
            all_ok = True
            last_status = []
            for joint in joints:
                can_id = int(joint["can_id"])
                source_target = float(joint["source_target"])
                position_offset = float(joint.get("position_offset", 0.0))
                position_scale = float(joint.get("position_scale", 1.0))
                tolerance = float(joint.get("tolerance", default_tolerance))
                current = self.read_rs04_parameter(can_id, 0x7019, "float", feedback_timeout)
                if current is None or abs(position_scale) <= 1.0e-9:
                    all_ok = False
                    last_status.append(
                        {
                            "can_id": can_id,
                            "ok": False,
                            "error": "read_failed" if current is None else "invalid_scale",
                        }
                    )
                    continue

                source_pos = self.normalize_source_position(
                    (current - position_offset) / position_scale,
                    period,
                )
                error_source = self.shortest_delta(source_pos, source_target, period)
                joint_ok = abs(error_source) <= tolerance
                all_ok = all_ok and joint_ok
                last_status.append(
                    {
                        "can_id": can_id,
                        "ok": joint_ok,
                        "mech_pos": current,
                        "source_pos": source_pos,
                        "source_target": source_target,
                        "error_source": error_source,
                        "error_deg": math.degrees(error_source),
                        "tolerance": tolerance,
                    }
                )

            if all_ok:
                if frame.get("reassert_csp_hold", False):
                    self.reassert_home_hold(joints)
                self.get_logger().info(
                    f"{label}: all home joints reached target"
                    + ("; CSP home hold reasserted" if frame.get("reassert_csp_hold", False) else "")
                )
                self.publish_status(
                    {
                        "event": "home_complete",
                        "token": token,
                        "label": label,
                        "ok": True,
                        "joints": last_status,
                    }
                )
                return
            time.sleep(max(0.02, poll_period))

        self.get_logger().error(f"{label}: home arrival wait timed out after {timeout:.1f}s")
        self.publish_status(
            {
                "event": "home_complete",
                "token": token,
                "label": label,
                "ok": False,
                "timeout": timeout,
                "joints": last_status,
            }
        )

    def reassert_home_hold(self, joints):
        for joint in joints:
            can_id = int(joint["can_id"])
            target = self.current_raw_targets.get(can_id)
            if target is None:
                self.get_logger().warn(
                    f"home hold CAN ID {can_id}: no tracked loc_ref to reassert"
                )
                continue
            frame = self.make_rs04_type18_frame(
                can_id,
                0x7016,
                struct.pack("<f", float(target)),
                "reassert home loc_ref hold",
            )
            self.send_or_log(frame, self.build_usbcan_frame(frame))

    def publish_status(self, payload):
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.status_pub.publish(msg)

    @staticmethod
    def normalize_joint_position(current, lower_limit=None, upper_limit=None, period=2.0 * math.pi):
        if period <= 0.0:
            return current
        if lower_limit is not None and upper_limit is not None:
            span = upper_limit - lower_limit
            if 0.0 < span <= period + 1.0e-6:
                return ((current - lower_limit) % period) + lower_limit
        return math.atan2(math.sin(current), math.cos(current))

    @staticmethod
    def normalize_source_position(current, period=2.0 * math.pi):
        if period <= 0.0:
            return current
        return math.atan2(math.sin(current), math.cos(current))

    @staticmethod
    def shortest_delta(current, target, period=2.0 * math.pi):
        if period <= 0.0:
            return target - current
        return ((target - current + 0.5 * period) % period) - 0.5 * period

    def read_rs04_parameter(self, can_id, index, value_type, timeout):
        if self.serial is None:
            return None

        try:
            self.serial.reset_input_buffer()
        except Exception:
            pass

        request = self.make_rs04_type17_frame(can_id, index)
        self.serial.write(self.build_usbcan_frame(request))
        self.serial.flush()
        if self.args.frame_gap > 0.0:
            time.sleep(self.args.frame_gap)

        deadline = time.monotonic() + timeout
        buffer = bytearray()
        while time.monotonic() < deadline:
            waiting = self.serial.in_waiting
            if waiting:
                buffer.extend(self.serial.read(waiting))
            else:
                # The serial port's normal timeout is intentionally generous for
                # adapter startup, but using blocking read(1) here can stall the
                # ROS callback for 100 ms. Poll briefly so telemetry cannot starve
                # the 50 Hz command subscription.
                time.sleep(0.0005)
                continue

            while True:
                start = buffer.find(b"\x41\x54")
                if start < 0:
                    if len(buffer) > 64:
                        del buffer[:-1]
                    break
                if start > 0:
                    del buffer[:start]
                if len(buffer) < 17:
                    break

                raw = bytes(buffer[:17])
                del buffer[:17]
                if raw[-2:] != b"\x0D\x0A":
                    continue
                serial_can_id = struct.unpack(">I", raw[2:6])[0]
                extended_can_id = serial_can_id >> 3
                response_motor_id = (extended_can_id >> 8) & 0xFFFF
                data = raw[7:15]
                if response_motor_id != int(can_id):
                    continue
                if len(data) < 8 or struct.unpack("<H", data[0:2])[0] != index:
                    continue
                return self.decode_parameter_value(data[4:8], value_type)
        return None

    @staticmethod
    def build_usbcan_frame(frame):
        can_id = int(frame["can_id_extended"])
        serial_can_id = (can_id << 3) | 0x04
        data = bytes(int(value) & 0xFF for value in frame.get("data", []))
        dlc = int(frame.get("dlc", len(data)))
        if dlc != 8 or len(data) != 8:
            raise RuntimeError(f"RS04 USB-CAN frame must contain 8 data bytes: {frame}")

        raw = bytearray([0x41, 0x54])
        raw.extend(struct.pack(">I", serial_can_id))
        raw.append(dlc)
        raw.extend(data)
        raw.extend([0x0D, 0x0A])
        return bytes(raw)

    @staticmethod
    def decode_parameter_value(data, value_type):
        if value_type == "float":
            return struct.unpack("<f", data)[0]
        if value_type == "int8":
            return struct.unpack("<b", data[:1])[0]
        if value_type == "uint8":
            return struct.unpack("<B", data[:1])[0]
        if value_type == "uint16":
            return struct.unpack("<H", data[:2])[0]
        if value_type == "uint32":
            return struct.unpack("<L", data)[0]
        return data.hex(" ").upper()

    @staticmethod
    def rs04_extended_id(mode, data, target_id):
        return ((int(mode) & 0x1F) << 24) | ((int(data) & 0xFFFF) << 8) | (int(target_id) & 0xFF)

    @staticmethod
    def target_id_from_extended(can_id_extended):
        return int(can_id_extended) & 0xFF

    def make_rs04_zero_frames(self, can_id, target_position, limit_spd):
        return [
            self.make_rs04_type4_disable_frame(can_id),
            self.make_rs04_type18_frame(can_id, 0x7005, bytes([5]), "set run_mode CSP"),
            self.make_rs04_type18_frame(
                can_id,
                0x7017,
                struct.pack("<f", float(limit_spd)),
                "set limit_spd",
            ),
            self.make_rs04_type3_enable_frame(can_id),
            self.make_rs04_type18_frame(
                can_id,
                0x7016,
                struct.pack("<f", float(target_position)),
                "set nearest zero loc_ref",
            ),
        ]

    def make_rs04_type3_enable_frame(self, can_id):
        return {
            "protocol": "rs04_private_can",
            "operation": "enable",
            "can_id_extended": self.rs04_extended_id(3, self.args.master_id, can_id),
            "dlc": 8,
            "data": [0] * 8,
        }

    def make_rs04_type4_disable_frame(self, can_id):
        return {
            "protocol": "rs04_private_can",
            "operation": "disable",
            "can_id_extended": self.rs04_extended_id(4, self.args.master_id, can_id),
            "dlc": 8,
            "data": [0] * 8,
        }

    def make_rs04_type17_frame(self, can_id, index):
        data = bytearray(8)
        data[0:2] = int(index).to_bytes(2, byteorder="little", signed=False)
        return {
            "protocol": "rs04_private_can",
            "operation": "read_parameter",
            "can_id_extended": self.rs04_extended_id(0x11, self.args.master_id, can_id),
            "dlc": 8,
            "data": list(data),
            "index": f"0x{index:04X}",
        }

    def make_rs04_type18_frame(self, can_id, index, value_bytes, description):
        data = bytearray(8)
        data[0:2] = int(index).to_bytes(2, byteorder="little", signed=False)
        data[4 : 4 + len(value_bytes)] = value_bytes
        return {
            "protocol": "rs04_private_can",
            "operation": "write_parameter",
            "description": description,
            "can_id_extended": self.rs04_extended_id(0x12, self.args.master_id, can_id),
            "dlc": 8,
            "data": list(data),
            "index": f"0x{index:04X}",
        }

    def send_float_motion_param_with_verify(self, frame):
        data = bytes(int(value) & 0xFF for value in frame.get("data", []))
        if len(data) != 8:
            self.send_or_log(frame, self.build_usbcan_frame(frame))
            return True

        target = struct.unpack("<f", data[4:8])[0]
        can_id = self.target_id_from_extended(frame["can_id_extended"])
        index = int(frame["index"], 16)
        name = {
            0x7017: "limit_spd",
            0x7024: "PP vel_max",
            0x7025: "PP acc_set",
        }.get(index, frame["index"])
        attempts = max(1, int(self.args.limit_spd_verify_retries) + 1)

        for attempt in range(1, attempts + 1):
            self.send_or_log(frame, self.build_usbcan_frame(frame))
            if not self.args.enable_bus or not self.args.verify_limit_spd:
                return True

            actual = self.read_rs04_parameter(
                can_id,
                index,
                "float",
                self.args.limit_spd_verify_timeout,
            )
            if actual is None:
                self.get_logger().warn(
                    f"{name} verify CAN ID {can_id}: no readback after write "
                    f"{target:.4f} rad/s (attempt {attempt}/{attempts})"
                )
                continue
            if abs(actual - target) <= self.args.limit_spd_verify_tolerance:
                self.get_logger().info(
                    f"{name} verified CAN ID {can_id}: {actual:.4f}"
                )
                return True
            self.get_logger().warn(
                f"{name} verify CAN ID {can_id}: read {actual:.4f}, "
                f"expected {target:.4f} (attempt {attempt}/{attempts})"
            )

        self.get_logger().error(
            f"{name} verify CAN ID {can_id}: failed to confirm {target:.4f}"
        )
        return False

    def send_or_log(self, frame, raw):
        self.frame_count += 1
        can_id = int(frame["can_id_extended"])
        data = bytes(int(value) & 0xFF for value in frame.get("data", []))
        if frame.get("streaming"):
            self.last_stream_command_time = time.monotonic()
        if self.args.enable_bus:
            self.serial.write(raw)
            self.serial.flush()
            if frame.get("streaming") and self.stream_timing_writer is not None:
                data = bytes(int(value) & 0xFF for value in frame.get("data", []))
                raw_target = struct.unpack("<f", data[4:8])[0] if len(data) == 8 else float("nan")
                self.stream_timing_writer.writerow(
                    [
                        f"{time.monotonic() - self.stream_timing_start:.9f}",
                        self.target_id_from_extended(can_id),
                        f"{raw_target:.8f}",
                    ]
                )
            gap = self.args.stream_frame_gap if frame.get("streaming") else self.args.frame_gap
            if gap > 0.0:
                time.sleep(gap)
            if not self.should_log_frame():
                return
            self.get_logger().info(
                "TX USB-CAN "
                f"id=0x{can_id:08X} "
                f"{self.describe_frame(frame)}"
                f"data={data.hex(' ').upper()} "
                f"serial={raw.hex(' ').upper()}"
            )
        else:
            if not self.should_log_frame():
                return
            self.get_logger().info(
                "DRY USB-CAN "
                f"op={frame.get('operation')} "
                f"id=0x{can_id:08X} "
                f"{self.describe_frame(frame)}"
                f"data={data.hex(' ').upper()} "
                f"serial={raw.hex(' ').upper()}"
            )

    def should_log_frame(self):
        if self.args.log_every <= 0:
            return False
        return self.frame_count == 1 or self.frame_count % self.args.log_every == 0

    @staticmethod
    def telemetry_guard_active(last_stream_command_time, now, guard_period):
        if guard_period <= 0.0 or last_stream_command_time is None:
            return False
        return now - last_stream_command_time < guard_period

    @staticmethod
    def describe_frame(frame):
        if frame.get("operation") != "operation_control":
            return ""
        return (
            f"mit_pos={float(frame.get('position', 0.0)):+.4f} "
            f"mit_vel={float(frame.get('velocity', 0.0)):+.4f} "
            f"kp={float(frame.get('kp', 0.0)):.2f} "
            f"kd={float(frame.get('kd', 0.0)):.2f} "
            f"torque={float(frame.get('torque', 0.0)):+.2f} "
        )


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(
        description="Dry-run or send RS04 frames through the vendor USB-CAN serial protocol."
    )
    parser.add_argument("--topic", default="/feed_robot/hardware/can_commands")
    parser.add_argument("--status-topic", default="/feed_robot/hardware/can_status")
    parser.add_argument("--port", default="/dev/ttyUSB2")
    parser.add_argument("--baudrate", type=int, default=921600)
    parser.add_argument("--timeout", type=float, default=0.1)
    parser.add_argument(
        "--frame-gap",
        type=float,
        default=0.005,
        help="Delay between serial CAN frames. RS04 mode/enable sequences need about 5 ms on the lab adapter.",
    )
    parser.add_argument(
        "--stream-frame-gap",
        type=float,
        default=0.0,
        help=(
            "Delay between continuous CSP loc_ref frames. Default 0 keeps all three "
            "joint references within the 50 Hz command period."
        ),
    )
    parser.add_argument(
        "--log-every",
        type=int,
        default=100,
        help="Print one frame every N transmitted frames. Use 1 for every frame, 0 for quiet.",
    )
    parser.add_argument("--enable-bus", action="store_true")
    parser.add_argument("--master-id", type=lambda value: int(value, 0), default=0xFD)
    parser.add_argument("--verify-limit-spd", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--limit-spd-verify-timeout", type=float, default=0.12)
    parser.add_argument("--limit-spd-verify-retries", type=int, default=2)
    parser.add_argument("--limit-spd-verify-tolerance", type=float, default=0.005)
    parser.add_argument(
        "--max-stream-command-age",
        type=float,
        default=0.05,
        help=(
            "Drop timestamped CSP stream messages older than this many seconds. "
            "Use 0 to disable age filtering."
        ),
    )
    parser.add_argument(
        "--telemetry-can-id",
        type=int,
        default=0,
        help="RS04 CAN ID to sample for motion curves. 0 disables telemetry.",
    )
    parser.add_argument(
        "--telemetry-can-ids",
        default="",
        help=(
            "Comma-separated RS04 CAN IDs to sample in round-robin order. "
            "When set, this overrides --telemetry-can-id."
        ),
    )
    parser.add_argument(
        "--telemetry-rate",
        type=float,
        default=0.0,
        help="Telemetry sampling rate in Hz per selected motor.",
    )
    parser.add_argument(
        "--telemetry-output",
        default="output/rs04_joint2_motion.csv",
        help="CSV path for telemetry samples.",
    )
    parser.add_argument(
        "--telemetry-timeout",
        type=float,
        default=0.04,
        help="Seconds to wait for each telemetry parameter read.",
    )
    parser.add_argument(
        "--telemetry-stream-guard",
        type=float,
        default=0.05,
        help=(
            "Defer blocking telemetry reads until no CSP stream frame has been sent for "
            "this many seconds. Use 0 only for deliberate intrusive diagnostics."
        ),
    )
    parser.add_argument(
        "--telemetry-position-scale",
        type=float,
        default=1.0,
        help="source_position -> raw motor scale used to convert telemetry back to joint/source space.",
    )
    parser.add_argument(
        "--telemetry-position-offset",
        type=float,
        default=0.0,
        help="source_position -> raw motor offset used to convert telemetry back to joint/source space.",
    )
    parser.add_argument(
        "--telemetry-hardware-config",
        default="",
        help=(
            "Optional hardware_interface YAML used to obtain per-CAN-ID joint names, "
            "position scales, and position offsets."
        ),
    )
    parser.add_argument(
        "--telemetry-zero-period",
        type=float,
        default=2.0 * math.pi,
        help="Equivalent zero period in rad for source-space position normalization.",
    )
    parser.add_argument(
        "--telemetry-log-every",
        type=int,
        default=20,
        help="Print one telemetry sample summary every N samples. Use 0 for quiet.",
    )
    parser.add_argument(
        "--telemetry-flush-every",
        type=int,
        default=30,
        help="Flush the telemetry CSV every N total samples. Use 0 to flush only on shutdown.",
    )
    parser.add_argument(
        "--stream-timing-output",
        default="",
        help=(
            "Optional CSV path for timestamps of streamed CSP loc_ref frames. "
            "This records local send timing without adding CAN traffic."
        ),
    )
    args = parser.parse_args(argv)
    if args.frame_gap < 0.0:
        parser.error("--frame-gap must be greater than or equal to 0")
    if args.stream_frame_gap < 0.0:
        parser.error("--stream-frame-gap must be greater than or equal to 0")
    if args.max_stream_command_age < 0.0:
        parser.error("--max-stream-command-age must be greater than or equal to 0")
    if args.telemetry_rate < 0.0:
        parser.error("--telemetry-rate must be greater than or equal to 0")
    if args.telemetry_stream_guard < 0.0:
        parser.error("--telemetry-stream-guard must be greater than or equal to 0")
    if args.telemetry_flush_every < 0:
        parser.error("--telemetry-flush-every must be greater than or equal to 0")
    return args


def main(argv=None):
    rclpy.init()
    node = None
    try:
        node = Rs04UsbcanSerialDriver(parse_args(argv if argv is not None else sys.argv[1:]))
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.telemetry_deferred_count:
                node.get_logger().info(
                    f"Deferred {node.telemetry_deferred_count} telemetry samples during CSP streaming"
                )
            if node.stale_stream_command_count:
                node.get_logger().warn(
                    f"Dropped {node.stale_stream_command_count} stale CSP command messages"
                )
            if node.telemetry_file is not None:
                node.telemetry_file.close()
            if node.stream_timing_file is not None:
                node.stream_timing_file.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
