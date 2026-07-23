#!/usr/bin/python3
"""Minimal direct USB-CAN playback for upper_arm_1.

This program intentionally has one job: load selected trajectory segments and
stream their three upper-arm joint positions to the lab USB-CAN adapter in CSP
mode.  It does not start ROS nodes, does not use MoveIt, and does not perform
gain tuning or trajectory reshaping.  Its only feedback operation is the
position read used to confirm the fixed home targets.
"""

import argparse
import math
from pathlib import Path
import struct
import subprocess
import sys
import time

import yaml


SCRIPT_DIR = Path(__file__).resolve().parent
SOURCE_ROOT = SCRIPT_DIR.parent if SCRIPT_DIR.name == "scripts" else SCRIPT_DIR
HARDWARE_ROOT = next(
    (path for path in (SOURCE_ROOT / "hardware", SCRIPT_DIR / "hardware") if path.exists()),
    SOURCE_ROOT / "hardware",
)
if str(HARDWARE_ROOT) not in sys.path:
    sys.path.insert(0, str(HARDWARE_ROOT))

from hardware_lock import DeviceLock  # noqa: E402


UPPER_ARM_1_CAN_JOINTS = ",".join(
    (
        "upper_arm_1_joint1",
        "upper_arm_1_joint2",
        "upper_arm_1_end_effector_joint",
    )
)

MASTER_ID = 0xFD
MOTORS = (
    {
        "joint": "upper_arm_1_joint1",
        "can_id": 1,
        # The raw RS04 positive direction is clockwise when viewed from above,
        # whereas URDF joint-positive is counter-clockwise.
        "scale": -1.0,
        "offset": 1.5708,
        "limit_spd": 0.25,
        # From the confirmed home, ID1 may only unfold counter-clockwise by
        # 180 degrees.  This source range maps to raw [0, +pi].
        "source_lower": -math.pi / 2.0,
        "source_upper": math.pi / 2.0,
    },
    {
        "joint": "upper_arm_1_joint2",
        "can_id": 2,
        "scale": -1.0,
        "offset": 3.1416,
        # The 10-second profile needs a 0.783 rad/s ID2 peak.  This value is
        # written during the verified CSP home/setup sequence, so a stale
        # 0.30 rad/s driver cap cannot make ID2 lag behind the other axes.
        "limit_spd": 0.90,
        # From the confirmed home, ID2 may only unfold clockwise by 180
        # degrees.  This source range also maps to raw [0, +pi].
        "source_lower": 0.0,
        "source_upper": math.pi,
    },
    {
        "joint": "upper_arm_1_end_effector_joint",
        "can_id": 3,
        "scale": -1.0,
        # The operator-defined RS04 mechanical zero is the centre of ID3's
        # permitted +/- 90 degree sweep.  In the unchanged URDF coordinate
        # convention that centre is -pi/2, so raw zero maps through an offset
        # of -pi/2 while raw-positive remains clockwise from above.
        "offset": -math.pi / 2.0,
        # The 10-second profile needs a 0.590 rad/s ID3 peak.
        "limit_spd": 0.70,
        # ID3 is mechanically permitted only +/- 90 degrees about its
        # confirmed home.  These source coordinates map to raw [0, +pi].
        "source_lower": -math.pi,
        "source_upper": 0.0,
    },
)
HOME_RAW_TARGETS = {
    1: 3.1416,
    2: 0.0,
    3: 0.0,
}

# Numerical planning/interpolation error may be a fraction of a milliradian
# outside a joint boundary.  Such values are clamped to the boundary; a larger
# violation aborts before any CAN command is transmitted.
JOINT_LIMIT_EPSILON = 0.001
DEFAULT_CAN_LOCK_FILE = "/tmp/feed_robot_upper_arm1_can.lock"
DEFAULT_RS485_LOCK_FILE = "/tmp/feed_robot_upper_arm1_rs485.lock"


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--trajectory",
        default="output/left_cage_sequence_accel_limited.yaml",
        help="Saved trajectory YAML.",
    )
    parser.add_argument(
        "--segments",
        default="3-4",
        help="Comma-separated segment numbers or ranges, for example 3-4.",
    )
    parser.add_argument("--rate", type=float, default=100.0, help="CSP command rate in Hz.")
    parser.add_argument(
        "--speed-scale",
        type=float,
        default=0.5,
        help="Playback speed relative to the saved timestamps. 0.5 is half speed.",
    )
    parser.add_argument(
        "--segment-pause",
        type=float,
        default=2.0,
        help="Seconds to hold each selected segment endpoint before the next segment.",
    )
    parser.add_argument(
        "--home-limit-spd",
        type=float,
        default=0.15,
        help="CSP speed limit in rad/s used for the initial and final home commands.",
    )
    parser.add_argument(
        "--home-settle",
        type=float,
        default=5.0,
        help="Seconds to wait after sending each home target.",
    )
    parser.add_argument(
        "--home-timeout",
        type=float,
        default=75.0,
        help="Maximum seconds to wait for all motors to reach home.",
    )
    parser.add_argument(
        "--home-tolerance",
        type=float,
        default=0.035,
        help="Allowed shortest angular error from the configured home target in rad.",
    )
    parser.add_argument(
        "--home-poll",
        type=float,
        default=0.5,
        help="Seconds between motor-position reads while confirming home arrival.",
    )
    parser.add_argument(
        "--home-read-timeout",
        type=float,
        default=0.25,
        help="Seconds to wait for one motor-position response.",
    )
    parser.add_argument(
        "--home-read-retries",
        type=int,
        default=3,
        help="Number of mechPos read attempts per motor before home is refused.",
    )
    parser.add_argument(
        "--home-read-retry-delay",
        type=float,
        default=0.05,
        help="Seconds to wait before retrying an unanswered mechPos read.",
    )
    parser.add_argument(
        "--check-home",
        action="store_true",
        help="Only read and print the three current positions relative to host-defined home.",
    )
    parser.add_argument(
        "--home-first",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Command the fixed home targets before station 1. Enabled by default.",
    )
    parser.add_argument(
        "--home-lift-first",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "Home upper_arm_1_z_joint at its physical origin switch and verify z=0 "
            "before any CAN joint home or feed command. Enabled by default."
        ),
    )
    parser.add_argument(
        "--lift-home-source",
        choices=("origin", "limit"),
        default="origin",
        help="CL2C homing source for the upper-arm lift.",
    )
    parser.add_argument(
        "--lift-home-direction",
        choices=("positive", "negative"),
        default="positive",
        help="Raw CL2C direction in which the lift searches for its origin switch.",
    )
    parser.add_argument("--lift-home-timeout", type=float, default=60.0)
    parser.add_argument("--lift-home-high-speed-rpm", type=int, default=30)
    parser.add_argument("--lift-home-low-speed-rpm", type=int, default=10)
    parser.add_argument(
        "--play-lift-trajectory",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Send the saved upper_arm_1_z_joint endpoint for each selected phase. "
            "Disabled by default to preserve the CAN-only player behavior."
        ),
    )
    parser.add_argument(
        "--hardware-config",
        default="config/hardware_interface.yaml",
        help="Hardware mapping used by the lift endpoint player.",
    )
    parser.add_argument("--lift-port", default=None, help="RS485 port for upper_arm_1_z_joint.")
    parser.add_argument("--lift-play-speed-rpm", type=int, default=600)
    parser.add_argument("--lift-play-accel-ms-per-1000rpm", type=int, default=50)
    parser.add_argument("--lift-play-decel-ms-per-1000rpm", type=int, default=50)
    parser.add_argument("--lift-arrival-tolerance-pulses", type=int, default=200)
    parser.add_argument("--lift-arrival-timeout", type=float, default=30.0)
    parser.add_argument("--lift-arrival-poll", type=float, default=0.10)
    parser.add_argument(
        "--lift-frame-gap",
        type=float,
        default=0.03,
        help="Quiet time after each RS485 lift frame in seconds.",
    )
    parser.add_argument(
        "--home-last",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Command the fixed home targets after station 1. Enabled by default.",
    )
    parser.add_argument(
        "--port",
        default="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
        help="CH340 USB-CAN serial port.",
    )
    parser.add_argument("--baudrate", type=int, default=921600)
    parser.add_argument(
        "--frame-gap",
        type=float,
        default=0.005,
        help="Delay between setup frames in seconds.",
    )
    parser.add_argument(
        "--log-every",
        type=int,
        default=300,
        help="Print one streaming update every N cycles. 0 disables periodic output.",
    )
    parser.add_argument(
        "--enable-bus",
        action="store_true",
        help="Open the serial port and transmit. Without this option the program is dry-run.",
    )
    args = parser.parse_args(argv)
    if args.rate <= 0.0:
        parser.error("--rate must be greater than 0")
    if args.speed_scale <= 0.0:
        parser.error("--speed-scale must be greater than 0")
    if args.segment_pause < 0.0 or args.frame_gap < 0.0 or args.home_settle < 0.0:
        parser.error("--segment-pause, --frame-gap, and --home-settle must be non-negative")
    if args.home_limit_spd <= 0.0:
        parser.error("--home-limit-spd must be greater than 0")
    if args.home_timeout <= 0.0 or args.home_tolerance <= 0.0:
        parser.error("--home-timeout and --home-tolerance must be greater than 0")
    if args.home_poll <= 0.0 or args.home_read_timeout <= 0.0:
        parser.error("--home-poll and --home-read-timeout must be greater than 0")
    if args.home_read_retries < 1 or args.home_read_retry_delay < 0.0:
        parser.error("--home-read-retries must be at least 1 and retry delay must be non-negative")
    if args.lift_home_timeout <= 0.0:
        parser.error("--lift-home-timeout must be greater than 0")
    if args.lift_home_high_speed_rpm <= 0 or args.lift_home_low_speed_rpm <= 0:
        parser.error("lift homing speeds must be greater than 0")
    if (
        args.lift_play_speed_rpm <= 0
        or args.lift_play_accel_ms_per_1000rpm <= 0
        or args.lift_play_decel_ms_per_1000rpm <= 0
    ):
        parser.error("lift playback speed, acceleration, and deceleration must be greater than 0")
    if args.lift_arrival_tolerance_pulses < 0:
        parser.error("--lift-arrival-tolerance-pulses must be non-negative")
    if args.lift_arrival_timeout <= 0.0 or args.lift_arrival_poll <= 0.0:
        parser.error("lift arrival timeout and poll period must be greater than 0")
    if args.lift_frame_gap < 0.0:
        parser.error("--lift-frame-gap must be non-negative")
    return args


def parse_segment_numbers(text):
    selected = set()
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        if "-" in item:
            first_text, last_text = item.split("-", 1)
            first, last = int(first_text), int(last_text)
            if first > last:
                raise RuntimeError(f"Invalid segment range: {item}")
            selected.update(range(first, last + 1))
        else:
            selected.add(int(item))
    if not selected:
        raise RuntimeError("No trajectory segments selected")
    return selected


def load_segments(path_text, segment_numbers):
    path = Path(path_text).expanduser()
    if not path.exists():
        raise RuntimeError(f"Trajectory does not exist: {path}")
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    segments = [
        segment
        for segment in data.get("segments", [])
        if int(segment.get("index", -1)) in segment_numbers
    ]
    found = {int(segment["index"]) for segment in segments}
    missing = sorted(segment_numbers - found)
    if missing:
        raise RuntimeError("Missing trajectory segments: " + ", ".join(map(str, missing)))
    for segment in segments:
        names = set(segment.get("joint_names", []))
        missing_joints = [motor["joint"] for motor in MOTORS if motor["joint"] not in names]
        if missing_joints:
            raise RuntimeError(
                f"Segment {segment['index']} lacks joints: " + ", ".join(missing_joints)
            )
        if not segment.get("points", []):
            raise RuntimeError(f"Segment {segment['index']} has no trajectory points")
        indices = {name: index for index, name in enumerate(segment["joint_names"])}
        for point_number, point in enumerate(segment["points"]):
            for motor in MOTORS:
                bounded_source_position(
                    motor,
                    point["positions"][indices[motor["joint"]]],
                    f"segment {segment['index']} point {point_number}",
                )
    return segments


def resolve_hardware_config_path(path_text):
    config_path = Path(path_text).expanduser()
    if not config_path.exists():
        candidates = (
            Path.cwd() / "src" / "feed_robot_scara_description" / path_text,
            Path(__file__).resolve().parents[1] / path_text,
        )
        config_path = next((item for item in candidates if item.exists()), config_path)
    return config_path


def lock_file_from_hardware_config(args, bus_name, default):
    """Read an optional shared lock path without changing legacy defaults."""
    config_path = resolve_hardware_config_path(args.hardware_config)
    if not config_path.exists():
        return default
    try:
        with config_path.open(encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}
    except (OSError, yaml.YAMLError):
        return default
    return str(config.get(bus_name, {}).get("lock_file", default))


def extended_can_id(mode, data, target_id):
    return ((int(mode) & 0x1F) << 24) | ((int(data) & 0xFFFF) << 8) | (int(target_id) & 0xFF)


def usbcan_packet(can_id, data):
    payload = bytes(data)
    if len(payload) != 8:
        raise ValueError("RS04 CAN payloads must be 8 bytes")
    serial_can_id = (int(can_id) << 3) | 0x04
    return b"AT" + struct.pack(">I", serial_can_id) + bytes((8,)) + payload + b"\r\n"


def parameter_frame(can_id, index, value_bytes):
    data = bytearray(8)
    data[0:2] = int(index).to_bytes(2, byteorder="little", signed=False)
    data[4 : 4 + len(value_bytes)] = value_bytes
    return usbcan_packet(extended_can_id(0x12, MASTER_ID, can_id), data)


def read_parameter_frame(can_id, index):
    data = bytearray(8)
    data[0:2] = int(index).to_bytes(2, byteorder="little", signed=False)
    return usbcan_packet(extended_can_id(0x11, MASTER_ID, can_id), data)


def enable_frame(can_id):
    return usbcan_packet(extended_can_id(3, MASTER_ID, can_id), bytes(8))


def disable_frame(can_id):
    return usbcan_packet(extended_can_id(4, MASTER_ID, can_id), bytes(8))


def bounded_source_position(motor, source_position, context):
    """Return a source position guaranteed to be inside configured limits."""
    value = float(source_position)
    lower = motor.get("source_lower")
    upper = motor.get("source_upper")
    if lower is None or upper is None:
        return value
    if value < lower - JOINT_LIMIT_EPSILON or value > upper + JOINT_LIMIT_EPSILON:
        raise RuntimeError(
            f"{context}: ID{motor['can_id']} {motor['joint']} target {value:+.6f} rad "
            f"is outside its hard range [{lower:+.6f}, {upper:+.6f}] rad"
        )
    return min(upper, max(lower, value))


def raw_position(motor, source_position, context="CAN command"):
    source_position = bounded_source_position(motor, source_position, context)
    return source_position * motor["scale"] + motor["offset"]


def setup_frames(motor, raw_target, limit_spd):
    can_id = motor["can_id"]
    return (
        disable_frame(can_id),
        parameter_frame(can_id, 0x7005, bytes((5,))),
        parameter_frame(can_id, 0x7017, struct.pack("<f", float(limit_spd))),
        enable_frame(can_id),
        parameter_frame(
            can_id,
            0x7016,
            struct.pack("<f", float(raw_target)),
        ),
    )


class UsbCanWriter:
    def __init__(self, args):
        self.args = args
        self.serial = None
        self.frames_sent = 0
        if args.enable_bus:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError("pyserial is required for --enable-bus") from exc
            self.serial = serial.Serial(
                port=args.port,
                baudrate=args.baudrate,
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=0.1,
                # A stalled USB adapter must not leave a CSP writer blocked
                # indefinitely, otherwise the higher-level cancel/stop path
                # cannot regain control.  Keep this independent from the
                # read timeout and preserve compatibility with existing args.
                write_timeout=float(getattr(args, "write_timeout", 0.25) or 0.25),
            )

    def send(self, frames, setup=False):
        if not frames:
            return
        if self.serial is None:
            self.frames_sent += len(frames)
            return
        if setup:
            for frame in frames:
                self.serial.write(frame)
                self.serial.flush()
                self.frames_sent += 1
                if self.args.frame_gap > 0.0:
                    time.sleep(self.args.frame_gap)
            return
        self.serial.write(b"".join(frames))
        self.serial.flush()
        self.frames_sent += len(frames)

    def close(self):
        if self.serial is not None:
            self.serial.close()

    def read_float(self, can_id, index, timeout):
        if self.serial is None:
            raise RuntimeError("Reading motor parameters requires --enable-bus")
        try:
            self.serial.reset_input_buffer()
        except Exception:
            pass
        self.serial.write(read_parameter_frame(can_id, index))
        self.serial.flush()
        self.frames_sent += 1

        deadline = time.monotonic() + timeout
        buffer = bytearray()
        while time.monotonic() < deadline:
            waiting = self.serial.in_waiting
            if not waiting:
                time.sleep(0.001)
                continue
            buffer.extend(self.serial.read(waiting))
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
                if response_motor_id != can_id:
                    continue
                if int.from_bytes(data[0:2], "little") != index:
                    continue
                return struct.unpack("<f", data[4:8])[0]
        return None

    def stop_and_read_feedback(self, can_id, timeout):
        """Send one RS04 type-4 stop frame and decode its type-2 reply.

        A zero-filled type-4 frame stops/disables the addressed drive; unlike
        byte[0]=1 it does not request a fault reset.  The RS04 private
        protocol specifies a type-2 feedback reply carrying the six fault
        bits, so this is the explicit safe-stop preflight used by the bridge
        when an operator has separately authorized it.
        """
        if self.serial is None:
            raise RuntimeError("Stop-feedback probing requires --enable-bus")
        try:
            self.serial.reset_input_buffer()
        except Exception:
            pass
        self.serial.write(disable_frame(can_id))
        self.serial.flush()
        self.frames_sent += 1

        deadline = time.monotonic() + float(timeout)
        buffer = bytearray()
        while time.monotonic() < deadline:
            waiting = self.serial.in_waiting
            if not waiting:
                time.sleep(0.001)
                continue
            buffer.extend(self.serial.read(waiting))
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
                response_can_id = struct.unpack(">I", packet[2:6])[0] >> 3
                response_type = (response_can_id >> 24) & 0x1F
                response_motor_id = (response_can_id >> 8) & 0xFF
                if response_type != 0x02 or response_motor_id != int(can_id):
                    continue
                return {
                    "fault_code": (response_can_id >> 16) & 0x3F,
                    "mode_status": (response_can_id >> 22) & 0x03,
                    "temperature_c": int.from_bytes(packet[13:15], "big") / 10.0,
                }
        return None


def positions_at(segment, source_time):
    points = segment["points"]
    if source_time <= float(points[0]["time_from_start"]):
        return list(points[0]["positions"])
    for start, end in zip(points, points[1:]):
        start_time = float(start["time_from_start"])
        end_time = float(end["time_from_start"])
        if source_time <= end_time:
            ratio = (source_time - start_time) / (end_time - start_time)
            return [
                first + (second - first) * ratio
                for first, second in zip(start["positions"], end["positions"])
            ]
    return list(points[-1]["positions"])


def send_positions(writer, segment, positions):
    indices = {name: index for index, name in enumerate(segment["joint_names"])}
    frames = []
    for motor in MOTORS:
        source_position = positions[indices[motor["joint"]]]
        frames.append(
            parameter_frame(
                motor["can_id"],
                0x7016,
                struct.pack(
                    "<f",
                    raw_position(motor, source_position, f"segment {segment['index']} stream"),
                ),
            )
        )
    writer.send(frames)


def shortest_angular_delta(current, target):
    return (target - current + math.pi) % (2.0 * math.pi) - math.pi


def home_error(motor, current):
    """Use a non-wrapping error for joints that have a physical hard range."""
    target = HOME_RAW_TARGETS[motor["can_id"]]
    if "source_lower" in motor:
        return target - current
    return shortest_angular_delta(current, target)


def home_target_for_current(motor, current, label):
    """Choose a safe home reference without allowing a limited joint to wrap."""
    home = HOME_RAW_TARGETS[motor["can_id"]]
    if "source_lower" not in motor:
        return current + shortest_angular_delta(current, home)

    raw_lower = raw_position(motor, motor["source_upper"], "ID3 limit conversion")
    raw_upper = raw_position(motor, motor["source_lower"], "ID3 limit conversion")
    raw_lower, raw_upper = min(raw_lower, raw_upper), max(raw_lower, raw_upper)
    if current < raw_lower - JOINT_LIMIT_EPSILON or current > raw_upper + JOINT_LIMIT_EPSILON:
        raise RuntimeError(
            f"{label}: ID{motor['can_id']} measured {current:+.4f} rad is outside its "
            f"hard raw range [{raw_lower:+.4f}, {raw_upper:+.4f}] rad; no home command sent"
        )
    # This fixed canonical value is inside the hard range.  Do not use an
    # equivalent +/- 2*pi target, which could rotate beyond the permitted arc.
    return home


def read_home_status(writer, args):
    statuses = []
    for motor in MOTORS:
        current = None
        for attempt in range(args.home_read_retries):
            current = writer.read_float(motor["can_id"], 0x7019, args.home_read_timeout)
            if current is not None:
                break
            if attempt + 1 < args.home_read_retries and args.home_read_retry_delay > 0.0:
                time.sleep(args.home_read_retry_delay)
        if current is None:
            statuses.append((motor, None, None))
            continue
        error = home_error(motor, current)
        statuses.append((motor, current, error))
    return statuses


def print_home_status(statuses):
    for motor, current, error in statuses:
        label = f"ID{motor['can_id']} {motor['joint']}"
        if current is None:
            print(f"{label}: mechPos read failed")
        else:
            print(
                f"{label}: mechPos={current:+.4f} rad, "
                f"host_home={HOME_RAW_TARGETS[motor['can_id']]:+.4f} rad, "
                f"shortest_error={error:+.4f} rad"
            )


def move_to_confirmed_home(writer, args, label):
    if writer.serial is None:
        print(f"DRY-RUN {label}: would read mechPos and command the nearest home target")
        return

    statuses = read_home_status(writer, args)
    if any(current is None for _motor, current, _error in statuses):
        print_home_status(statuses)
        raise RuntimeError(f"{label}: cannot read all motor positions; home not commanded")

    print(f"{label}: current positions relative to host-defined home")
    print_home_status(statuses)
    targets = []
    for motor, current, _error in statuses:
        targets.append((motor, home_target_for_current(motor, current, label)))
    for motor, target in targets:
        writer.send(
            setup_frames(motor, target, args.home_limit_spd),
            setup=True,
        )

    deadline = time.monotonic() + args.home_timeout
    while time.monotonic() < deadline:
        statuses = read_home_status(writer, args)
        if all(
            current is not None and abs(error) <= args.home_tolerance
            for _motor, current, error in statuses
        ):
            print(f"{label}: all motors reached host-defined home")
            if args.home_settle > 0.0:
                time.sleep(args.home_settle)
            return
        time.sleep(args.home_poll)
    print_home_status(statuses)
    raise RuntimeError(f"{label}: timed out waiting for home arrival")


def play_segment(writer, segment, args):
    duration = float(segment["points"][-1]["time_from_start"])
    source_period = args.speed_scale / args.rate
    start = time.monotonic()
    step = 0
    while True:
        source_time = min(duration, step * source_period)
        deadline = start + source_time / args.speed_scale
        remaining = deadline - time.monotonic()
        if remaining > 0.0:
            time.sleep(remaining)
        positions = positions_at(segment, source_time)
        send_positions(writer, segment, positions)
        if args.log_every > 0 and step % args.log_every == 0:
            joint2_index = segment["joint_names"].index("upper_arm_1_joint2")
            print(
                f"segment {segment['index']} t={source_time:.3f}s "
                f"joint2={positions[joint2_index]:+.4f} rad"
            )
        if source_time >= duration:
            break
        step += 1


def modbus_crc(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def signed_u32(high, low):
    value = ((int(high) & 0xFFFF) << 16) | (int(low) & 0xFFFF)
    return value - 0x100000000 if value & 0x80000000 else value


class UpperArm1LiftWriter:
    """Small direct PR-position client for the one fitted upper-arm lift."""

    STATUS_REGISTER = 0x1003
    FAULT_REGISTER = 0x2203
    FORCE_ENABLE_REGISTER = 0x000F
    TRIGGER_REGISTER = 0x6002
    MOTOR_POSITION_REGISTER = 0x602C

    def __init__(self, args):
        self.args = args
        config_path = resolve_hardware_config_path(args.hardware_config)
        if not config_path.exists():
            raise RuntimeError(f"Hardware config does not exist: {config_path}")
        with config_path.open(encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        self.rs485 = config["rs485"]
        self.joint = self.rs485["joints"].get("upper_arm_1_z_joint")
        if self.joint is None or self.joint.get("modbus_address") is None:
            raise RuntimeError("upper_arm_1_z_joint has no RS485 Modbus address")
        self.slave_id = int(self.joint["modbus_address"])
        self.port = args.lift_port or self.rs485["serial_port"]
        self.serial = None
        self.force_enabled = False

    def open(self):
        if not self.args.enable_bus:
            return
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("pyserial is required for --enable-bus") from exc
        self.serial = serial.Serial(
            port=self.port,
            baudrate=int(self.rs485.get("baudrate", 9600)),
            bytesize=int(self.rs485.get("bytesize", 8)),
            parity=self.rs485.get("parity", "N"),
            stopbits=float(self.rs485.get("stopbits", 1)),
            timeout=0.25,
            write_timeout=0.25,
        )

    def close(self):
        if self.serial is not None:
            self.serial.close()
            self.serial = None

    def request(self, body, expected_length, read_retries=1):
        if self.serial is None:
            raise RuntimeError("RS485 port is not open")
        packet = bytes(body) + modbus_crc(body).to_bytes(2, "little")
        response = b""
        for _attempt in range(read_retries):
            self.serial.reset_input_buffer()
            self.serial.write(packet)
            self.serial.flush()
            response = self.serial.read(expected_length)
            if len(response) == expected_length:
                break
            time.sleep(0.03)
        if len(response) != expected_length:
            raise RuntimeError(
                f"Lift Modbus response was short: expected {expected_length} bytes, got {len(response)}"
            )
        if modbus_crc(response[:-2]) != int.from_bytes(response[-2:], "little"):
            raise RuntimeError("Lift Modbus response has a bad CRC")
        if response[0] != self.slave_id or response[1] & 0x80:
            raise RuntimeError(f"Lift Modbus response was rejected: {response.hex(' ')}")
        if self.args.lift_frame_gap > 0.0:
            time.sleep(self.args.lift_frame_gap)
        return response

    def read_registers(self, start, count):
        response = self.request(
            bytearray((self.slave_id, 0x03))
            + int(start).to_bytes(2, "big")
            + int(count).to_bytes(2, "big"),
            5 + count * 2,
            read_retries=3,
        )
        if response[1] != 0x03 or response[2] != count * 2:
            raise RuntimeError("Unexpected lift Modbus read response")
        return [int.from_bytes(response[3 + 2 * index : 5 + 2 * index], "big") for index in range(count)]

    def write_single(self, register, value):
        body = bytearray((self.slave_id, 0x06))
        body.extend(int(register).to_bytes(2, "big"))
        body.extend((int(value) & 0xFFFF).to_bytes(2, "big"))
        response = self.request(body, 8)
        if response[:-2] != bytes(body):
            raise RuntimeError(f"Lift write echo mismatch at register 0x{register:04X}")

    def write_pr_registers(self, values):
        """CL2C responds reliably to function 0x06, not the 0x10 batch write."""
        for offset, value in enumerate(values):
            self.write_single(0x6200 + offset, value)

    def enable_force(self):
        """Keep the lift servo enabled across all phases of one complete action."""
        if self.serial is None or self.force_enabled:
            return
        self.write_single(self.FORCE_ENABLE_REGISTER, 1)
        self.force_enabled = True
        print("lift force-enable asserted for complete action")

    def release_force(self):
        """Return enable ownership to the configured DI after the whole action."""
        if self.serial is None or not self.force_enabled:
            return
        try:
            self.write_single(self.FORCE_ENABLE_REGISTER, 0)
            print("lift force-enable released after complete action")
        finally:
            self.force_enabled = False

    def source_to_counts(self, position_m):
        return int(
            round(
                float(position_m) * float(self.joint["position_scale"])
                + float(self.joint.get("position_offset", 0.0))
            )
        )

    def read_position_counts(self):
        return signed_u32(*self.read_registers(self.MOTOR_POSITION_REGISTER, 2))

    def move_and_confirm(self, position_m, label):
        target = self.source_to_counts(position_m)
        if self.serial is None:
            print(
                f"DRY-RUN lift {label}: would command z={position_m:+.6f} m "
                f"({target} counts) and verify arrival"
            )
            return
        target_u32 = target & 0xFFFFFFFF
        values = (
            0x0001,
            (target_u32 >> 16) & 0xFFFF,
            target_u32 & 0xFFFF,
            self.args.lift_play_speed_rpm,
            self.args.lift_play_accel_ms_per_1000rpm,
            self.args.lift_play_decel_ms_per_1000rpm,
            0,
            0,
        )
        self.enable_force()
        self.write_pr_registers(values)
        self.write_single(self.TRIGGER_REGISTER, 0x0010)
        deadline = time.monotonic() + self.args.lift_arrival_timeout
        stable_samples = 0
        last_position = None
        while time.monotonic() < deadline:
            status = self.read_registers(self.STATUS_REGISTER, 1)[0]
            if status & 0x0001:
                fault = self.read_registers(self.FAULT_REGISTER, 1)[0]
                raise RuntimeError(f"Lift fault during {label}: 0x{fault:04X}")
            last_position = self.read_position_counts()
            if abs(last_position - target) <= self.args.lift_arrival_tolerance_pulses:
                stable_samples += 1
                if stable_samples >= 3:
                    print(
                        f"lift {label}: reached {last_position} counts "
                        f"(target {target})"
                    )
                    return
            else:
                stable_samples = 0
            time.sleep(self.args.lift_arrival_poll)
        raise RuntimeError(
            f"Lift did not reach {label}: target={target}, last={last_position}"
        )


def lift_endpoint_from_segment(segment):
    try:
        index = segment["joint_names"].index("upper_arm_1_z_joint")
    except ValueError as exc:
        raise RuntimeError(
            f"Segment {segment.get('index')} has no upper_arm_1_z_joint position"
        ) from exc
    return float(segment["points"][-1]["positions"][index])


def home_lift_and_verify(args):
    """Run the independent CL2C origin-home check before CAN feed playback."""
    script = Path(__file__).with_name("home_upper_arm1_z_rs485.py")
    command = [
        sys.executable,
        str(script),
        "--hardware-config",
        args.hardware_config,
        "--home-source",
        args.lift_home_source,
        "--direction",
        args.lift_home_direction,
        "--high-speed-rpm",
        str(args.lift_home_high_speed_rpm),
        "--low-speed-rpm",
        str(args.lift_home_low_speed_rpm),
        "--timeout",
        str(args.lift_home_timeout),
    ]
    if args.lift_port:
        command.extend(("--port", args.lift_port))
    if args.enable_bus:
        command.append("--enable-bus")

    mode = "hardware" if args.enable_bus else "dry-run"
    print(f"pre-home lift ({mode}): origin={args.lift_home_source}, direction={args.lift_home_direction}")
    try:
        completed = subprocess.run(command, check=False)
    except OSError as exc:
        raise RuntimeError(f"Cannot start lift homing script: {exc}") from exc
    if completed.returncode != 0:
        raise RuntimeError(
            "Lift homing/zero verification failed; CAN joint homing and feed playback are blocked"
        )


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    segments = load_segments(args.trajectory, parse_segment_numbers(args.segments))
    mode = "BUS ENABLED" if args.enable_bus else "DRY-RUN"
    print(f"upper_arm_1 minimal USB-CAN player: {mode}")
    print(f"trajectory={args.trajectory}, segments={args.segments}, rate={args.rate:g} Hz")
    print(
        "Sequence: lift origin home/verify -> CAN joint home/verify -> "
        "selected station segments -> CAN joint home/verify"
    )
    print("Home targets are defined by this host: ID1=3.1416, ID2=0.0, ID3=1.5708 rad.")

    writer = None
    lift_writer = None
    can_lock = None
    lift_lock = None
    try:
        if args.enable_bus:
            can_lock = DeviceLock(
                lock_file_from_hardware_config(args, "can", DEFAULT_CAN_LOCK_FILE),
                "play_upper_arm1_smooth_hardware CAN",
            )
            can_lock.acquire()
        writer = UsbCanWriter(args)

        # --check-home is a read-only diagnostic and must never initiate lift motion.
        if args.home_lift_first and not args.check_home:
            # The subprocess owns the RS485 lock for its complete homing phase.
            # Do not take it in this parent before launching the child, otherwise
            # the same player would reject its own required home operation.
            home_lift_and_verify(args)
        if args.check_home:
            if writer.serial is None:
                raise RuntimeError("--check-home requires --enable-bus")
            print_home_status(read_home_status(writer, args))
            return 0

        if args.play_lift_trajectory:
            lift_writer = UpperArm1LiftWriter(args)
            if args.enable_bus:
                lift_lock = DeviceLock(
                    str(lift_writer.rs485.get("lock_file", DEFAULT_RS485_LOCK_FILE)),
                    "play_upper_arm1_smooth_hardware RS485",
                )
                lift_lock.acquire()
            lift_writer.open()
            print(
                "Lift endpoint playback enabled: each selected phase waits for "
                "upper_arm_1_z_joint arrival before its CAN segment starts"
            )

        first_segment = segments[0]
        first_positions = first_segment["points"][0]["positions"]
        first_indices = {name: index for index, name in enumerate(first_segment["joint_names"])}
        if args.home_first:
            move_to_confirmed_home(writer, args, "pre-home")
        else:
            for motor in MOTORS:
                writer.send(
                    setup_frames(
                        motor,
                        raw_position(motor, first_positions[first_indices[motor["joint"]]]),
                        motor["limit_spd"],
                    ),
                    setup=True,
                )

        # The home setup deliberately uses a low speed. Restore each motor's
        # normal segment speed before sending the station trajectory.
        normal_limit_frames = [
            parameter_frame(motor["can_id"], 0x7017, struct.pack("<f", motor["limit_spd"]))
            for motor in MOTORS
        ]
        writer.send(normal_limit_frames, setup=True)

        for number, segment in enumerate(segments):
            print(f"Playing segment {segment['index']}: {segment['name']}")
            if lift_writer is not None:
                lift_writer.move_and_confirm(
                    lift_endpoint_from_segment(segment),
                    f"segment {segment['index']}",
                )
            play_segment(writer, segment, args)
            if number + 1 < len(segments) and args.segment_pause > 0.0:
                print(f"Holding endpoint for {args.segment_pause:.1f}s")
                time.sleep(args.segment_pause)

        if args.home_last:
            move_to_confirmed_home(writer, args, "post-home")
        if lift_writer is not None:
            lift_writer.move_and_confirm(0.0, "post-home zero")
    except KeyboardInterrupt:
        print("Stopped by user; motors keep their last CSP target.")
        return 130
    finally:
        if lift_writer is not None:
            try:
                lift_writer.release_force()
            except Exception as exc:
                print(f"WARNING: could not release lift force-enable: {exc}", file=sys.stderr)
            finally:
                lift_writer.close()
        if writer is not None:
            writer.close()
        if lift_lock is not None:
            lift_lock.release()
        if can_lock is not None:
            can_lock.release()
    if writer is not None:
        print(f"Finished. USB-CAN frames sent: {writer.frames_sent}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
