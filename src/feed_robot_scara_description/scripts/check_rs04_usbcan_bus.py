#!/usr/bin/python3

import argparse
import math
from pathlib import Path
import struct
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


MASTER_ID = 0xFD
COMM_GET_DEVICE_ID = 0x00
COMM_READ_PARAMETER = 0x11
DEFAULT_CAN_PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
DEFAULT_CAN_LOCK_FILE = "/tmp/feed_robot_upper_arm1_can.lock"

PARAMETERS = [
    (0x7005, "run_mode", "int8"),
    (0x7019, "mechPos", "float"),
    (0x701B, "mechVel", "float"),
    (0x701C, "VBUS", "float"),
]

# These are read-only RS04 parameters.  Keep them separate from the basic
# health probe so normal connection checks stay short.
CSP_GAIN_PARAMETERS = [
    (0x701E, "loc_kp", "float"),
    (0x701F, "spd_kp", "float"),
    (0x7020, "spd_ki", "float"),
    (0x7017, "limit_spd", "float"),
]


class Rs04UsbcanProbe:
    def __init__(self, port, baudrate, timeout, frame_gap):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.frame_gap = frame_gap
        self.serial = None

    def open(self):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("pyserial is required: sudo apt install python3-serial") from exc

        self.serial = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0.02,
        )
        self.serial.reset_input_buffer()
        self.serial.reset_output_buffer()

    def close(self):
        if self.serial is not None:
            self.serial.close()
            self.serial = None

    def transmit(self, comm_type, motor_id, data=b""):
        extended_can_id = ((int(comm_type) & 0x1F) << 24) | ((MASTER_ID & 0xFFFF) << 8) | (int(motor_id) & 0xFF)
        serial_can_id = (extended_can_id << 3) | 0x04
        payload = bytes(data).ljust(8, b"\x00")[:8]

        frame = bytearray([0x41, 0x54])
        frame.extend(struct.pack(">I", serial_can_id))
        frame.append(0x08)
        frame.extend(payload)
        frame.extend([0x0D, 0x0A])

        self.serial.write(frame)
        self.serial.flush()
        if self.frame_gap > 0.0:
            time.sleep(self.frame_gap)
        return bytes(frame), extended_can_id

    def read_frame(self, timeout):
        deadline = time.monotonic() + timeout
        buffer = bytearray()
        while time.monotonic() < deadline:
            waiting = self.serial.in_waiting
            if waiting:
                buffer.extend(self.serial.read(waiting))
            else:
                data = self.serial.read(1)
                if data:
                    buffer.extend(data)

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
                return self.decode_frame(raw)
        return None

    @staticmethod
    def decode_frame(raw):
        serial_can_id = struct.unpack(">I", raw[2:6])[0]
        extended_can_id = serial_can_id >> 3
        data = raw[7:15]
        return {
            "raw": raw,
            "serial_can_id": serial_can_id,
            "extended_can_id": extended_can_id,
            "comm_type": (extended_can_id >> 24) & 0x1F,
            "extra": (extended_can_id >> 8) & 0xFFFF,
            "host_or_target": extended_can_id & 0xFF,
            "data": data,
        }

    def collect_frames(self, timeout):
        frames = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            frame = self.read_frame(max(0.0, deadline - time.monotonic()))
            if frame is None:
                break
            frames.append(frame)
        return frames

    def ping(self, motor_id):
        self.serial.reset_input_buffer()
        raw, extended_id = self.transmit(COMM_GET_DEVICE_ID, motor_id, b"\x00" * 8)
        frames = self.collect_frames(self.timeout)
        return raw, extended_id, frames

    def read_parameter(self, motor_id, index, value_type):
        self.serial.reset_input_buffer()
        request_data = struct.pack("<HHL", index, 0x0000, 0x00000000)
        raw, extended_id = self.transmit(COMM_READ_PARAMETER, motor_id, request_data)
        frames = self.collect_frames(self.timeout)
        matching = []
        for frame in frames:
            if frame["extra"] != int(motor_id):
                continue
            data = frame["data"]
            if len(data) >= 8 and struct.unpack("<H", data[0:2])[0] == index:
                matching.append(frame)
        value = self.decode_parameter_value(matching[-1]["data"][4:8], value_type) if matching else None
        return raw, extended_id, frames, value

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


def load_can_joint_map(config_path):
    path = resolve_config_path(config_path)
    if not path.exists():
        return {}
    data = yaml.safe_load(path.read_text()) or {}
    joints = data.get("can", {}).get("joints", {})
    mapping = {}
    for joint_name, config in joints.items():
        can_id = config.get("can_id")
        if can_id is None:
            continue
        mapping[int(can_id)] = {
            "joint": joint_name,
            "scale": float(config.get("position_scale", 1.0)),
            "offset": float(config.get("position_offset", 0.0)),
        }
    return mapping


def load_can_lock_file(config_path):
    path = resolve_config_path(config_path)
    if not path.exists():
        return DEFAULT_CAN_LOCK_FILE
    data = yaml.safe_load(path.read_text()) or {}
    return str(data.get("can", {}).get("lock_file", DEFAULT_CAN_LOCK_FILE))


def resolve_config_path(config_path):
    path = Path(config_path)
    if path.exists():
        return path

    candidates = [
        Path.cwd() / "src" / "feed_robot_scara_description" / config_path,
        Path.cwd() / "install" / "feed_robot_scara_description" / "share" / "feed_robot_scara_description" / config_path,
        Path(__file__).resolve().parents[3] / "share" / "feed_robot_scara_description" / config_path,
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return path


def hardware_to_software(value, joint_config):
    scale = joint_config["scale"]
    if scale == 0.0:
        return None
    return (value - joint_config["offset"]) / scale


def format_frame(frame):
    return (
        f"ext=0x{frame['extended_can_id']:08X} "
        f"type=0x{frame['comm_type']:02X} "
        f"extra=0x{frame['extra']:04X} "
        f"host_or_target=0x{frame['host_or_target']:02X} "
        f"data={frame['data'].hex(' ').upper()}"
    )


def wrap_to_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def parse_ids(text):
    ids = []
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        ids.append(int(item, 0))
    return ids


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Check the vendor USB-CAN adapter and RS04 motor responses without moving motors."
    )
    parser.add_argument(
        "--port",
        default=DEFAULT_CAN_PORT,
        help="Verified USB-CAN by-id path; override only after physically verifying the adapter.",
    )
    parser.add_argument("--baudrate", type=int, default=921600)
    parser.add_argument("--timeout", type=float, default=0.20)
    parser.add_argument("--frame-gap", type=float, default=0.003)
    parser.add_argument("--ids", default="1,2,3", help="Comma-separated motor CAN IDs.")
    parser.add_argument("--hardware-config", default="config/hardware_interface.yaml")
    parser.add_argument("--skip-ping", action="store_true", help="Only read parameters.")
    parser.add_argument(
        "--read-csp-gains",
        action="store_true",
        help="Also read CSP loc_kp, spd_kp, spd_ki, and limit_spd; never writes parameters.",
    )
    parser.add_argument("--raw", action="store_true", help="Print every received raw frame.")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    port = args.port
    motor_ids = parse_ids(args.ids)
    can_joint_map = load_can_joint_map(args.hardware_config)
    lock = DeviceLock(load_can_lock_file(args.hardware_config), "check_rs04_usbcan_bus")

    print("RS04 USB-CAN bus check")
    print(f"  port: {port}")
    print(f"  baudrate: {args.baudrate}")
    print(f"  motor IDs: {', '.join(str(item) for item in motor_ids)}")
    print("  this script only reads/pings; it does not command motion")

    probe = Rs04UsbcanProbe(port, args.baudrate, args.timeout, args.frame_gap)
    try:
        lock.acquire()
    except Exception as exc:
        print(f"\n[FAIL] USB-CAN device lock failed: {exc}")
        print("       Stop the current hardware owner before probing this bus.")
        return 2

    try:
        try:
            probe.open()
        except Exception as exc:
            print(f"\n[FAIL] USB-CAN serial port open failed: {exc}")
            print("       Check USB insertion, /dev/ttyUSB* name, and chmod/dialout permission.")
            return 2

        print("\n[OK] USB-CAN serial port opened")
        all_ok = True
        for motor_id in motor_ids:
            print(f"\n=== Motor CAN ID {motor_id} ===")
            motor_ok = False

            if not args.skip_ping:
                raw, extended_id, frames = probe.ping(motor_id)
                print(f"PING TX ext=0x{extended_id:08X} serial={raw.hex(' ').upper()}")
                if frames:
                    motor_ok = True
                    print(f"PING RX frames: {len(frames)}")
                    if args.raw:
                        for frame in frames:
                            print("  " + format_frame(frame))
                else:
                    print("PING RX: no response")

            parameters = list(PARAMETERS)
            if args.read_csp_gains:
                parameters.extend(CSP_GAIN_PARAMETERS)
            for index, name, value_type in parameters:
                raw, extended_id, frames, value = probe.read_parameter(motor_id, index, value_type)
                status = "OK" if value is not None else "NO_RESPONSE"
                print(
                    f"READ {name} 0x{index:04X}: {status}",
                    end="",
                )
                if value is not None:
                    motor_ok = True
                    if isinstance(value, float):
                        if name == "mechPos":
                            text = (
                                f" value={value:+.6f}"
                                f" wrapped[-pi,pi]={wrap_to_pi(value):+.6f}"
                            )
                            joint_config = can_joint_map.get(motor_id)
                            if joint_config is not None:
                                software = hardware_to_software(value, joint_config)
                                text += (
                                    f" software[{joint_config['joint']}]={software:+.6f}"
                                    f" software_wrapped={wrap_to_pi(software):+.6f}"
                                )
                            print(text)
                        else:
                            print(f" value={value:+.6f}")
                    else:
                        print(f" value={value}")
                else:
                    print("")
                if args.raw and frames:
                    for frame in frames:
                        print("  " + format_frame(frame))

            if motor_ok:
                print(f"[PASS] Motor ID {motor_id} responded")
            else:
                all_ok = False
                print(f"[FAIL] Motor ID {motor_id} did not respond")

    finally:
        probe.close()
        lock.release()
        print("\nSerial port closed")

    if all_ok:
        print("\nRESULT: PASS - USB-CAN adapter and requested motor IDs responded")
        return 0

    print("\nRESULT: FAIL - at least one motor ID did not respond")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
