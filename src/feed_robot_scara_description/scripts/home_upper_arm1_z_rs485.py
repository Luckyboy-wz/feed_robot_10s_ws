#!/usr/bin/python3
"""Home the physical upper-arm lift through its CL2C-RS57 origin/limit input.

The tool owns the RS485 port only for its short execution.  It is deliberately
separate from trajectory playback: homing changes the drive's coordinate frame
and must be completed before any absolute lift command is allowed.
"""

import argparse
import json
from pathlib import Path
import sys
import time

import yaml
from ament_index_python.packages import get_package_share_directory


SCRIPT_DIR = Path(__file__).resolve().parent
SOURCE_ROOT = SCRIPT_DIR.parent if SCRIPT_DIR.name == "scripts" else SCRIPT_DIR
HARDWARE_ROOT = next(
    (path for path in (SOURCE_ROOT / "hardware", SCRIPT_DIR / "hardware") if path.exists()),
    SOURCE_ROOT / "hardware",
)
if str(HARDWARE_ROOT) not in sys.path:
    sys.path.insert(0, str(HARDWARE_ROOT))

from hardware_lock import DeviceLock  # noqa: E402


STATUS_REGISTER = 0x1003
FAULT_REGISTER = 0x2203
TRIGGER_REGISTER = 0x6002
HOME_MODE_REGISTER = 0x600A
HOME_HIGH_SPEED_REGISTER = 0x600F
HOME_LOW_SPEED_REGISTER = 0x6010
HOME_ACCEL_REGISTER = 0x6011
HOME_DECEL_REGISTER = 0x6012
HOME_OVERTRAVEL_REGISTER = 0x6015
MOTOR_POSITION_REGISTER = 0x602C
FORCE_ENABLE_REGISTER = 0x000F
DEFAULT_RS485_LOCK_FILE = "/tmp/feed_robot_upper_arm1_rs485.lock"

IO_FUNCTION_REGISTERS = (0x0145, 0x0147, 0x0149, 0x014B, 0x014D, 0x014F, 0x0151)
IO_FUNCTION_NAMES = {
    0x00: "disabled",
    0x07: "alarm_reset",
    0x08: "servo_enable",
    0x20: "command_trigger",
    0x21: "home_trigger",
    0x22: "emergency_stop",
    0x23: "positive_jog",
    0x24: "negative_jog",
    0x25: "positive_limit",
    0x26: "negative_limit",
    0x27: "origin_signal",
    0x28: "address_0",
    0x29: "address_1",
    0x2A: "address_2",
    0x2B: "address_3",
}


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


def resolve_config(path):
    requested = Path(path).expanduser()
    candidates = [requested]
    if not requested.is_absolute():
        candidates.extend(
            (
                Path(__file__).resolve().parents[1] / requested,
                Path(get_package_share_directory("feed_robot_scara_description")) / requested,
            )
        )
    return next((candidate for candidate in candidates if candidate.exists()), requested)


class Cl2cHoming:
    def __init__(self, args):
        self.args = args
        config_path = resolve_config(args.hardware_config)
        if not config_path.exists():
            raise RuntimeError(f"Hardware config does not exist: {config_path}")
        with config_path.open(encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        self.rs485 = config["rs485"]
        self.joint = self.rs485["joints"].get(args.joint)
        if self.joint is None or self.joint.get("modbus_address") is None:
            raise RuntimeError(f"RS485 joint is not configured: {args.joint}")
        self.slave_id = int(self.joint["modbus_address"])
        self.port = args.port or self.rs485["serial_port"]
        self.serial = None
        self.device_lock = None

    def open(self):
        self.device_lock = DeviceLock(
            str(self.rs485.get("lock_file", DEFAULT_RS485_LOCK_FILE)),
            "home_upper_arm1_z_rs485",
        )
        self.device_lock.acquire()
        try:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError("pyserial is required for --enable-bus") from exc
            self.serial = serial.Serial(
                port=self.port,
                baudrate=self.args.baudrate or int(self.rs485.get("baudrate", 9600)),
                bytesize=self.args.bytesize or int(self.rs485.get("bytesize", 8)),
                parity=self.args.parity or self.rs485.get("parity", "N"),
                stopbits=self.args.stopbits or float(self.rs485.get("stopbits", 1)),
                timeout=self.args.serial_timeout,
                write_timeout=self.args.serial_timeout,
            )
        except Exception:
            self.close()
            raise

    def close(self):
        try:
            if self.serial is not None:
                self.serial.close()
                self.serial = None
        finally:
            if self.device_lock is not None:
                self.device_lock.release()
                self.device_lock = None

    def request(self, body, expected_length):
        if self.serial is None:
            raise RuntimeError("RS485 port is not open")
        packet = bytes(body) + modbus_crc(body).to_bytes(2, "little")
        retries = self.args.read_retries if len(body) >= 2 and body[1] == 0x03 else 1
        response = b""
        for attempt in range(retries):
            self.serial.reset_input_buffer()
            self.serial.write(packet)
            self.serial.flush()
            response = self.serial.read(expected_length)
            if len(response) == expected_length:
                break
            if attempt + 1 < retries:
                time.sleep(self.args.frame_gap)
        if len(response) != expected_length:
            raise RuntimeError(f"Short Modbus response: expected {expected_length} bytes, got {len(response)}")
        expected_crc = int.from_bytes(response[-2:], "little")
        if modbus_crc(response[:-2]) != expected_crc:
            raise RuntimeError("Bad Modbus CRC")
        if response[0] != self.slave_id:
            raise RuntimeError(f"Unexpected Modbus slave response: {response[0]}")
        if response[1] & 0x80:
            raise RuntimeError(f"Modbus exception: 0x{response[2]:02X}")
        if self.args.frame_gap > 0.0:
            time.sleep(self.args.frame_gap)
        return response

    def read_registers(self, start, count):
        response = self.request(
            bytearray((self.slave_id, 0x03))
            + int(start).to_bytes(2, "big")
            + int(count).to_bytes(2, "big"),
            5 + count * 2,
        )
        if response[1] != 0x03 or response[2] != count * 2:
            raise RuntimeError("Unexpected Modbus read response")
        return [int.from_bytes(response[3 + 2 * index : 5 + 2 * index], "big") for index in range(count)]

    def write_register(self, register, value):
        body = bytearray((self.slave_id, 0x06))
        body.extend(int(register).to_bytes(2, "big"))
        body.extend((int(value) & 0xFFFF).to_bytes(2, "big"))
        response = self.request(body, 8)
        if response[:-2] != bytes(body):
            raise RuntimeError(f"Write echo mismatch for register 0x{register:04X}")

    def preflight(self):
        status = self.read_registers(STATUS_REGISTER, 1)[0]
        fault = self.read_registers(FAULT_REGISTER, 1)[0]
        home = self.read_registers(HOME_MODE_REGISTER, 12)
        io = []
        for index, register in enumerate(IO_FUNCTION_REGISTERS, start=1):
            value = self.read_registers(register, 1)[0]
            function = value & 0x7F
            io.append(
                {
                    "input": f"DI{index}",
                    "register": f"0x{register:04X}",
                    "raw": value,
                    "normally_closed": bool(value & 0x80),
                    "function": IO_FUNCTION_NAMES.get(function, f"unknown_0x{function:02X}"),
                }
            )
        return {
            "joint": self.args.joint,
            "port": self.port,
            "slave_id": self.slave_id,
            "status": status,
            "status_bits": self.status_bits(status),
            "fault": fault,
            "home_parameters": {
                "mode": home[0],
                "origin_position_counts": signed_u32(home[1], home[2]),
                "stop_position_counts": signed_u32(home[3], home[4]),
                "high_speed_rpm": home[5],
                "low_speed_rpm": home[6],
                "accel_ms_per_1000rpm": home[7],
                "decel_ms_per_1000rpm": home[8],
                "overtravel_tenths_rev": home[11],
            },
            "input_mapping": io,
        }

    @staticmethod
    def status_bits(value):
        return {
            "fault": bool(value & (1 << 0)),
            "enabled": bool(value & (1 << 1)),
            "running": bool(value & (1 << 2)),
            "command_complete": bool(value & (1 << 4)),
            "path_complete": bool(value & (1 << 5)),
            "home_complete": bool(value & (1 << 6)),
        }

    def home_mode_value(self):
        value = 1 if self.args.direction == "positive" else 0
        if self.args.home_source == "origin":
            value |= 1 << 2
        return value

    def configure_and_start(self):
        # Parameters are RAM-only here.  The program never writes 0x1801=0x2211
        # and therefore never changes the user's power-cycle configuration.
        self.write_register(FORCE_ENABLE_REGISTER, 1)
        self.write_register(HOME_MODE_REGISTER, self.home_mode_value())
        self.write_register(HOME_HIGH_SPEED_REGISTER, self.args.high_speed_rpm)
        self.write_register(HOME_LOW_SPEED_REGISTER, self.args.low_speed_rpm)
        self.write_register(HOME_ACCEL_REGISTER, self.args.accel_ms_per_1000rpm)
        self.write_register(HOME_DECEL_REGISTER, self.args.decel_ms_per_1000rpm)
        self.write_register(HOME_OVERTRAVEL_REGISTER, self.args.overtravel_tenths_rev)
        self.write_register(TRIGGER_REGISTER, 0x0020)

    def verify_home_input_mapping(self, preflight):
        functions = {item["function"] for item in preflight["input_mapping"]}
        if self.args.home_source == "origin":
            expected = "origin_signal"
        elif self.args.direction == "positive":
            expected = "positive_limit"
        else:
            expected = "negative_limit"
        if expected not in functions:
            raise RuntimeError(
                f"Refusing to home: requested {self.args.home_source}/{self.args.direction} "
                f"requires a configured {expected} input, but current mappings are "
                + ", ".join(sorted(functions))
            )

    def wait_for_home(self):
        deadline = time.monotonic() + self.args.timeout
        last_status = None
        last_warning = None
        while time.monotonic() < deadline:
            last_status = self.read_registers(STATUS_REGISTER, 1)[0]
            last_warning = self.read_registers(0x601D, 1)[0]
            bits = self.status_bits(last_status)
            if bits["fault"]:
                raise RuntimeError(f"Drive fault while homing: 0x{self.read_registers(FAULT_REGISTER, 1)[0]:04X}")
            if last_warning in (0x0100, 0x0102):
                raise RuntimeError(f"Homing stopped with PR warning: 0x{last_warning:04X}")
            if bits["home_complete"]:
                return last_status, last_warning
            time.sleep(self.args.poll)
        raise RuntimeError(
            f"Homing timeout after {self.args.timeout:g}s; "
            f"last_status=0x{last_status or 0:04X}, warning=0x{last_warning or 0:04X}"
        )

    def run(self):
        if not self.args.enable_bus:
            print(
                json.dumps(
                    {
                        "mode": "dry-run",
                        "joint": self.args.joint,
                        "port": self.port,
                        "slave_id": self.slave_id,
                        "home_source": self.args.home_source,
                        "direction": self.args.direction,
                        "home_mode_register_0x600A": self.home_mode_value(),
                        "trigger_register_0x6002": 0x20,
                    },
                    indent=2,
                    sort_keys=True,
                )
            )
            return

        self.open()
        try:
            preflight = self.preflight()
            print(json.dumps({"event": "preflight", **preflight}, indent=2, sort_keys=True))
            if self.args.check_only:
                return
            if preflight["fault"]:
                raise RuntimeError(f"Drive is faulted before homing: 0x{preflight['fault']:04X}")
            self.verify_home_input_mapping(preflight)
            self.configure_and_start()
            status, warning = self.wait_for_home()
            positions = self.read_registers(MOTOR_POSITION_REGISTER, 2)
            position_counts = signed_u32(*positions)
            result = {
                "event": "home_complete",
                "joint": self.args.joint,
                "status": status,
                "status_bits": self.status_bits(status),
                "warning": warning,
                "motor_position_counts": position_counts,
                "motor_position_m": (
                    position_counts - float(self.joint.get("position_offset", 0.0))
                )
                / float(self.joint["position_scale"]),
            }
            expected_home_counts = int(round(float(self.joint.get("position_offset", 0.0))))
            if abs(position_counts - expected_home_counts) > self.args.home_position_tolerance_pulses:
                raise RuntimeError(
                    "Drive reported home complete but motor position differs from "
                    f"the configured physical origin ({expected_home_counts} counts): "
                    + json.dumps(result)
                )
            print(json.dumps(result, indent=2, sort_keys=True))
        except Exception:
            if self.serial is not None and not self.args.check_only:
                try:
                    self.write_register(TRIGGER_REGISTER, 0x0040)
                except Exception:
                    pass
            raise
        finally:
            if self.serial is not None and not self.args.check_only and self.args.release_force_enable:
                # On CL2C this gives control back to the configured DI enable
                # input.  A physical brake, if fitted, must be configured on DOx.
                try:
                    self.write_register(FORCE_ENABLE_REGISTER, 0)
                    print(json.dumps({"event": "force_enable_released", "register": "0x000F"}))
                except Exception as exc:
                    print(f"WARNING: could not release force enable: {exc}", file=sys.stderr)
            self.close()


def parse_args(argv):
    parser = argparse.ArgumentParser(description="Home the upper-arm lift using its CL2C RS485 input.")
    parser.add_argument("--hardware-config", default="config/hardware_interface.yaml")
    parser.add_argument("--joint", default="upper_arm_1_z_joint")
    parser.add_argument("--port", default=None)
    parser.add_argument("--baudrate", type=int, default=None)
    parser.add_argument("--bytesize", type=int, default=None)
    parser.add_argument("--parity", default=None)
    parser.add_argument("--stopbits", type=float, default=None)
    parser.add_argument("--serial-timeout", type=float, default=0.25)
    parser.add_argument("--frame-gap", type=float, default=0.03, help="Quiet time after each Modbus frame.")
    parser.add_argument("--read-retries", type=int, default=3)
    parser.add_argument("--check-only", action="store_true", help="Read status, IO mappings, and homing parameters only.")
    parser.add_argument("--enable-bus", action="store_true", help="Open RS485 and transmit; omit for a dry-run.")
    parser.add_argument("--home-source", choices=("origin", "limit"), help="Use a dedicated ORG input or a directional limit input.")
    parser.add_argument("--direction", choices=("positive", "negative"), help="Raw drive direction in which to search for home.")
    parser.add_argument("--high-speed-rpm", type=int, default=30)
    parser.add_argument("--low-speed-rpm", type=int, default=10)
    parser.add_argument("--accel-ms-per-1000rpm", type=int, default=1000)
    parser.add_argument("--decel-ms-per-1000rpm", type=int, default=1000)
    parser.add_argument("--overtravel-tenths-rev", type=int, default=500)
    parser.add_argument("--home-position-tolerance-pulses", type=int, default=200)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--poll", type=float, default=0.10)
    parser.add_argument("--release-force-enable", action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args(argv)
    if not args.check_only and (args.home_source is None or args.direction is None):
        parser.error("actual homing requires both --home-source and --direction")
    if args.low_speed_rpm <= 0 or args.high_speed_rpm <= 0:
        parser.error("homing speeds must be positive")
    if args.timeout <= 0 or args.poll <= 0 or args.serial_timeout <= 0:
        parser.error("timeouts and poll period must be positive")
    if args.frame_gap < 0.0 or args.read_retries < 1:
        parser.error("--frame-gap must be non-negative and --read-retries must be at least 1")
    if args.overtravel_tenths_rev <= 0:
        parser.error("--overtravel-tenths-rev must be positive")
    if args.home_position_tolerance_pulses < 0:
        parser.error("--home-position-tolerance-pulses must be non-negative")
    return args


def main(argv=None):
    try:
        Cl2cHoming(parse_args(argv if argv is not None else sys.argv[1:])).run()
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
