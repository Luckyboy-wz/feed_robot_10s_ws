#!/usr/bin/python3

import argparse
import json
from pathlib import Path
import sys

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


DEFAULT_STATUS_REGISTER = 0x602A
DEFAULT_STATUS_REGISTER_COUNT = 4
DEFAULT_RS485_LOCK_FILE = "/tmp/feed_robot_upper_arm1_rs485.lock"


class Rs485StatusQuery:
    def __init__(self, args):
        self.args = args
        self.hardware_config = self.load_hardware_config(args.hardware_config)
        self.joint_config = self.find_joint_config(args.joint)
        self.rs485_config = self.hardware_config["rs485"]

    def load_hardware_config(self, path):
        config_path = Path(path).expanduser()
        if not config_path.is_absolute():
            candidates = [
                config_path,
                Path(__file__).resolve().parents[1] / path,
            ]
            config_path = next((candidate for candidate in candidates if candidate.exists()), config_path)
            if not config_path.exists():
                package_share = Path(get_package_share_directory("feed_robot_scara_description"))
                config_path = package_share / path
        if not config_path.exists():
            raise RuntimeError(f"Hardware config does not exist: {config_path}")

        with config_path.open("r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        if config.get("format") != "feed_robot_hardware_interface_v1":
            raise RuntimeError(f"Unsupported hardware config format: {config.get('format')!r}")
        if "rs485" not in config or "joints" not in config["rs485"]:
            raise RuntimeError("Hardware config is missing rs485.joints")
        return config

    def find_joint_config(self, joint_name):
        joint_config = self.hardware_config["rs485"]["joints"].get(joint_name)
        if joint_config is None:
            raise RuntimeError(f"Joint is not mapped as an RS485 joint: {joint_name}")
        if joint_config.get("modbus_address") is None:
            raise RuntimeError(f"RS485 joint has no modbus_address: {joint_name}")
        return joint_config

    def run(self):
        request = self.build_read_holding_registers_request(
            int(self.joint_config["modbus_address"]),
            self.args.start_register,
            self.args.register_count,
        )

        if not self.args.enable_bus:
            print(
                json.dumps(
                    {
                        "mode": "dry-run",
                        "joint": self.args.joint,
                        "device_id": self.joint_config.get("device_id"),
                        "slave_id": int(self.joint_config["modbus_address"]),
                        "request": request.hex(" ").upper(),
                        "status_registers": self.status_register_map(),
                    },
                    indent=2,
                    sort_keys=True,
                )
            )
            return

        response = self.query_serial(request)
        status = self.parse_status_response(response)
        print(json.dumps(status, indent=2, sort_keys=True))

    def query_serial(self, request):
        lock = DeviceLock(
            str(self.rs485_config.get("lock_file", DEFAULT_RS485_LOCK_FILE)),
            "query_rs485_status",
        )
        lock.acquire()
        try:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError("pyserial is required for --enable-bus") from exc

            port = self.args.port or self.rs485_config.get("serial_port", "/dev/ttyUSB0")
            baudrate = self.args.baudrate or int(self.rs485_config.get("baudrate", 115200))
            bytesize = self.args.bytesize or int(self.rs485_config.get("bytesize", 8))
            parity = self.args.parity or self.rs485_config.get("parity", "N")
            stopbits = self.args.stopbits or float(self.rs485_config.get("stopbits", 1))
            expected_response_length = 5 + self.args.register_count * 2

            with serial.Serial(
                port=port,
                baudrate=baudrate,
                bytesize=bytesize,
                parity=parity,
                stopbits=stopbits,
                timeout=self.args.timeout,
            ) as serial_port:
                serial_port.reset_input_buffer()
                serial_port.write(request)
                serial_port.flush()
                response = serial_port.read(expected_response_length)
        finally:
            lock.release()

        if len(response) != expected_response_length:
            raise RuntimeError(
                f"Short Modbus response: expected {expected_response_length} bytes, got {len(response)}"
            )
        return response

    def parse_status_response(self, response):
        body = response[:-2]
        expected_crc = int.from_bytes(response[-2:], byteorder="little", signed=False)
        actual_crc = self.modbus_crc(body)
        if actual_crc != expected_crc:
            raise RuntimeError(
                f"Bad Modbus CRC: expected 0x{expected_crc:04X}, computed 0x{actual_crc:04X}"
            )

        slave_id = body[0]
        function_code = body[1]
        if function_code & 0x80:
            exception_code = body[2] if len(body) > 2 else None
            raise RuntimeError(f"Modbus exception response: code={exception_code}")
        if function_code != 0x03:
            raise RuntimeError(f"Unexpected Modbus function code: 0x{function_code:02X}")

        byte_count = body[2]
        register_bytes = body[3 : 3 + byte_count]
        registers = []
        for index in range(0, len(register_bytes), 2):
            registers.append(int.from_bytes(register_bytes[index : index + 2], "big", signed=False))

        status = {
            "joint": self.args.joint,
            "device_id": self.joint_config.get("device_id"),
            "slave_id": slave_id,
            "raw_response": response.hex(" ").upper(),
            "registers": [
                {
                    "address": f"0x{self.args.start_register + index:04X}",
                    "value": value,
                }
                for index, value in enumerate(registers)
            ],
        }

        if self.args.start_register == DEFAULT_STATUS_REGISTER and len(registers) >= 4:
            command_counts = self.combine_signed_u32(registers[0], registers[1])
            motor_counts = self.combine_signed_u32(registers[2], registers[3])
            status.update(
                {
                    "command_position_counts": command_counts,
                    "motor_position_counts": motor_counts,
                    "command_position_source_unit": self.counts_to_source_unit(command_counts),
                    "motor_position_source_unit": self.counts_to_source_unit(motor_counts),
                    "source_unit": self.joint_config.get("source_unit", ""),
                }
            )
        return status

    def counts_to_source_unit(self, counts):
        scale = float(self.joint_config.get("position_scale", 1.0))
        offset = float(self.joint_config.get("position_offset", 0.0))
        if scale == 0.0:
            return None
        return (counts - offset) / scale

    @staticmethod
    def build_read_holding_registers_request(slave_id, start_register, register_count):
        body = bytearray([slave_id, 0x03])
        body.extend(int(start_register).to_bytes(2, "big", signed=False))
        body.extend(int(register_count).to_bytes(2, "big", signed=False))
        crc = Rs485StatusQuery.modbus_crc(body)
        body.append(crc & 0xFF)
        body.append((crc >> 8) & 0xFF)
        return bytes(body)

    @staticmethod
    def combine_signed_u32(high, low):
        value = ((int(high) & 0xFFFF) << 16) | (int(low) & 0xFFFF)
        if value & 0x80000000:
            value -= 0x100000000
        return value

    @staticmethod
    def modbus_crc(data):
        crc = 0xFFFF
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if crc & 0x0001:
                    crc = (crc >> 1) ^ 0xA001
                else:
                    crc >>= 1
        return crc & 0xFFFF

    @staticmethod
    def status_register_map():
        return [
            {"address": "0x602A", "name": "command_position_high"},
            {"address": "0x602B", "name": "command_position_low"},
            {"address": "0x602C", "name": "motor_position_high"},
            {"address": "0x602D", "name": "motor_position_low"},
        ]


def parse_args(argv):
    parser = argparse.ArgumentParser(description="Query CL2C RS485 Modbus status registers.")
    parser.add_argument("--hardware-config", default="config/hardware_interface.yaml")
    parser.add_argument("--joint", default="upper_arm_1_z_joint")
    parser.add_argument("--start-register", type=lambda value: int(value, 0), default=DEFAULT_STATUS_REGISTER)
    parser.add_argument("--register-count", type=int, default=DEFAULT_STATUS_REGISTER_COUNT)
    parser.add_argument("--port", default=None)
    parser.add_argument("--baudrate", type=int, default=None)
    parser.add_argument("--bytesize", type=int, default=None)
    parser.add_argument("--parity", default=None)
    parser.add_argument("--stopbits", type=float, default=None)
    parser.add_argument("--timeout", type=float, default=0.2)
    parser.add_argument("--enable-bus", action="store_true")
    args = parser.parse_args(argv)
    if args.register_count <= 0:
        parser.error("--register-count must be greater than 0")
    return args


def main(argv=None):
    try:
        Rs485StatusQuery(parse_args(argv if argv is not None else sys.argv[1:])).run()
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
