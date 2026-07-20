#!/usr/bin/python3

import argparse
import json
from pathlib import Path
import sys
import time

import rclpy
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


DEFAULT_RS485_LOCK_FILE = "/tmp/feed_robot_upper_arm1_rs485.lock"


class Rs485ModbusDriver(Node):
    def __init__(self, args):
        super().__init__("rs485_modbus_driver")
        self.args = args
        self.serial = None
        self.device_lock = None
        try:
            if args.enable_bus:
                self.serial = self.open_serial()
            self.sub = self.create_subscription(String, args.topic, self.on_command, 10)
            mode = "BUS ENABLED" if args.enable_bus else "dry-run"
            self.get_logger().info(f"RS485 Modbus driver listening on {args.topic} ({mode})")
        except Exception:
            self.close_transport()
            raise

    def open_serial(self):
        self.device_lock = DeviceLock(DEFAULT_RS485_LOCK_FILE, "rs485_modbus_driver")
        self.device_lock.acquire()
        try:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError("pyserial is required for --enable-bus") from exc

            return serial.Serial(
                port=self.args.port,
                baudrate=self.args.baudrate,
                bytesize=self.args.bytesize,
                parity=self.args.parity,
                stopbits=self.args.stopbits,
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

        for command in payload.get("commands", []):
            for frame in command.get("protocol_frames", []):
                if frame.get("protocol") != "modbus_rtu":
                    continue
                if frame.get("operation") == "wait_for_position_then_disable":
                    self.wait_for_position_then_disable(frame)
                    continue
                raw = self.build_modbus_frame(frame)
                self.send_or_log(frame, raw)

    def wait_for_position_then_disable(self, frame):
        """Verify PR arrival before releasing the RS485 software force-enable.

        The final disable is intentionally sent even when the arrival poll
        times out.  On CL2C, Pr0.07=0 returns enable control to DI; it is not
        an electromagnetic-brake command and may leave a normally-closed DI1
        axis enabled.
        """
        slave_id = int(frame["slave_id"])
        target = int(frame["target_counts_signed"])
        tolerance = int(frame.get("tolerance_pulses", 200))
        timeout_s = float(frame.get("timeout_s", 30.0))
        poll_s = float(frame.get("poll_s", 0.10))
        stable_needed = int(frame.get("stable_samples", 3))
        if not self.args.enable_bus:
            self.get_logger().info(
                "DRY wait-for-arrival "
                f"slave={slave_id} target={target} tolerance={tolerance}, then release Pr0.07"
            )
            return

        last_position = None
        stable_samples = 0
        deadline = time.monotonic() + timeout_s
        try:
            while time.monotonic() < deadline:
                last_position = self.read_signed_position(slave_id)
                error = last_position - target
                if abs(error) <= tolerance:
                    stable_samples += 1
                    if stable_samples >= stable_needed:
                        self.get_logger().info(
                            "PR target reached "
                            f"slave={slave_id} position={last_position} target={target} error={error}"
                        )
                        return
                else:
                    stable_samples = 0
                time.sleep(poll_s)
            raise RuntimeError(
                "PR arrival timeout "
                f"slave={slave_id} target={target} last_position={last_position}"
            )
        finally:
            disable_frame = {
                "operation": "write_single_register",
                "slave_id": slave_id,
                "register": "0x000F",
                "value": 0x0000,
                "description": "release RS485 force-enable after PR test",
            }
            self.send_or_log(disable_frame, self.build_modbus_frame(disable_frame))

    def read_signed_position(self, slave_id):
        body = bytearray([int(slave_id), 0x03])
        body.extend((0x602C).to_bytes(2, "big"))
        body.extend((2).to_bytes(2, "big"))
        crc = self.modbus_crc(body)
        request = bytes(body + bytes((crc & 0xFF, (crc >> 8) & 0xFF)))
        self.serial.reset_input_buffer()
        self.serial.write(request)
        self.serial.flush()
        response = self.serial.read(9)
        if len(response) != 9:
            raise RuntimeError(f"Short position response: expected 9 bytes, got {len(response)}")
        expected_crc = int.from_bytes(response[-2:], byteorder="little", signed=False)
        if self.modbus_crc(response[:-2]) != expected_crc:
            raise RuntimeError("Bad CRC in PR arrival response")
        if response[0] != int(slave_id) or response[1] != 0x03 or response[2] != 4:
            raise RuntimeError("Unexpected Modbus response while waiting for PR arrival")
        value = int.from_bytes(response[3:7], byteorder="big", signed=False)
        return value - 0x100000000 if value & 0x80000000 else value

    def build_modbus_frame(self, frame):
        operation = frame.get("operation")
        slave_id = int(frame["slave_id"])
        if operation == "write_multiple_registers":
            start = self.parse_register(frame["start_register"])
            values = [int(item["value"]) & 0xFFFF for item in frame["registers"]]
            body = bytearray()
            body.append(slave_id)
            body.append(0x10)
            body.extend(start.to_bytes(2, "big"))
            body.extend(len(values).to_bytes(2, "big"))
            body.append(len(values) * 2)
            for value in values:
                body.extend(value.to_bytes(2, "big"))
        elif operation == "write_single_register":
            register = self.parse_register(frame["register"])
            value = int(frame["value"]) & 0xFFFF
            body = bytearray([slave_id, 0x06])
            body.extend(register.to_bytes(2, "big"))
            body.extend(value.to_bytes(2, "big"))
        else:
            raise RuntimeError(f"Unsupported Modbus operation: {operation}")

        crc = self.modbus_crc(body)
        body.append(crc & 0xFF)
        body.append((crc >> 8) & 0xFF)
        return bytes(body)

    def send_or_log(self, frame, raw):
        text = raw.hex(" ").upper()
        if self.args.enable_bus:
            self.serial.write(raw)
            self.serial.flush()
            if self.args.frame_gap > 0.0:
                time.sleep(self.args.frame_gap)
            self.get_logger().info(f"TX Modbus {text}")
        else:
            self.get_logger().info(
                f"DRY Modbus slave={frame.get('slave_id')} op={frame.get('operation')} bytes={text}"
            )

    @staticmethod
    def parse_register(value):
        if isinstance(value, int):
            return value
        return int(str(value), 16)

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


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(description="Dry-run or send CL2C Modbus RTU frames.")
    parser.add_argument("--topic", default="/feed_robot/hardware/rs485_commands")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baudrate", type=int, default=9600)
    parser.add_argument("--bytesize", type=int, default=8)
    parser.add_argument("--parity", default="N")
    parser.add_argument("--stopbits", type=float, default=1)
    parser.add_argument("--timeout", type=float, default=0.1)
    parser.add_argument("--frame-gap", type=float, default=0.02)
    parser.add_argument("--enable-bus", action="store_true")
    return parser.parse_args(argv)


def main(argv=None):
    rclpy.init()
    node = None
    try:
        node = Rs485ModbusDriver(parse_args(argv if argv is not None else sys.argv[1:]))
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
