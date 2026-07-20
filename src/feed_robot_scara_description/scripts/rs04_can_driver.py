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


DEFAULT_CAN_LOCK_FILE = "/tmp/feed_robot_upper_arm1_can.lock"


class Rs04CanDriver(Node):
    def __init__(self, args):
        super().__init__("rs04_can_driver")
        self.args = args
        self.bus = None
        self.device_lock = None
        try:
            if args.enable_bus:
                self.device_lock = DeviceLock(args.lock_file, "rs04_can_driver")
                self.device_lock.acquire()
                self.bus = self.open_can_bus()
        except Exception:
            if self.device_lock is not None:
                self.device_lock.release()
            raise
        self.sub = self.create_subscription(String, args.topic, self.on_command, 10)
        mode = "BUS ENABLED" if args.enable_bus else "dry-run"
        self.get_logger().info(f"RS04 CAN driver listening on {args.topic} ({mode})")

    def open_can_bus(self):
        try:
            import can
        except ImportError as exc:
            raise RuntimeError("python-can is required for --enable-bus") from exc

        return can.interface.Bus(
            channel=self.args.interface,
            bustype=self.args.bustype,
            bitrate=self.args.bitrate,
        )

    def destroy_node(self):
        try:
            if self.bus is not None:
                self.bus.shutdown()
        finally:
            if self.device_lock is not None:
                self.device_lock.release()
        return super().destroy_node()

    def on_command(self, msg):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f"Invalid JSON command: {exc}")
            return

        for command in payload.get("commands", []):
            for frame in command.get("protocol_frames", []):
                if frame.get("protocol") != "rs04_private_can":
                    continue
                self.send_or_log(frame)

    def send_or_log(self, frame):
        arbitration_id = int(frame["can_id_extended"])
        data = bytes(int(value) & 0xFF for value in frame.get("data", []))
        if len(data) != int(frame.get("dlc", 8)):
            self.get_logger().error(f"Invalid CAN data length for frame: {frame}")
            return

        if self.args.enable_bus:
            import can

            message = can.Message(
                arbitration_id=arbitration_id,
                data=data,
                is_extended_id=True,
            )
            self.bus.send(message, timeout=self.args.timeout)
            if self.args.frame_gap > 0.0:
                time.sleep(self.args.frame_gap)
            self.get_logger().info(
                f"TX CAN id=0x{arbitration_id:08X} data={data.hex(' ').upper()}"
            )
        else:
            self.get_logger().info(
                "DRY CAN "
                f"op={frame.get('operation')} "
                f"id=0x{arbitration_id:08X} "
                f"data={data.hex(' ').upper()}"
            )


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(description="Dry-run or send RS04 private CAN frames.")
    parser.add_argument("--topic", default="/feed_robot/hardware/can_commands")
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--bustype", default="socketcan")
    parser.add_argument("--bitrate", type=int, default=1000000)
    parser.add_argument("--timeout", type=float, default=0.1)
    parser.add_argument("--frame-gap", type=float, default=0.002)
    parser.add_argument(
        "--lock-file",
        default=DEFAULT_CAN_LOCK_FILE,
        help="Exclusive lock shared with the upper_arm1 hardware bridge and legacy CAN tools.",
    )
    parser.add_argument("--enable-bus", action="store_true")
    return parser.parse_args(argv)


def main(argv=None):
    rclpy.init()
    node = None
    try:
        node = Rs04CanDriver(parse_args(argv if argv is not None else sys.argv[1:]))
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
