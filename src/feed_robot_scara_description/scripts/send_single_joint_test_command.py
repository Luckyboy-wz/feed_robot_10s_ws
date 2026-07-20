#!/usr/bin/python3

import argparse
import json
from pathlib import Path
import struct
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


class SingleJointTestCommand(Node):
    def __init__(self, args):
        super().__init__("send_single_joint_test_command")
        self.args = args
        self.hardware_config = self.load_hardware_config(args.hardware_config)
        self.bus, self.joint_config = self.find_joint_config(args.joint)
        self.publisher = None

        if args.publish:
            topic = self.hardware_config[self.bus]["topic"]
            self.publisher = self.create_publisher(String, topic, 10)
            self.get_logger().info(f"Publishing {args.joint} test command to {topic}")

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
        return config

    def find_joint_config(self, joint_name):
        matches = []
        for bus in ("rs485", "can"):
            joint_config = self.hardware_config.get(bus, {}).get("joints", {}).get(joint_name)
            if joint_config is not None:
                matches.append((bus, joint_config))
        if not matches:
            raise RuntimeError(f"Joint is not mapped in hardware config: {joint_name}")
        if len(matches) > 1:
            raise RuntimeError(f"Joint is mapped on multiple buses: {joint_name}")
        return matches[0]

    def run(self):
        payload = self.make_payload()
        text = json.dumps(payload, indent=2, sort_keys=True)

        if not self.args.publish:
            self.get_logger().info("Dry-run single-joint hardware command:")
            print(text)
            return

        time.sleep(self.args.publisher_warmup)
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.publisher.publish(msg)
        rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("Single-joint hardware command published")

    def make_payload(self):
        stamp = self.get_clock().now().to_msg()
        source_position = self.resolve_target_position()
        scale = float(self.joint_config.get("position_scale", 1.0))
        offset = float(self.joint_config.get("position_offset", 0.0))
        hardware_position = source_position * scale + offset
        command = {
            "joint": self.args.joint,
            "device_id": self.joint_config["device_id"],
            "position": hardware_position,
            "unit": self.joint_config.get("unit", ""),
            "protocol_frames": self.make_protocol_frames(source_position),
        }
        return {
            "stamp": {
                "sec": stamp.sec,
                "nanosec": stamp.nanosec,
            },
            "segment_index": 0,
            "segment_name": "single_joint_test",
            "point_index": 0,
            "commands": [command],
        }

    def resolve_target_position(self):
        if self.args.position is not None:
            return self.args.position
        if self.args.delta is None:
            raise RuntimeError("Either --position or --delta is required")
        return self.args.current_position + self.args.delta

    def make_protocol_frames(self, source_position):
        if self.bus == "rs485":
            return self.make_cl2c_pr_absolute_frames(source_position)
        if self.bus == "can":
            return self.make_rs04_private_position_frames(source_position)
        return []

    def make_cl2c_pr_absolute_frames(self, source_position):
        address = self.joint_config.get("modbus_address")
        if address is None:
            raise RuntimeError(f"RS485 joint has no modbus_address: {self.args.joint}")

        scale = float(self.joint_config.get("position_scale", 1.0))
        offset = float(self.joint_config.get("position_offset", 0.0))
        target_counts = int(round(source_position * scale + offset))
        target_u32 = target_counts & 0xFFFFFFFF
        position_high = (target_u32 >> 16) & 0xFFFF
        position_low = target_u32 & 0xFFFF
        speed = int(self.args.speed_rpm or self.joint_config.get("default_speed_rpm", 600))
        accel = int(
            self.args.accel_ms_per_1000rpm
            or self.joint_config.get("default_accel_ms_per_1000rpm", 50)
        )
        decel = int(
            self.args.decel_ms_per_1000rpm
            or self.joint_config.get("default_decel_ms_per_1000rpm", 50)
        )

        frames = [
            {
                "protocol": "modbus_rtu",
                "driver": "CL2C-RS57",
                "motor": "57CME12X-BZ",
                "operation": "write_single_register",
                "slave_id": address,
                "register": "0x000F",
                "value": 0x0001,
                "description": "software force enable",
            },
            {
                "protocol": "modbus_rtu",
                "driver": "CL2C-RS57",
                "motor": "57CME12X-BZ",
                "operation": "write_multiple_registers",
                "slave_id": address,
                "start_register": "0x6200",
                "registers": [
                    {"address": "0x6200", "name": "Pr9.00 mode", "value": 0x0001},
                    {"address": "0x6201", "name": "Pr9.01 position_high", "value": position_high},
                    {"address": "0x6202", "name": "Pr9.02 position_low", "value": position_low},
                    {"address": "0x6203", "name": "Pr9.03 speed_rpm", "value": speed},
                    {"address": "0x6204", "name": "Pr9.04 accel", "value": accel},
                    {"address": "0x6205", "name": "Pr9.05 decel", "value": decel},
                    {"address": "0x6206", "name": "Pr9.06 dwell", "value": 0},
                    {"address": "0x6207", "name": "Pr9.07 trigger", "value": 0},
                ],
                "target_counts_signed": target_counts,
            },
            {
                "protocol": "modbus_rtu",
                "driver": "CL2C-RS57",
                "motor": "57CME12X-BZ",
                "operation": "write_single_register",
                "slave_id": address,
                "register": "0x6002",
                "value": 0x0010,
                "description": "trigger PR motion",
            },
        ]
        if self.args.disable_after_arrival:
            frames.append(
                {
                    "protocol": "modbus_rtu",
                    "operation": "wait_for_position_then_disable",
                    "slave_id": address,
                    "target_counts_signed": target_counts,
                    "tolerance_pulses": int(self.args.arrival_tolerance_pulses),
                    "timeout_s": float(self.args.arrival_timeout),
                    "poll_s": float(self.args.arrival_poll),
                    "stable_samples": int(self.args.arrival_stable_samples),
                    "description": (
                        "wait for PR target, then write Pr0.07=0 "
                        "(release software force-enable to DI control)"
                    ),
                }
            )
        return frames

    def make_rs04_private_position_frames(self, source_position):
        can_id = self.joint_config.get("can_id")
        if can_id is None:
            raise RuntimeError(f"CAN joint has no can_id: {self.args.joint}")

        master_id = int(self.hardware_config["can"].get("master_id", 253))
        scale = float(self.joint_config.get("position_scale", 1.0))
        offset = float(self.joint_config.get("position_offset", 0.0))
        target_position = source_position * scale + offset
        limit_spd = float(self.args.limit_spd or self.joint_config.get("default_limit_spd_rad_s", 5.0))

        return [
            self.make_rs04_type4_disable_frame(can_id, master_id),
            self.make_rs04_type18_frame(can_id, master_id, 0x7005, bytes([5]), "set run_mode CSP"),
            self.make_rs04_type3_enable_frame(can_id, master_id),
            self.make_rs04_type18_frame(
                can_id,
                master_id,
                0x7017,
                struct.pack("<f", limit_spd),
                "set limit_spd",
            ),
            self.make_rs04_type18_frame(
                can_id,
                master_id,
                0x7016,
                struct.pack("<f", target_position),
                "set loc_ref",
            ),
        ]

    def make_rs04_type3_enable_frame(self, can_id, master_id):
        return {
            "protocol": "rs04_private_can",
            "operation": "enable",
            "can_id_extended": self.rs04_extended_id(3, master_id, can_id),
            "dlc": 8,
            "data": [0] * 8,
        }

    def make_rs04_type4_disable_frame(self, can_id, master_id):
        return {
            "protocol": "rs04_private_can",
            "operation": "disable",
            "can_id_extended": self.rs04_extended_id(4, master_id, can_id),
            "dlc": 8,
            "data": [0] * 8,
        }

    def make_rs04_type18_frame(self, can_id, master_id, index, value_bytes, description):
        data = bytearray(8)
        data[0:2] = int(index).to_bytes(2, byteorder="little", signed=False)
        data[4 : 4 + len(value_bytes)] = value_bytes
        return {
            "protocol": "rs04_private_can",
            "operation": "write_parameter",
            "description": description,
            "can_id_extended": self.rs04_extended_id(0x12, master_id, can_id),
            "dlc": 8,
            "data": list(data),
            "index": f"0x{index:04X}",
        }

    @staticmethod
    def rs04_extended_id(mode, data, target_id):
        return ((int(mode) & 0x1F) << 24) | ((int(data) & 0xFFFF) << 8) | (int(target_id) & 0xFF)


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(description="Create or publish one hardware joint test command.")
    parser.add_argument("--hardware-config", default="config/hardware_interface.yaml")
    parser.add_argument("--joint", required=True, help="Hardware joint name to command.")
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--position", type=float, help="Absolute target in the joint source unit.")
    target.add_argument("--delta", type=float, help="Relative move from --current-position.")
    parser.add_argument("--current-position", type=float, default=0.0)
    parser.add_argument("--publish", action="store_true", help="Publish to the configured hardware topic.")
    parser.add_argument("--publisher-warmup", type=float, default=1.0)
    parser.add_argument("--speed-rpm", type=int, default=None, help="RS485 PR move speed override.")
    parser.add_argument("--accel-ms-per-1000rpm", type=int, default=None)
    parser.add_argument("--decel-ms-per-1000rpm", type=int, default=None)
    parser.add_argument("--limit-spd", type=float, default=None, help="CAN CSP speed limit override.")
    parser.add_argument(
        "--disable-after-arrival",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "For RS485 PR tests, wait for the target and then write Pr0.07=0. "
            "Default: enabled. This releases RS485 force-enable to the drive's "
            "DI input; it does not necessarily remove motor torque."
        ),
    )
    parser.add_argument("--arrival-tolerance-pulses", type=int, default=200)
    parser.add_argument("--arrival-timeout", type=float, default=30.0)
    parser.add_argument("--arrival-poll", type=float, default=0.10)
    parser.add_argument("--arrival-stable-samples", type=int, default=3)
    args = parser.parse_args(argv)
    if args.arrival_tolerance_pulses < 0:
        parser.error("--arrival-tolerance-pulses must be non-negative")
    if args.arrival_timeout <= 0.0 or args.arrival_poll <= 0.0:
        parser.error("arrival timeout and poll period must be positive")
    if args.arrival_stable_samples < 1:
        parser.error("--arrival-stable-samples must be at least 1")
    return args


def main(argv=None):
    rclpy.init()
    node = SingleJointTestCommand(parse_args(argv if argv is not None else sys.argv[1:]))
    try:
        node.run()
    except Exception as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
