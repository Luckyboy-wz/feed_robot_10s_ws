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


class MultiJointTestCommand(Node):
    def __init__(self, args):
        super().__init__("send_multi_joint_test_command")
        self.args = args
        self.hardware_config = self.load_hardware_config(args.hardware_config)
        self.targets = self.parse_joint_targets(args.joint_target)
        self.publisher = None

        if args.publish:
            topic = self.hardware_config["can"]["topic"]
            self.publisher = self.create_publisher(String, topic, 10)
            self.get_logger().info(f"Publishing multi-joint CAN test command to {topic}")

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

    @staticmethod
    def parse_joint_targets(values):
        targets = []
        for value in values:
            if "=" not in value:
                raise RuntimeError(f"Expected --joint-target joint=position, got: {value}")
            joint, position_text = value.split("=", 1)
            joint = joint.strip()
            if not joint:
                raise RuntimeError(f"Empty joint name in target: {value}")
            targets.append((joint, float(position_text)))
        return targets

    def run(self):
        payload = self.make_payload()
        text = json.dumps(payload, indent=2, sort_keys=True)

        if not self.args.publish:
            self.get_logger().info("Dry-run multi-joint CAN hardware command:")
            print(text)
            return

        time.sleep(self.args.publisher_warmup)
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.publisher.publish(msg)
        rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("Multi-joint CAN hardware command published")

    def make_payload(self):
        stamp = self.get_clock().now().to_msg()
        commands = []
        for joint_name, source_position in self.targets:
            joint_config = self.hardware_config["can"]["joints"].get(joint_name)
            if joint_config is None:
                raise RuntimeError(f"Joint is not mapped as a CAN joint: {joint_name}")
            can_id = joint_config.get("can_id")
            if can_id is None:
                raise RuntimeError(f"CAN joint has no can_id: {joint_name}")

            scale = float(joint_config.get("position_scale", 1.0))
            offset = float(joint_config.get("position_offset", 0.0))
            hardware_position = source_position * scale + offset
            commands.append(
                {
                    "joint": joint_name,
                    "device_id": joint_config["device_id"],
                    "position": hardware_position,
                    "unit": joint_config.get("unit", ""),
                    "protocol_frames": self.make_rs04_private_position_frames(
                        can_id,
                        hardware_position,
                    ),
                }
            )

        return {
            "stamp": {
                "sec": stamp.sec,
                "nanosec": stamp.nanosec,
            },
            "segment_index": 0,
            "segment_name": "multi_joint_test",
            "point_index": 0,
            "commands": commands,
        }

    def make_rs04_private_position_frames(self, can_id, target_position):
        master_id = int(self.hardware_config["can"].get("master_id", 253))
        limit_spd = float(self.args.limit_spd)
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
    parser = argparse.ArgumentParser(description="Create or publish one multi-joint CAN test command.")
    parser.add_argument("--hardware-config", default="config/hardware_interface.yaml")
    parser.add_argument(
        "--joint-target",
        action="append",
        required=True,
        help="Target as joint=position_in_rad. May be repeated.",
    )
    parser.add_argument("--limit-spd", type=float, default=0.3)
    parser.add_argument("--publish", action="store_true", help="Publish to the configured CAN topic.")
    parser.add_argument("--publisher-warmup", type=float, default=1.0)
    return parser.parse_args(argv)


def main(argv=None):
    rclpy.init()
    node = MultiJointTestCommand(parse_args(argv if argv is not None else sys.argv[1:]))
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
