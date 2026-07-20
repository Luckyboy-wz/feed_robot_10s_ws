#!/usr/bin/python3

import argparse
import json
import struct
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


CAN_TOPIC = "/feed_robot/hardware/can_commands"
CAN_STATUS_TOPIC = "/feed_robot/hardware/can_status"
MASTER_ID = 0xFD
DEFAULT_CAN_IDS = (1, 2, 3)
HOME_TARGETS = {
    # Keep this legacy direct tool aligned with the bridge and current URDF
    # mapping: source home -pi/2 with offset +pi/2 and scale -1 maps to raw
    # +pi, not raw zero.
    1: 3.1416,
    2: 0.0,
    3: 0.0,
}
SOURCE_HOME_TARGETS = {
    1: -1.5708,
    2: 3.1416,
    3: -1.5708,
}
POSITION_OFFSETS = {
    1: 1.5708,
    2: 3.1416,
    3: -1.5708,
}
POSITION_SCALES = {
    1: -1.0,
    2: -1.0,
    3: -1.0,
}
HOME_LIMITS = {
    3: (-3.1416, 0.0),
}


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(
        description=(
            "Command upper_arm_1 RS04 motors to the folded home pose. "
            "This does not set or change the motor zero."
        )
    )
    parser.add_argument(
        "--can-ids",
        default="1,2,3",
        help="Comma-separated RS04 CAN IDs to home. Default: 1,2,3.",
    )
    parser.add_argument("--topic", default=CAN_TOPIC)
    parser.add_argument(
        "--limit-spd",
        type=float,
        default=0.15,
        help="RS04 CSP limit_spd in rad/s for homing. Start low for zero checks.",
    )
    parser.add_argument(
        "--repeat",
        type=int,
        default=1,
        help="Publish the zero command this many times.",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.5,
        help="Seconds between repeated zero commands.",
    )
    parser.add_argument(
        "--publisher-warmup",
        type=float,
        default=1.0,
        help="Seconds to wait before first publish so the USB-CAN driver subscription is ready.",
    )
    parser.add_argument(
        "--home-mode",
        choices=("smart", "direct"),
        default="smart",
        help=(
            "smart asks the USB-CAN driver to read mechPos and choose the shortest direction; "
            "direct publishes the configured home loc_ref directly."
        ),
    )
    parser.add_argument(
        "--zero-period",
        type=float,
        default=6.283185307179586,
        help="Equivalent position period in rad used by smart homing.",
    )
    parser.add_argument(
        "--feedback-timeout",
        type=float,
        default=0.25,
        help="Seconds the USB-CAN driver waits for each mechPos read during smart homing.",
    )
    parser.add_argument(
        "--wait-arrival",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Wait for USB-CAN feedback confirming every requested motor reached home.",
    )
    parser.add_argument("--arrival-timeout", type=float, default=75.0)
    parser.add_argument("--arrival-tolerance", type=float, default=0.035)
    parser.add_argument("--arrival-poll", type=float, default=0.5)
    parser.add_argument("--settle", type=float, default=0.5)
    args = parser.parse_args(argv)
    if args.limit_spd <= 0.0:
        parser.error("--limit-spd must be greater than 0")
    if args.repeat < 1:
        parser.error("--repeat must be at least 1")
    if args.interval < 0.0:
        parser.error("--interval must be greater than or equal to 0")
    if args.arrival_timeout <= 0.0:
        parser.error("--arrival-timeout must be greater than 0")
    if args.arrival_tolerance <= 0.0:
        parser.error("--arrival-tolerance must be greater than 0")
    if args.arrival_poll <= 0.0:
        parser.error("--arrival-poll must be greater than 0")
    if args.settle < 0.0:
        parser.error("--settle must be greater than or equal to 0")
    args.can_ids = parse_can_ids(args.can_ids)
    return args


def parse_can_ids(text):
    can_ids = []
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        can_id = int(item, 0)
        if can_id < 1 or can_id > 127:
            raise argparse.ArgumentTypeError(f"CAN ID out of RS04 range: {can_id}")
        can_ids.append(can_id)
    if not can_ids:
        return list(DEFAULT_CAN_IDS)
    return can_ids


def make_zero_payload(
    can_ids,
    limit_spd,
    home_mode,
    zero_period,
    feedback_timeout,
    completion_token=None,
    completion_label="upper_arm_1_home",
    arrival_timeout=75.0,
    arrival_tolerance=0.035,
    arrival_poll=0.5,
):
    commands = [
        {
            "joint": f"upper_arm_1_can_id_{can_id}",
            "device_id": f"upper_arm_1_can_id_{can_id}",
            "position": HOME_TARGETS.get(can_id, 0.0),
            "unit": "rad",
            "protocol_frames": make_rs04_home_frames(
                can_id,
                HOME_TARGETS.get(can_id, 0.0),
                limit_spd,
                home_mode,
                zero_period,
                feedback_timeout,
                HOME_LIMITS.get(can_id),
                SOURCE_HOME_TARGETS.get(can_id),
                POSITION_OFFSETS.get(can_id),
                POSITION_SCALES.get(can_id),
            ),
        }
        for can_id in can_ids
    ]
    if completion_token:
        commands.append(
            make_home_wait_command(
                can_ids,
                completion_token,
                completion_label,
                zero_period,
                feedback_timeout,
                arrival_timeout,
                arrival_tolerance,
                arrival_poll,
            )
        )
    return {
        "segment_index": 0,
        "segment_name": "upper_arm_1_drive_zero",
        "point_index": 0,
        "commands": commands,
    }


def make_home_wait_command(
    can_ids,
    token,
    label,
    zero_period,
    feedback_timeout,
    arrival_timeout,
    arrival_tolerance,
    arrival_poll,
):
    return {
        "joint": "upper_arm_1_home_arrival_wait",
        "device_id": "upper_arm_1_home_arrival_wait",
        "position": 0.0,
        "unit": "rad",
        "protocol_frames": [
            {
                "protocol": "rs04_private_can",
                "operation": "wait_home_complete",
                "token": token,
                "label": label,
                "timeout": float(arrival_timeout),
                "poll_period": float(arrival_poll),
                "tolerance": float(arrival_tolerance),
                "zero_period": float(zero_period),
                "feedback_timeout": float(feedback_timeout),
                "reassert_csp_hold": True,
                "joints": [
                    {
                        "can_id": can_id,
                        "source_target": SOURCE_HOME_TARGETS.get(
                            can_id, HOME_TARGETS.get(can_id, 0.0)
                        ),
                        "position_offset": POSITION_OFFSETS.get(can_id, 0.0),
                        "position_scale": POSITION_SCALES.get(can_id, 1.0),
                        "tolerance": float(arrival_tolerance),
                    }
                    for can_id in can_ids
                ],
            }
        ],
    }


def make_rs04_home_frames(
    can_id,
    target_position,
    limit_spd,
    home_mode,
    zero_period,
    feedback_timeout,
    limit,
    source_target,
    position_offset,
    position_scale,
):
    if home_mode == "smart":
        frame = {
            "protocol": "rs04_private_can",
            "operation": "smart_home",
            "can_id": can_id,
            "target_position": float(target_position),
            "limit_spd": float(limit_spd),
            "zero_period": float(zero_period),
            "feedback_timeout": float(feedback_timeout),
        }
        if source_target is not None and position_offset is not None:
            frame["source_target"] = float(source_target)
            frame["position_offset"] = float(position_offset)
            frame["position_scale"] = float(position_scale if position_scale is not None else 1.0)
        if limit is not None:
            frame["lower_limit"] = float(limit[0])
            frame["upper_limit"] = float(limit[1])
        return [frame]
    return make_rs04_zero_frames(can_id, target_position, limit_spd)


def make_rs04_zero_frames(can_id, target_position, limit_spd):
    return [
        make_rs04_type4_disable_frame(can_id),
        make_rs04_type18_frame(can_id, 0x7005, bytes([5]), "set run_mode CSP"),
        make_rs04_type18_frame(can_id, 0x7017, struct.pack("<f", float(limit_spd)), "set limit_spd"),
        make_rs04_type3_enable_frame(can_id),
        make_rs04_type18_frame(can_id, 0x7016, struct.pack("<f", float(target_position)), "set home loc_ref"),
    ]


def make_rs04_type3_enable_frame(can_id):
    return {
        "protocol": "rs04_private_can",
        "operation": "enable",
        "can_id_extended": rs04_extended_id(3, MASTER_ID, can_id),
        "dlc": 8,
        "data": [0] * 8,
    }


def make_rs04_type4_disable_frame(can_id):
    return {
        "protocol": "rs04_private_can",
        "operation": "disable",
        "can_id_extended": rs04_extended_id(4, MASTER_ID, can_id),
        "dlc": 8,
        "data": [0] * 8,
        "description": "disable before mode/speed setup",
    }


def make_rs04_type18_frame(can_id, index, value_bytes, description):
    data = bytearray(8)
    data[0:2] = int(index).to_bytes(2, byteorder="little", signed=False)
    data[4 : 4 + len(value_bytes)] = value_bytes
    return {
        "protocol": "rs04_private_can",
        "operation": "write_parameter",
        "description": description,
        "can_id_extended": rs04_extended_id(0x12, MASTER_ID, can_id),
        "dlc": 8,
        "data": list(data),
        "index": f"0x{index:04X}",
    }


def rs04_extended_id(mode, data, target_id):
    return ((int(mode) & 0x1F) << 24) | ((int(data) & 0xFFFF) << 8) | (int(target_id) & 0xFF)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    rclpy.init()
    node = rclpy.create_node("home_upper_arm1_can_zero")
    publisher = node.create_publisher(String, args.topic, 10)
    token = f"upper_arm_1_home_{time.monotonic_ns()}"
    status = {"received": False, "ok": False, "payload": None}

    def on_status(msg):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if payload.get("event") != "home_complete" or payload.get("token") != token:
            return
        status["received"] = True
        status["ok"] = bool(payload.get("ok", False))
        status["payload"] = payload

    subscription = None
    if args.wait_arrival:
        subscription = node.create_subscription(String, CAN_STATUS_TOPIC, on_status, 10)
    try:
        node.get_logger().info(
            f"Commanding folded home pose ({args.home_mode}) for CAN IDs "
            + ",".join(str(can_id) for can_id in args.can_ids)
            + f" at limit_spd={args.limit_spd:.3f} rad/s"
        )
        time.sleep(args.publisher_warmup)
        publish_count = 1 if args.wait_arrival else args.repeat
        for index in range(publish_count):
            payload = make_zero_payload(
                args.can_ids,
                args.limit_spd,
                args.home_mode,
                args.zero_period,
                args.feedback_timeout,
                completion_token=token if args.wait_arrival else None,
                completion_label="upper_arm_1_home",
                arrival_timeout=args.arrival_timeout,
                arrival_tolerance=args.arrival_tolerance,
                arrival_poll=args.arrival_poll,
            )
            msg = String()
            msg.data = json.dumps(payload, separators=(",", ":"))
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)
            node.get_logger().info(f"Published drive-zero command {index + 1}/{publish_count}")
            if index + 1 < publish_count:
                time.sleep(args.interval)

        if args.wait_arrival:
            deadline = time.monotonic() + args.arrival_timeout + 2.0
            while time.monotonic() < deadline and not status["received"]:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not status["received"]:
                node.get_logger().error("No home_complete status received")
                return 1
            if not status["ok"]:
                node.get_logger().error(
                    "Home arrival failed: " + json.dumps(status["payload"], ensure_ascii=False)
                )
                return 1
            node.get_logger().info("All requested motors reached home and remain CSP-enabled")

        if args.settle > 0.0:
            time.sleep(args.settle)
    finally:
        if subscription is not None:
            node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
