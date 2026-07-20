#!/usr/bin/python3
"""Atomically submit one timestamped target request for the single station.

This helper performs no hardware I/O and never publishes a motor command.  It
uses one String/JSON request rather than a PoseStamped and Bool on separate
topics, because ROS does not guarantee message ordering across those topics.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import Trigger


def resolve_config(path_text: str) -> Path:
    requested = Path(path_text).expanduser()
    candidates = [requested]
    if not requested.is_absolute():
        candidates.extend(
            (
                Path.cwd() / "src" / "feed_robot_scara_description" / requested,
                Path(__file__).resolve().parents[1] / requested,
            )
        )
    return next((path for path in candidates if path.exists()), requested)


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/single_station_hardware_execute.yaml")
    parser.add_argument("--x", type=float)
    parser.add_argument("--y", type=float)
    parser.add_argument("--z", type=float)
    parser.add_argument(
        "--use-nominal",
        action="store_true",
        help="Use nominal_target_xyz_m from the selected config explicitly.",
    )
    parser.add_argument("--frame", default="", help="Empty uses target_frame from config.")
    parser.add_argument("--invalid", action="store_true", help="Publish valid=false for rejection tests.")
    parser.add_argument(
        "--confirm-and-start",
        action="store_true",
        help=(
            "After publishing a valid target, atomically request the one-task confirmation "
            "and start services. This is still a task command, never a direct motor command."
        ),
    )
    parser.add_argument(
        "--warmup-s",
        type=float,
        default=0.30,
        help="Publisher discovery wait before the target is sent.",
    )
    parser.add_argument(
        "--request-repeat-s",
        type=float,
        default=0.25,
        help="Publish the atomic target request repeatedly for this long.",
    )
    parser.add_argument(
        "--publish-rate-hz",
        type=float,
        default=20.0,
        help="Rate used for the two short, ordered publication bursts.",
    )
    parser.add_argument(
        "--delivery-s",
        type=float,
        default=0.15,
        help="Initial wait before asking the manager to acknowledge the request.",
    )
    parser.add_argument(
        "--target-ready-timeout-s",
        type=float,
        default=3.0,
        help="Maximum wait for the manager's target-receipt acknowledgement.",
    )
    args = parser.parse_args(remove_ros_args(args=argv))
    supplied = (args.x, args.y, args.z)
    if args.use_nominal and any(value is not None for value in supplied):
        parser.error("use either --use-nominal or all of --x --y --z")
    if not args.use_nominal and not all(value is not None for value in supplied):
        parser.error("provide all of --x --y --z, or use --use-nominal explicitly")
    if (
        args.warmup_s < 0.0
        or args.request_repeat_s < 0.0
        or args.delivery_s < 0.0
        or args.target_ready_timeout_s <= 0.0
    ):
        parser.error("wait durations must be non-negative")
    if args.publish_rate_hz <= 0.0:
        parser.error("publish-rate-hz must be positive")
    return args


def main(argv=None):
    raw = sys.argv[1:] if argv is None else argv
    args = parse_args(raw)
    config_path = resolve_config(args.config)
    if not config_path.exists():
        raise RuntimeError(f"station config does not exist: {config_path}")
    with config_path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream) or {}
    if args.use_nominal:
        xyz = tuple(float(value) for value in config["nominal_target_xyz_m"])
    else:
        xyz = (float(args.x), float(args.y), float(args.z))

    rclpy.init(args=raw)
    node = Node("submit_single_station_target")
    request_topic = str(config.get("target_request_topic", "")).strip()
    if not request_topic:
        raise RuntimeError(
            "selected config has no target_request_topic; use the atomic hardware profile"
        )
    request_pub = node.create_publisher(String, request_topic, 10)
    target_ready_client = node.create_client(
        Trigger,
        str(config.get("target_ready_service", "/feed_robot/single_station/target_ready")),
    )
    try:
        # A one-shot volatile publisher needs a short discovery window.  This
        # is still harmless with no manager connected; it simply times out and
        # publishes as requested.
        discovery_deadline = time.monotonic() + args.warmup_s
        while time.monotonic() < discovery_deadline:
            if request_pub.get_subscription_count():
                break
            time.sleep(0.01)
        if not target_ready_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("target-ready acknowledgement service is unavailable")
        request_id = f"cli-{node.get_clock().now().nanoseconds}"
        frame_id = args.frame or str(config["target_frame"])

        def publish_burst(duration_s):
            deadline = time.monotonic() + duration_s
            period_s = 1.0 / args.publish_rate_hz
            published = 0
            last_request = None
            while published == 0 or time.monotonic() < deadline:
                request = {
                    "schema": "feed_robot_single_station_target_v1",
                    "request_id": request_id,
                    "stamp_ns": node.get_clock().now().nanoseconds,
                    "frame_id": frame_id,
                    "xyz_m": list(xyz),
                    "valid": not args.invalid,
                }
                message = String()
                message.data = json.dumps(request, ensure_ascii=False, separators=(",", ":"))
                request_pub.publish(message)
                rclpy.spin_once(node, timeout_sec=0.0)
                published += 1
                last_request = request
                remaining = deadline - time.monotonic()
                if remaining > 0.0:
                    time.sleep(min(period_s, remaining))
            return published, last_request

        request_samples, request = publish_burst(args.request_repeat_s)
        if args.delivery_s:
            time.sleep(args.delivery_s)

        def call_trigger(client, label):
            future = client.call_async(Trigger.Request())
            deadline = time.monotonic() + 3.0
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if not future.done():
                raise RuntimeError(f"timeout calling {label}")
            result = future.result()
            if result is None:
                raise RuntimeError(f"{label} returned no response")
            return result

        receipt_deadline = time.monotonic() + args.target_ready_timeout_s
        target_receipt = None
        while time.monotonic() < receipt_deadline:
            target_receipt = call_trigger(target_ready_client, "target_ready")
            if target_receipt.success:
                break
            # Keep the timestamp fresh while waiting for a busy manager.  All
            # retransmissions share one request_id, so the manager treats them
            # as delivery retries rather than new tasks/confirmations.
            extra_samples, request = publish_burst(0.0)
            request_samples += extra_samples
            time.sleep(0.05)
        if target_receipt is None or not target_receipt.success:
            detail = "no response" if target_receipt is None else target_receipt.message
            raise RuntimeError(f"target manager did not acknowledge request: {detail}")
        payload = {
            "target_request_topic": request_topic,
            "request_id": request["request_id"],
            "frame": request["frame_id"],
            "xyz_m": xyz,
            "valid": request["valid"],
            "request_samples": request_samples,
            "target_receipt": target_receipt.message,
            "direct_motor_command_sent": False,
        }
        if args.confirm_and_start:
            if args.invalid:
                raise RuntimeError("--confirm-and-start cannot be used with --invalid")
            confirm_client = node.create_client(
                Trigger,
                str(config.get("confirm_service", "/feed_robot/single_station/confirm_next_task")),
            )
            start_client = node.create_client(
                Trigger,
                str(config["start_service"]),
            )
            if not confirm_client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("task confirmation service is unavailable")
            if not start_client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("task start service is unavailable")
            confirmation = call_trigger(confirm_client, "confirm_next_task")
            if not confirmation.success:
                raise RuntimeError(f"confirm_next_task rejected: {confirmation.message}")
            start = call_trigger(start_client, "start")
            if not start.success:
                raise RuntimeError(f"start rejected: {start.message}")
            payload["task_confirmation"] = confirmation.message
            payload["task_start"] = start.message
        print(json.dumps(payload, ensure_ascii=False))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
