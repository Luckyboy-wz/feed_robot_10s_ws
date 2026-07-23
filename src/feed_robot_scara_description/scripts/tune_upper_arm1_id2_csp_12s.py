#!/usr/bin/python3
"""Interactive ID2 CSP-gain tuner for the safe online 12-second task.

The hardware bridge remains the sole USB-CAN owner.  Each cycle is:
safe-stop preflight -> verified home -> write ID2 gains -> one 12-second task
-> wait for its recorded result.  The tool never writes motor zeroes and never
sends a position reference itself.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
import uuid

import rclpy
import yaml
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


GAIN_ORDER = ("spd_kp", "spd_ki", "loc_kp")
GAIN_LIMITS = {
    "spd_kp": (1.0, 100.0),
    "spd_ki": (0.0, 1.0),
    "loc_kp": (1.0, 200.0),
}
DEFAULT_GAINS = {"spd_kp": 30.0, "spd_ki": 0.02, "loc_kp": 60.0}


def resolve_config(path_text: str) -> Path:
    requested = Path(path_text).expanduser()
    candidates = (
        requested,
        Path.cwd() / "src/feed_robot_scara_description" / requested,
        Path(__file__).resolve().parents[1] / requested,
    )
    return next((path for path in candidates if path.exists()), requested)


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", default="config/single_station_hardware_12s_candidate.yaml"
    )
    parser.add_argument("--can-id", type=int, default=2)
    parser.add_argument("--spd-kp", type=float, default=DEFAULT_GAINS["spd_kp"])
    parser.add_argument("--spd-ki", type=float, default=DEFAULT_GAINS["spd_ki"])
    parser.add_argument("--loc-kp", type=float, default=DEFAULT_GAINS["loc_kp"])
    parser.add_argument("--task-timeout-s", type=float, default=45.0)
    parser.add_argument("--once", action="store_true", help="Run one entered cycle then exit.")
    parser.add_argument(
        "--write-only",
        action="store_true",
        help="Write the supplied ID2 gains and wait for acknowledgement; do not home or move.",
    )
    args = parser.parse_args(remove_ros_args(args=argv))
    if args.task_timeout_s <= 0.0:
        parser.error("--task-timeout-s must be positive")
    validate_gains({"spd_kp": args.spd_kp, "spd_ki": args.spd_ki, "loc_kp": args.loc_kp})
    return args


def validate_gains(gains):
    if set(gains) != set(GAIN_ORDER):
        raise ValueError("gains must contain spd_kp, spd_ki and loc_kp")
    result = {name: float(gains[name]) for name in GAIN_ORDER}
    for name, value in result.items():
        lower, upper = GAIN_LIMITS[name]
        if value < lower or value > upper:
            raise ValueError(f"{name} must be in [{lower:g}, {upper:g}]")
    return result


def prompt_gain(name: str, current: float):
    lower, upper = GAIN_LIMITS[name]
    while True:
        value = input(f"{name} [{current:g}] ({lower:g}..{upper:g}, q=退出): ").strip()
        if value.lower() in ("q", "quit", "exit"):
            return None
        if not value:
            return current
        try:
            return validate_gains({
                "spd_kp": float(value) if name == "spd_kp" else 30.0,
                "spd_ki": float(value) if name == "spd_ki" else 0.02,
                "loc_kp": float(value) if name == "loc_kp" else 60.0,
            })[name]
        except ValueError:
            print("输入超出安全范围或不是数字，请重试。")


def prompt_gains(current):
    print("\n输入本轮 ID2 CSP 参数；直接回车沿用上次值，q 退出。")
    updated = dict(current)
    for name in GAIN_ORDER:
        value = prompt_gain(name, updated[name])
        if value is None:
            return None
        updated[name] = value
    return validate_gains(updated)


class Id2CspTuner(Node):
    def __init__(self, config):
        super().__init__("upper_arm1_id2_csp_12s_tuner")
        self.config = config
        self.can_id = int(config.get("csp_tuning_can_id", 2))
        self.gain_results = {}
        self.task_result = None
        self.gain_pub = self.create_publisher(
            String, "/feed_robot/upper_arm1/csp_gain_command", 10
        )
        self.target_pub = self.create_publisher(
            String, str(config["target_request_topic"]), 10
        )
        self.create_subscription(
            String, "/feed_robot/upper_arm1/csp_gain_result", self._on_gain_result, 10
        )
        self.create_subscription(String, str(config["result_topic"]), self._on_task_result, 10)
        self.safe_stop_client = self.create_client(
            Trigger, "/feed_robot/upper_arm1/safe_stop_preflight"
        )
        self.home_client = self.create_client(Trigger, "/feed_robot/upper_arm1/home")
        self.motion_client = self.create_client(
            SetBool, "/feed_robot/upper_arm1/set_motion_enabled"
        )
        self.target_ready_client = self.create_client(
            Trigger, str(config.get("target_ready_service", "/feed_robot/single_station/target_ready"))
        )
        self.confirm_client = self.create_client(Trigger, str(config["confirm_service"]))
        self.start_client = self.create_client(Trigger, str(config["start_service"]))

    def _on_gain_result(self, message):
        try:
            payload = json.loads(message.data)
            self.gain_results[str(payload.get("request_id", ""))] = payload
        except (TypeError, ValueError, json.JSONDecodeError):
            pass

    def _on_task_result(self, message):
        try:
            self.task_result = json.loads(message.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            pass

    def wait_for_service(self, client, label, timeout_s=3.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError(f"{label} service unavailable")

    def wait_future(self, future, label, timeout_s=5.0):
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            raise RuntimeError(f"timeout calling {label}")
        result = future.result()
        if result is None:
            raise RuntimeError(f"{label} returned no response")
        return result

    def call_trigger(self, client, label):
        self.wait_for_service(client, label)
        result = self.wait_future(client.call_async(Trigger.Request()), label)
        if not result.success:
            raise RuntimeError(f"{label} rejected: {result.message}")
        print(f"{label}: {result.message}")

    def set_motion(self, enabled):
        self.wait_for_service(self.motion_client, "set_motion_enabled")
        request = SetBool.Request()
        request.data = bool(enabled)
        result = self.wait_future(
            self.motion_client.call_async(request), "set_motion_enabled"
        )
        if enabled and not result.success:
            raise RuntimeError(f"set_motion_enabled rejected: {result.message}")
        return result

    def write_gains(self, gains, label):
        request_id = f"id2-gain-{label}-{uuid.uuid4().hex}"
        self.gain_results.pop(request_id, None)
        message = String()
        message.data = json.dumps(
            {
                "request_id": request_id,
                "can_id": self.can_id,
                "gains": gains,
            },
            separators=(",", ":"),
        )
        # Give DDS discovery a brief window, then retry only with the same ID.
        discovery_deadline = time.monotonic() + 0.30
        while time.monotonic() < discovery_deadline:
            if self.gain_pub.get_subscription_count():
                break
            rclpy.spin_once(self, timeout_sec=0.02)
        self.gain_pub.publish(message)
        deadline = time.monotonic() + 3.0
        retried = False
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            result = self.gain_results.get(request_id)
            if result is not None:
                if not result.get("success", False):
                    raise RuntimeError(f"gain write rejected: {result.get('message', result)}")
                print("ID2 gains applied:", json.dumps(result["gains"], ensure_ascii=False))
                return
            if not retried and time.monotonic() + 1.5 < deadline:
                self.gain_pub.publish(message)
                retried = True
        raise RuntimeError("no CSP-gain acknowledgement from hardware bridge")

    def submit_and_start(self):
        request_id = f"id2-tune-{uuid.uuid4().hex}"
        xyz = [float(value) for value in self.config["nominal_target_xyz_m"]]
        frame_id = str(self.config["target_frame"])
        end_publish = time.monotonic() + 0.25
        while True:
            message = String()
            message.data = json.dumps(
                {
                    "schema": "feed_robot_single_station_target_v1",
                    "request_id": request_id,
                    "stamp_ns": self.get_clock().now().nanoseconds,
                    "frame_id": frame_id,
                    "xyz_m": xyz,
                    "valid": True,
                },
                separators=(",", ":"),
            )
            self.target_pub.publish(message)
            rclpy.spin_once(self, timeout_sec=0.0)
            if time.monotonic() >= end_publish:
                break
            time.sleep(0.05)
        self.call_trigger(self.target_ready_client, "target_ready")
        self.call_trigger(self.confirm_client, "confirm_next_task")
        self.task_result = None
        result_not_before_ns = time.time_ns()
        self.call_trigger(self.start_client, "start")
        return result_not_before_ns

    def wait_for_task_result(self, not_before_ns, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.10)
            result = self.task_result
            if result is None:
                continue
            if int(result.get("start_wall_time_ns", 0)) < not_before_ns:
                continue
            if not result.get("success", False):
                raise RuntimeError(
                    f"12-second task failed at {result.get('stage')}: {result.get('message')}"
                )
            print(
                "本轮完成："
                f"elapsed={float(result.get('elapsed_s', 0.0)):.2f}s, "
                f"tracking_error={float(result.get('maximum_tracking_error', 0.0)):.6f} rad"
            )
            return
        raise RuntimeError("timeout waiting for 12-second task result")

    def run_cycle(self, gains, task_timeout_s):
        try:
            self.call_trigger(self.safe_stop_client, "safe_stop_preflight")
            self.call_trigger(self.home_client, "home")
            self.write_gains(gains, "motion")
            self.set_motion(True)
            result_not_before_ns = self.submit_and_start()
            self.wait_for_task_result(result_not_before_ns, task_timeout_s)
        finally:
            # Successful task cleanup already closes the gate.  This is an
            # idempotent fail-closed cleanup for a rejected/failed cycle.
            try:
                self.set_motion(False)
            except Exception:
                pass


def main(argv=None):
    raw = sys.argv[1:] if argv is None else argv
    args = parse_args(raw)
    config_path = resolve_config(args.config)
    if not config_path.exists():
        raise RuntimeError(f"configuration does not exist: {config_path}")
    with config_path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream) or {}
    if str(config.get("backend")) != "hardware" or not bool(config.get("execute_on_hardware")):
        raise RuntimeError("selected configuration is not an executable hardware profile")
    if int(config.get("csp_tuning_can_id", 2)) != args.can_id:
        raise RuntimeError("--can-id must match csp_tuning_can_id in the selected config")

    gains = validate_gains({"spd_kp": args.spd_kp, "spd_ki": args.spd_ki, "loc_kp": args.loc_kp})
    rclpy.init(args=raw)
    node = Id2CspTuner(config)
    try:
        if args.write_only:
            node.write_gains(gains, "write-only")
            print("ID2 参数写入完成；未发送回零、使能或位置运动命令。")
            return 0
        print("ID2 CSP 三参数调参器：每轮执行 5 s 伸出 + 2 s 停留 + 5 s 撤回。")
        print("建议从 spd_kp=30, spd_ki=0.02, loc_kp=60 开始；一次只改一个参数。")
        print("q 可在下一轮输入前退出；每轮都会重新预检和回零。")
        cycle = 1
        while True:
            next_gains = prompt_gains(gains)
            if next_gains is None:
                print("已退出，未发送新的运动命令。")
                return 0
            gains = next_gains
            print(f"\n第 {cycle} 轮：{json.dumps(gains, ensure_ascii=False)}")
            try:
                node.run_cycle(gains, args.task_timeout_s)
            except RuntimeError as exc:
                print(f"本轮失败：{exc}")
            if args.once:
                return 0
            cycle += 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
