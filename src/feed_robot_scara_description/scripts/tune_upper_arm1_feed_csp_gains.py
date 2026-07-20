#!/usr/bin/python3

import argparse
import json
from pathlib import Path
import struct
import sys
import tempfile
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from execute_saved_trajectory import main as execute_saved_trajectory_main  # noqa: E402
from home_upper_arm1_can_zero import make_zero_payload  # noqa: E402
from play_upper_arm1_smooth_hardware import (  # noqa: E402
    UPPER_ARM_1_CAN_JOINTS,
)


CAN_TOPIC = "/feed_robot/hardware/can_commands"
CAN_STATUS_TOPIC = "/feed_robot/hardware/can_status"
MASTER_ID = 0xFD
UPPER_ARM_1_JOINT_NAMES = [
    "upper_arm_1_joint1",
    "upper_arm_1_joint2",
    "upper_arm_1_end_effector_joint",
]
GAIN_PARAMETERS = [
    ("spd_kp", 0x701F, 1.0),
    ("spd_ki", 0x7020, 0.02),
    ("loc_kp", 0x701E, 60.0),
]
RESTORE_GAIN_VALUES = {
    "spd_kp": 1.0,
    "spd_ki": 0.02,
    "loc_kp": 60.0,
}
RESTORE_GAIN_CAN_IDS = (2,)
MOTION_PARAMETERS = [
    ("speed_scale", 0.7, "轨迹速度比例，越小越慢"),
]


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(
        description=(
            "Interactively tune RS04 CSP gains while repeatedly running one "
            "upper_arm_1 feed segment."
        )
    )
    parser.add_argument(
        "--segments",
        default="3-4",
        help=(
            "Feed/retract segments to run. Default 3-4 runs the first feed-out "
            "and retract pair; use 6-7 for the second station."
        ),
    )
    parser.add_argument(
        "--segment",
        type=int,
        default=None,
        help="Backward-compatible single segment override, for example 3 or 6.",
    )
    parser.add_argument(
        "--tune-can-ids",
        default="2",
        help="Comma-separated CAN IDs to write spd_kp/spd_ki/loc_kp to. Default: 2.",
    )
    parser.add_argument(
        "--joint2-only",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Only home and move upper_arm_1_joint2. Default is all three CAN joints.",
    )
    parser.add_argument(
        "--trajectory",
        default="output/left_cage_sequence_accel_limited.yaml",
    )
    parser.add_argument(
        "--hardware-config",
        default="config/hardware_interface.yaml",
        help="Base hardware config. A temporary all-CSP copy is used for each run.",
    )
    parser.add_argument("--rate", type=float, default=100.0, help="CSP interpolation command rate in Hz.")
    parser.add_argument("--speed-scale", type=float, default=0.5)
    parser.add_argument("--segment-pause", type=float, default=0.0)
    parser.add_argument("--publisher-warmup", type=float, default=2.0)
    parser.add_argument(
        "--method",
        choices=("hermite", "linear"),
        default="hermite",
        help=(
            "CSP reference interpolation. hermite preserves the saved MoveIt "
            "point timing and velocities; endpoint-only smooth blends are intentionally "
            "not used because they can exceed RS04 limit_spd."
        ),
    )
    parser.add_argument(
        "--point-policy",
        choices=("all", "segment_endpoint", "segment_endpoint_hold"),
        default="all",
    )
    parser.add_argument("--home-limit-spd", type=float, default=0.15)
    parser.add_argument(
        "--home-mode",
        choices=("smart", "direct"),
        default="smart",
        help="Use smart to return to the saved motor zero by nearest direction.",
    )
    parser.add_argument("--home-zero-period", type=float, default=6.283185307179586)
    parser.add_argument("--home-feedback-timeout", type=float, default=0.25)
    parser.add_argument(
        "--home-settle",
        type=float,
        default=0.5,
        help="Seconds to keep the enabled CSP home reference after arrival confirmation.",
    )
    parser.add_argument("--home-publisher-warmup", type=float, default=1.0)
    parser.add_argument("--home-repeat", type=int, default=1)
    parser.add_argument("--home-interval", type=float, default=0.5)
    parser.add_argument(
        "--home-wait-arrival",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Wait until every requested motor reports arrival at the saved home pose.",
    )
    parser.add_argument("--home-arrival-timeout", type=float, default=75.0)
    parser.add_argument("--home-arrival-tolerance", type=float, default=0.035)
    parser.add_argument("--home-arrival-poll", type=float, default=0.5)
    parser.add_argument(
        "--post-home",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Return home after each feed/retract run. Use --no-post-home to leave the arm at the segment endpoint.",
    )
    parser.add_argument("--feedback-after-segment", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--feedback-timeout", type=float, default=0.08)
    parser.add_argument("--feedback-wait", type=float, default=0.35)
    parser.add_argument("--gain-publisher-warmup", type=float, default=1.0)
    parser.add_argument("--gain-settle", type=float, default=0.2)
    parser.add_argument(
        "--allow-speed-limit-saturation",
        action="store_true",
        help="Allow a requested speed_scale above the CSP limit_spd-derived safe value.",
    )
    parser.add_argument(
        "--restore-gains-after-run",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Restore CAN ID 2 to its upper-tool measured hold gains before post-home.",
    )
    parser.add_argument(
        "--restore-only",
        action="store_true",
        help="Write CAN ID 2's measured hold gains and exit without moving or homing.",
    )
    parser.add_argument("--once", action="store_true", help="Run one tuning cycle and exit.")
    args = parser.parse_args(argv)
    if args.segment is not None:
        if args.segment <= 0:
            parser.error("--segment must be greater than 0")
        args.segments = str(args.segment)
    if not args.segments.strip():
        parser.error("--segments must not be empty")
    if args.rate <= 0.0:
        parser.error("--rate must be greater than 0")
    if args.speed_scale <= 0.0:
        parser.error("--speed-scale must be greater than 0")
    if args.gain_settle < 0.0:
        parser.error("--gain-settle must be greater than or equal to 0")
    if args.home_repeat < 1:
        parser.error("--home-repeat must be at least 1")
    if args.home_interval < 0.0:
        parser.error("--home-interval must be greater than or equal to 0")
    if args.home_settle < 0.0:
        parser.error("--home-settle must be greater than or equal to 0")
    if args.home_arrival_timeout <= 0.0:
        parser.error("--home-arrival-timeout must be greater than 0")
    if args.home_arrival_tolerance <= 0.0:
        parser.error("--home-arrival-tolerance must be greater than 0")
    if args.home_arrival_poll <= 0.0:
        parser.error("--home-arrival-poll must be greater than 0")
    return args


def resolve_hardware_config(path_text):
    path = Path(path_text).expanduser()
    if path.is_absolute() and path.exists():
        return path
    if path.exists():
        return path
    package_share = Path(get_package_share_directory("feed_robot_scara_description"))
    share_path = package_share / path_text
    if share_path.exists():
        return share_path
    raise RuntimeError(f"Hardware config does not exist: {path_text}")


def load_base_config(path_text):
    path = resolve_hardware_config(path_text)
    with path.open("r", encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def parse_segment_filter(text):
    selected = set()
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        if "-" in item:
            start_text, end_text = item.split("-", 1)
            start = int(start_text)
            end = int(end_text)
            if start > end:
                raise RuntimeError(f"Invalid segment range: {item}")
            selected.update(range(start, end + 1))
        else:
            selected.add(int(item))
    return selected


def csp_safe_speed_scale(args, base_config):
    trajectory_path = Path(args.trajectory).expanduser()
    if not trajectory_path.exists():
        return None

    with trajectory_path.open("r", encoding="utf-8") as stream:
        trajectory = yaml.safe_load(stream)
    selected_indexes = parse_segment_filter(args.segments)
    selected_segments = [
        segment
        for segment in trajectory.get("segments", [])
        if not selected_indexes or int(segment["index"]) in selected_indexes
    ]
    joint_names = ["upper_arm_1_joint2"] if args.joint2_only else UPPER_ARM_1_JOINT_NAMES
    safe_scale = None
    limiting_joint = None
    for joint_name in joint_names:
        joint_config = base_config["can"]["joints"][joint_name]
        limit_spd = float(joint_config.get("default_limit_spd_rad_s", 0.0))
        if limit_spd <= 0.0:
            continue
        peak_velocity = 0.0
        for segment in selected_segments:
            if joint_name not in segment["joint_names"]:
                continue
            joint_index = segment["joint_names"].index(joint_name)
            for point in segment.get("points", []):
                velocities = point.get("velocities", [])
                if joint_index < len(velocities):
                    peak_velocity = max(peak_velocity, abs(float(velocities[joint_index])))
        if peak_velocity <= 1.0e-9:
            continue
        joint_safe_scale = 0.95 * limit_spd / peak_velocity
        if safe_scale is None or joint_safe_scale < safe_scale:
            safe_scale = joint_safe_scale
            limiting_joint = joint_name
    if safe_scale is None:
        return None
    return safe_scale, limiting_joint


def parse_can_ids(text):
    ids = []
    for item in text.split(","):
        item = item.strip()
        if item:
            ids.append(int(item, 0))
    if not ids:
        raise RuntimeError("No CAN IDs supplied for tuning")
    return ids


def prompt_float(label, value, allow_zero=False):
    while True:
        text = input(f"{label} [{value:g}]: ").strip()
        if text.lower() in ("q", "quit", "exit"):
            return None
        if not text:
            return value
        try:
            parsed = float(text)
        except ValueError:
            print("请输入数字，或输入 q 退出。")
            continue
        if parsed < 0.0 or (not allow_zero and parsed <= 0.0):
            print("参数必须大于 0。" if not allow_zero else "参数不能小于 0。")
            continue
        return parsed


def prompt_parameters(current):
    print("")
    print("输入本轮 CSP 参数和速度；直接回车沿用上一次，输入 q 退出。")
    updated = {}
    for name, _index, _default in GAIN_PARAMETERS:
        value = prompt_float(name, current[name], allow_zero=True)
        if value is None:
            return None
        updated[name] = value
    for name, _default, label in MOTION_PARAMETERS:
        value = prompt_float(label, current[name])
        if value is None:
            return None
        updated[name] = value
    return updated


def write_csp_config(base_config):
    config = dict(base_config)
    config["can"] = dict(base_config["can"])
    config["can"]["joints"] = dict(base_config["can"]["joints"])
    for joint_name in UPPER_ARM_1_JOINT_NAMES:
        joint_config = dict(base_config["can"]["joints"][joint_name])
        joint_config["mode"] = "private_csp_position"
        config["can"]["joints"][joint_name] = joint_config

    temp = tempfile.NamedTemporaryFile(
        "w",
        prefix="upper_arm1_all_csp_",
        suffix=".yaml",
        delete=False,
        encoding="utf-8",
    )
    with temp:
        yaml.safe_dump(config, temp, sort_keys=False, allow_unicode=True)
    return Path(temp.name)


def publish_gain_commands(args, can_ids, params, cycle_label):
    rclpy.init(args=None)
    node = rclpy.create_node("upper_arm_1_csp_gain_tuner")
    publisher = node.create_publisher(String, CAN_TOPIC, 10)
    try:
        time.sleep(args.gain_publisher_warmup)
        msg = String()
        msg.data = json.dumps(
            make_gain_payload(can_ids, params, cycle_label),
            separators=(",", ":"),
        )
        publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if args.gain_settle > 0.0:
        time.sleep(args.gain_settle)


def send_legacy_home(
    args,
    label,
    can_ids=None,
    limit_spd=None,
    repeat=None,
    interval=None,
    settle=None,
):
    can_ids = default_home_can_ids(args) if can_ids is None else list(can_ids)
    limit_spd = args.home_limit_spd if limit_spd is None else float(limit_spd)
    repeat = args.home_repeat if repeat is None else int(repeat)
    interval = args.home_interval if interval is None else float(interval)
    settle = args.home_settle if settle is None else float(settle)
    rclpy.init(args=None)
    node = rclpy.create_node("upper_arm_1_legacy_home_command")
    publisher = node.create_publisher(String, CAN_TOPIC, 10)
    token = f"{label}_{time.monotonic_ns()}"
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
    if args.home_wait_arrival:
        subscription = node.create_subscription(String, CAN_STATUS_TOPIC, on_status, 10)
    try:
        print(
            f"[{label}] Smart home CAN IDs {can_ids} at limit_spd={limit_spd:.3f} rad/s"
        )
        time.sleep(args.home_publisher_warmup)
        publish_count = 1 if args.home_wait_arrival else repeat
        for index in range(publish_count):
            payload = make_zero_payload(
                can_ids,
                limit_spd,
                args.home_mode,
                args.home_zero_period,
                args.home_feedback_timeout,
                completion_token=token if args.home_wait_arrival else None,
                completion_label=label,
                arrival_timeout=args.home_arrival_timeout,
                arrival_tolerance=args.home_arrival_tolerance,
                arrival_poll=args.home_arrival_poll,
            )
            msg = String()
            msg.data = json.dumps(payload, separators=(",", ":"))
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)
            if index + 1 < publish_count:
                time.sleep(interval)

        if args.home_wait_arrival:
            print(
                f"[{label}] Waiting for all motors to reach home "
                f"(timeout {args.home_arrival_timeout:.1f}s)"
            )
            deadline = time.monotonic() + args.home_arrival_timeout + 2.0
            while time.monotonic() < deadline and not status["received"]:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not status["received"]:
                print(f"[{label}] ERROR: no home_complete status received")
                return 1
            if not status["ok"]:
                print(
                    f"[{label}] ERROR: home arrival failed: "
                    + json.dumps(status["payload"], ensure_ascii=False)
                )
                return 1
            print(f"[{label}] All motors reached home; CSP hold remains enabled")
    finally:
        if subscription is not None:
            node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if settle > 0.0:
        print(f"[{label}] Holding home reference for {settle:.1f}s")
        time.sleep(settle)
    return 0


def make_gain_payload(can_ids, params, cycle_label):
    commands = []
    for can_id in can_ids:
        frames = []
        for name, index, _default in GAIN_PARAMETERS:
            frames.append(
                make_rs04_type18_frame(
                    can_id,
                    index,
                    struct.pack("<f", float(params[name])),
                    f"set {name}",
                )
            )
        commands.append(
            {
                "joint": f"upper_arm_1_can_id_{can_id}_csp_gains",
                "device_id": f"upper_arm_1_can_id_{can_id}",
                "position": 0.0,
                "unit": "",
                "protocol_frames": frames,
            }
        )
    return {
        "segment_index": 0,
        "segment_name": f"upper_arm_1_csp_gain_tune_{cycle_label}",
        "point_index": 0,
        "commands": commands,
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


def hardware_joint_filter(args):
    if args.joint2_only:
        return "upper_arm_1_joint2"
    return UPPER_ARM_1_CAN_JOINTS


def default_home_can_ids(args):
    if args.joint2_only:
        return [2]
    return [1, 2, 3]


def restore_gain_can_ids(can_ids):
    return [can_id for can_id in can_ids if can_id in RESTORE_GAIN_CAN_IDS]


def make_executor_args(args, csp_config_path, params):
    executor_args = [
        "--trajectory",
        args.trajectory,
        "--mode",
        "hardware",
        "--segments",
        args.segments,
        "--hardware-config",
        str(csp_config_path),
        "--hardware-joints",
        hardware_joint_filter(args),
        "--hardware-point-policy",
        args.point_policy,
        "--hardware-interpolation-rate",
        str(args.rate),
        "--hardware-interpolation-method",
        args.method,
        "--hardware-can-setup-once",
        "--speed-scale",
        str(params["speed_scale"]),
        "--segment-pause",
        str(args.segment_pause),
        "--publisher-warmup",
        str(args.publisher_warmup),
        "--no-hardware-wait-pp-segments",
    ]
    if args.feedback_after_segment:
        executor_args.extend(
            [
                "--hardware-feedback-after-segment",
                "--hardware-feedback-timeout",
                str(args.feedback_timeout),
                "--hardware-feedback-wait",
                str(args.feedback_wait),
            ]
        )
    return executor_args


def run_cycle(args, base_config, can_ids, params, cycle_index):
    csp_config_path = write_csp_config(base_config)
    restore_params = dict(RESTORE_GAIN_VALUES)
    motion_params = dict(params)
    safe_speed = csp_safe_speed_scale(args, base_config)
    if safe_speed is not None and not args.allow_speed_limit_saturation:
        safe_scale, limiting_joint = safe_speed
        if motion_params["speed_scale"] > safe_scale:
            print(
                f"[cycle {cycle_index}] speed_scale={motion_params['speed_scale']:.6g} "
                f"would exceed {limiting_joint} limit_spd; capping to {safe_scale:.6g}. "
                "Use --allow-speed-limit-saturation only for a deliberate limit test."
            )
            motion_params["speed_scale"] = safe_scale
    try:
        print("")
        print(
            f"[cycle {cycle_index}] CSP gains for CAN IDs {can_ids}: "
            f"spd_kp={motion_params['spd_kp']:.6g}, "
            f"spd_ki={motion_params['spd_ki']:.6g}, "
            f"loc_kp={motion_params['loc_kp']:.6g}, "
            f"speed_scale={motion_params['speed_scale']:.6g}"
        )
        hold_can_ids = restore_gain_can_ids(can_ids)
        if hold_can_ids:
            print(
                f"[cycle {cycle_index}] Restore CSP hold gains for CAN IDs {hold_can_ids}: "
                f"spd_kp={restore_params['spd_kp']:.6g}, "
                f"spd_ki={restore_params['spd_ki']:.6g}, "
                f"loc_kp={restore_params['loc_kp']:.6g}"
            )
            publish_gain_commands(
                args,
                hold_can_ids,
                restore_params,
                f"cycle_{cycle_index}_pre_home_hold",
            )
        home_result = send_legacy_home(args, f"cycle-{cycle_index}-pre-home")
        if home_result != 0:
            return home_result

        publish_gain_commands(args, can_ids, motion_params, f"cycle_{cycle_index}_motion")

        result = execute_saved_trajectory_main(
            make_executor_args(args, csp_config_path, motion_params)
        )
        if result != 0:
            return result

        if args.restore_gains_after_run and hold_can_ids:
            print(
                f"[cycle {cycle_index}] Restore CSP hold gains for CAN IDs {hold_can_ids}: "
                f"spd_kp={restore_params['spd_kp']:.6g}, "
                f"spd_ki={restore_params['spd_ki']:.6g}, "
                f"loc_kp={restore_params['loc_kp']:.6g}"
            )
            publish_gain_commands(
                args,
                hold_can_ids,
                restore_params,
                f"cycle_{cycle_index}_post_motion_hold",
            )

        if args.post_home:
            return send_legacy_home(args, f"cycle-{cycle_index}-post-home")
        return 0
    finally:
        try:
            csp_config_path.unlink()
        except OSError:
            pass


def should_continue():
    text = input("\n本轮完成。回车继续下一轮，输入 q 退出: ").strip().lower()
    return text not in ("q", "quit", "exit")


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    base_config = load_base_config(args.hardware_config)
    can_ids = parse_can_ids(args.tune_can_ids)
    params = {name: default for name, _index, default in GAIN_PARAMETERS}
    for name, default, _label in MOTION_PARAMETERS:
        params[name] = getattr(args, name, default)

    if args.restore_only:
        restore_can_ids = restore_gain_can_ids(can_ids)
        if not restore_can_ids:
            print("No measured restore gains are configured for the requested CAN IDs.")
            return 1
        print(
            f"Restore CAN IDs {restore_can_ids}: "
            f"spd_kp={RESTORE_GAIN_VALUES['spd_kp']:.6g}, "
            f"spd_ki={RESTORE_GAIN_VALUES['spd_ki']:.6g}, "
            f"loc_kp={RESTORE_GAIN_VALUES['loc_kp']:.6g}"
        )
        publish_gain_commands(args, restore_can_ids, RESTORE_GAIN_VALUES, "restore_only")
        return 0

    print("upper_arm_1 CSP 增益调参循环")
    print(f"本脚本每轮跑 segments {args.segments}，三轴轨迹强制使用 CSP。")
    if args.joint2_only:
        print("当前为 joint2-only 隔离测试：只回零和驱动 upper_arm_1_joint2。")
    else:
        print("当前为三轴模式：upper_arm_1 三个 CAN 关节都会参与。")
    print(f"每轮先使用旧回零流程，再给 CAN ID {can_ids} 写运动增益并执行喂料段。")
    print("动作结束后默认恢复 CAN ID 2 的实测保持增益 1 / 0.02 / 60，再回零。")
    print("默认使用 MoveIt 原始时间参数的 Hermite 插值，避免 endpoint-septic 速度尖峰。")
    print("speed_scale 越小动作越慢；默认 0.5 会保持在 joint2 0.30 rad/s 限速以内。")
    print("不会写电机零点，也不会修改原始 hardware_interface.yaml。")

    cycle_index = 1
    while True:
        next_params = prompt_parameters(params)
        if next_params is None:
            print("已退出。")
            return 0
        params = next_params
        result = run_cycle(args, base_config, can_ids, params, cycle_index)
        if result != 0:
            return result
        if args.once or not should_continue():
            return 0
        cycle_index += 1
        time.sleep(0.2)


if __name__ == "__main__":
    raise SystemExit(main())
