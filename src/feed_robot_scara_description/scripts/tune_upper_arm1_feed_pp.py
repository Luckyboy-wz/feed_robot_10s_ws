#!/usr/bin/python3

import argparse
from pathlib import Path
import sys
import tempfile
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.utilities import remove_ros_args


SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from execute_saved_trajectory import main as execute_saved_trajectory_main  # noqa: E402
from home_upper_arm1_can_zero import main as home_upper_arm1_can_zero_main  # noqa: E402
from play_upper_arm1_smooth_hardware import UPPER_ARM_1_CAN_JOINTS  # noqa: E402


JOINT2_NAME = "upper_arm_1_joint2"


def send_upper_arm_1_home(args, _label):
    """Call the dedicated home program so this tuner is independent of playback."""
    home_args = [
        "--can-ids",
        "1,2,3",
        "--limit-spd",
        str(args.home_limit_spd),
        "--home-mode",
        args.home_mode,
        "--zero-period",
        str(args.home_zero_period),
        "--feedback-timeout",
        str(args.home_feedback_timeout),
        "--arrival-timeout",
        str(args.home_arrival_timeout),
        "--arrival-tolerance",
        str(args.home_arrival_tolerance),
        "--arrival-poll",
        str(args.home_arrival_poll),
        "--settle",
        str(args.home_settle),
        "--publisher-warmup",
        str(args.home_publisher_warmup),
    ]
    home_args.append("--wait-arrival" if args.home_wait_arrival else "--no-wait-arrival")
    return home_upper_arm1_can_zero_main(home_args)


def parse_args(argv):
    argv = remove_ros_args(args=argv)
    parser = argparse.ArgumentParser(
        description=(
            "Interactively tune upper_arm_1 joint2 PP parameters while repeatedly "
            "running one feed segment."
        )
    )
    parser.add_argument(
        "--segment",
        type=int,
        default=3,
        help="Feed segment to run. Segment 3 and 6 both move joint2 about 95 deg.",
    )
    parser.add_argument(
        "--trajectory",
        default="output/left_cage_sequence_trajectory.yaml",
        help="Saved trajectory YAML.",
    )
    parser.add_argument(
        "--hardware-config",
        default="config/hardware_interface.yaml",
        help="Base hardware config. The script writes a temporary tuned copy each run.",
    )
    parser.add_argument("--rate", type=float, default=50.0, help="CSP interpolation command rate in Hz.")
    parser.add_argument("--speed-scale", type=float, default=0.35)
    parser.add_argument("--segment-pause", type=float, default=0.0)
    parser.add_argument("--publisher-warmup", type=float, default=2.0)
    parser.add_argument(
        "--method",
        choices=("cubic", "quintic", "septic", "hermite", "linear"),
        default="septic",
    )
    parser.add_argument(
        "--point-policy",
        choices=("all", "segment_endpoint", "segment_endpoint_hold"),
        default="all",
    )
    parser.add_argument("--home-limit-spd", type=float, default=0.2)
    parser.add_argument(
        "--home-mode",
        choices=("smart", "direct"),
        default="smart",
        help="Use smart to return to the saved motor zero by nearest direction.",
    )
    parser.add_argument("--home-zero-period", type=float, default=6.283185307179586)
    parser.add_argument("--home-feedback-timeout", type=float, default=0.25)
    parser.add_argument("--home-settle", type=float, default=5.0)
    parser.add_argument("--home-wait-arrival", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--home-arrival-timeout", type=float, default=75.0)
    parser.add_argument("--home-arrival-tolerance", type=float, default=0.035)
    parser.add_argument("--home-arrival-poll", type=float, default=0.5)
    parser.add_argument("--home-publisher-warmup", type=float, default=1.0)
    parser.add_argument("--wait-pp-segments", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--pp-arrival-timeout", type=float, default=35.0)
    parser.add_argument("--pp-arrival-tolerance", type=float, default=0.035)
    parser.add_argument("--pp-arrival-poll", type=float, default=0.25)
    parser.add_argument(
        "--post-home",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Also return home after each feed run. Default leaves the arm at the feed endpoint.",
    )
    parser.add_argument("--feedback-after-segment", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--feedback-timeout", type=float, default=0.08)
    parser.add_argument("--feedback-wait", type=float, default=0.35)
    parser.add_argument(
        "--once",
        action="store_true",
        help="Run one tuning cycle and exit after the feed segment.",
    )
    args = parser.parse_args(argv)
    if args.segment <= 0:
        parser.error("--segment must be greater than 0")
    if args.rate <= 0.0:
        parser.error("--rate must be greater than 0")
    if args.speed_scale <= 0.0:
        parser.error("--speed-scale must be greater than 0")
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
        config = yaml.safe_load(stream)
    joint2 = config["can"]["joints"][JOINT2_NAME]
    defaults = {
        "profile_velocity": float(joint2.get("default_profile_velocity_rad_s", 0.20)),
        "profile_accel": float(joint2.get("default_profile_accel_rad_s2", 0.15)),
        "pp_rate": float(joint2.get("pp_command_rate_hz", 3.0)),
    }
    return config, defaults


def prompt_float(label, value, unit):
    while True:
        text = input(f"{label} [{value:g} {unit}]: ").strip()
        if text.lower() in ("q", "quit", "exit"):
            return None
        if not text:
            return value
        try:
            parsed = float(text)
        except ValueError:
            print("请输入数字，或输入 q 退出。")
            continue
        if parsed <= 0.0:
            print("参数必须大于 0。")
            continue
        return parsed


def prompt_parameters(current):
    print("")
    print("输入本轮 joint2 PP 参数；直接回车沿用上一次，输入 q 退出。")
    velocity = prompt_float("1) PP速度 vel_max", current["profile_velocity"], "rad/s")
    if velocity is None:
        return None
    accel = prompt_float("2) PP加速度 acc_set", current["profile_accel"], "rad/s^2")
    if accel is None:
        return None
    pp_rate = prompt_float("3) PP中间目标频率", current["pp_rate"], "Hz")
    if pp_rate is None:
        return None
    return {
        "profile_velocity": velocity,
        "profile_accel": accel,
        "pp_rate": pp_rate,
    }


def write_tuned_config(base_config, params, arrival_tolerance):
    config = dict(base_config)
    config["can"] = dict(base_config["can"])
    config["can"]["joints"] = dict(base_config["can"]["joints"])
    joint2 = dict(base_config["can"]["joints"][JOINT2_NAME])
    joint2["mode"] = "private_pp_position"
    joint2["default_profile_velocity_rad_s"] = float(params["profile_velocity"])
    joint2["default_profile_accel_rad_s2"] = float(params["profile_accel"])
    joint2["pp_command_policy"] = "sampled"
    joint2["pp_command_rate_hz"] = float(params["pp_rate"])
    joint2["pp_arrival_tolerance"] = float(arrival_tolerance)
    config["can"]["joints"][JOINT2_NAME] = joint2

    temp = tempfile.NamedTemporaryFile(
        "w",
        prefix="upper_arm1_joint2_pp_",
        suffix=".yaml",
        delete=False,
        encoding="utf-8",
    )
    with temp:
        yaml.safe_dump(config, temp, sort_keys=False, allow_unicode=True)
    return Path(temp.name)


def make_executor_args(args, tuned_config_path):
    executor_args = [
        "--trajectory",
        args.trajectory,
        "--mode",
        "hardware",
        "--segments",
        str(args.segment),
        "--hardware-config",
        str(tuned_config_path),
        "--hardware-joints",
        UPPER_ARM_1_CAN_JOINTS,
        "--hardware-point-policy",
        args.point_policy,
        "--hardware-interpolation-rate",
        str(args.rate),
        "--hardware-interpolation-method",
        args.method,
        "--hardware-can-setup-once",
        "--speed-scale",
        str(args.speed_scale),
        "--segment-pause",
        str(args.segment_pause),
        "--publisher-warmup",
        str(args.publisher_warmup),
        "--hardware-pp-arrival-timeout",
        str(args.pp_arrival_timeout),
        "--hardware-pp-arrival-tolerance",
        str(args.pp_arrival_tolerance),
        "--hardware-pp-arrival-poll",
        str(args.pp_arrival_poll),
    ]
    executor_args.append(
        "--hardware-wait-pp-segments"
        if args.wait_pp_segments
        else "--no-hardware-wait-pp-segments"
    )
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


def run_cycle(args, base_config, params, cycle_index):
    tuned_config_path = write_tuned_config(base_config, params, args.pp_arrival_tolerance)
    try:
        print("")
        print(
            f"[cycle {cycle_index}] joint2 PP: "
            f"vel={params['profile_velocity']:.4f} rad/s, "
            f"acc={params['profile_accel']:.4f} rad/s^2, "
            f"rate={params['pp_rate']:.3f} Hz"
        )
        home_result = send_upper_arm_1_home(args, f"cycle-{cycle_index}-pre-home")
        if home_result != 0:
            return home_result

        result = execute_saved_trajectory_main(make_executor_args(args, tuned_config_path))
        if result != 0:
            return result

        if args.post_home:
            return send_upper_arm_1_home(args, f"cycle-{cycle_index}-post-home")
        return 0
    finally:
        try:
            tuned_config_path.unlink()
        except OSError:
            pass


def should_continue():
    text = input("\n本轮完成。回车继续下一轮，输入 q 退出: ").strip().lower()
    return text not in ("q", "quit", "exit")


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    base_config, params = load_base_config(args.hardware_config)
    print("upper_arm_1 joint2 PP 调参循环")
    print(f"本脚本每轮只跑 segment {args.segment}，先 smart home，再执行一次喂料段。")
    print("不会写电机零点，也不会修改原始 hardware_interface.yaml。")

    cycle_index = 1
    while True:
        next_params = prompt_parameters(params)
        if next_params is None:
            print("已退出。")
            return 0
        params = next_params
        result = run_cycle(args, base_config, params, cycle_index)
        if result != 0:
            return result
        if args.once or not should_continue():
            return 0
        cycle_index += 1
        time.sleep(0.2)


if __name__ == "__main__":
    raise SystemExit(main())
