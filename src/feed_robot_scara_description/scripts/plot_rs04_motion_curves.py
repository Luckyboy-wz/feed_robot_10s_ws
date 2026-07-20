#!/usr/bin/python3

import argparse
import csv
from pathlib import Path
import sys
import math


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Plot RS04 position, velocity, and acceleration curves from telemetry CSV."
    )
    parser.add_argument("csv", help="Telemetry CSV recorded by rs04_usbcan_serial_driver.py.")
    parser.add_argument(
        "--output-dir",
        default="",
        help="Directory for PNG plots. Default: same directory as CSV.",
    )
    parser.add_argument(
        "--prefix",
        default="",
        help="Output file prefix. Default: CSV stem.",
    )
    parser.add_argument(
        "--smooth-window",
        type=int,
        default=3,
        help="Rolling mean window for displayed velocity/acceleration. Use 1 to disable.",
    )
    parser.add_argument(
        "--unwrap-period",
        type=float,
        default=2.0 * math.pi,
        help="Position wrap period in rad. Use 0 to disable unwrapping.",
    )
    return parser.parse_args(argv)


def load_csv(path):
    rows = []
    with path.open("r", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        columns = set(reader.fieldnames or [])
        required = {
            "time_s",
            "source_position_rad",
            "source_velocity_rad_s",
            "source_acceleration_rad_s2",
        }
        missing = sorted(required - columns)
        if missing:
            raise RuntimeError("CSV is missing required columns: " + ", ".join(missing))
        for row in reader:
            rows.append(
                {
                    "time_s": float(row["time_s"]),
                    "source_position_rad": float(row["source_position_rad"]),
                    "source_velocity_rad_s": float(row["source_velocity_rad_s"]),
                    "source_acceleration_rad_s2": float(row["source_acceleration_rad_s2"]),
                }
            )
    if not rows:
        raise RuntimeError("CSV has no samples")
    start_time = rows[0]["time_s"]
    for row in rows:
        row["time_s"] -= start_time
    return rows


def add_unwrapped_position(rows, period):
    if not rows:
        return
    if period <= 0.0:
        for row in rows:
            row["source_position_unwrapped_rad"] = row["source_position_rad"]
        return

    half_period = 0.5 * period
    offset = 0.0
    previous = rows[0]["source_position_rad"]
    rows[0]["source_position_unwrapped_rad"] = previous
    for row in rows[1:]:
        current = row["source_position_rad"]
        delta = current - previous
        if delta > half_period:
            offset -= period
        elif delta < -half_period:
            offset += period
        row["source_position_unwrapped_rad"] = current + offset
        previous = current


def column(rows, name):
    return [row[name] for row in rows]


def rolling(values, window):
    if window <= 1:
        return list(values)
    smoothed = []
    half = window // 2
    for index in range(len(values)):
        start = max(0, index - half)
        end = min(len(values), index + half + 1)
        window_values = values[start:end]
        smoothed.append(sum(window_values) / len(window_values))
    return smoothed


def save_single_plot(rows, x_col, y_col, title, ylabel, output_path, window=1):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    x = column(rows, x_col)
    y = rolling(column(rows, y_col), window)
    fig, ax = plt.subplots(figsize=(11, 4.8), dpi=140)
    ax.plot(x, y, linewidth=1.4)
    ax.set_title(title)
    ax.set_xlabel("time (s)")
    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.35)
    fig.tight_layout()
    fig.savefig(output_path)
    plt.close(fig)


def save_summary_plot(rows, output_path, window=1):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(12, 9), dpi=140, sharex=True)
    curves = [
        ("source_position_unwrapped_rad", "position (rad)", "Position"),
        ("source_velocity_rad_s", "velocity (rad/s)", "Velocity"),
        ("source_acceleration_rad_s2", "acceleration (rad/s^2)", "Acceleration"),
    ]
    for ax, (series_name, ylabel, title) in zip(axes, curves):
        y = rolling(
            column(rows, series_name),
            window if series_name != "source_position_unwrapped_rad" else 1,
        )
        ax.plot(column(rows, "time_s"), y, linewidth=1.2)
        ax.set_ylabel(ylabel)
        ax.set_title(title)
        ax.grid(True, alpha=0.35)
    axes[-1].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(output_path)
    plt.close(fig)


def print_diagnostics(rows, window):
    velocity = rolling(column(rows, "source_velocity_rad_s"), window)
    acceleration = rolling(column(rows, "source_acceleration_rad_s2"), window)
    positions = column(rows, "source_position_unwrapped_rad")
    times = column(rows, "time_s")
    duration = times[-1] - times[0]
    position_span = max(positions) - min(positions)
    max_abs_velocity = max(abs(value) for value in velocity)
    max_abs_acceleration = max(abs(value) for value in acceleration)

    sign = [1 if value > 0.01 else (-1 if value < -0.01 else 0) for value in velocity]
    nonzero = [int(value) for value in sign if int(value) != 0]
    sign_changes = 0
    for previous, current in zip(nonzero, nonzero[1:]):
        if previous != current:
            sign_changes += 1

    print(f"samples: {len(rows)}")
    print(f"duration: {duration:.3f} s")
    print(f"position_span: {position_span:.4f} rad")
    print(f"max_abs_velocity: {max_abs_velocity:.4f} rad/s")
    print(f"max_abs_acceleration: {max_abs_acceleration:.4f} rad/s^2")
    print(f"velocity_sign_changes(|v|>0.01): {sign_changes}")
    if sign_changes > 2:
        print("diagnosis_hint: velocity direction changes repeatedly; likely target replanning, oscillation, or mechanical rebound.")
    if max_abs_acceleration > 2.0:
        print("diagnosis_hint: acceleration spike is high; reduce PP acceleration or look for target jumps.")


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    csv_path = Path(args.csv).expanduser()
    if not csv_path.exists():
        raise RuntimeError(f"CSV does not exist: {csv_path}")

    output_dir = Path(args.output_dir).expanduser() if args.output_dir else csv_path.parent
    output_dir.mkdir(parents=True, exist_ok=True)
    prefix = args.prefix or csv_path.stem

    rows = load_csv(csv_path)
    add_unwrapped_position(rows, float(args.unwrap_period))
    smooth_window = max(1, int(args.smooth_window))

    outputs = {
        "position": output_dir / f"{prefix}_position.png",
        "velocity": output_dir / f"{prefix}_velocity.png",
        "acceleration": output_dir / f"{prefix}_acceleration.png",
        "summary": output_dir / f"{prefix}_summary.png",
    }
    save_single_plot(
        rows,
        "time_s",
        "source_position_unwrapped_rad",
        "RS04 Source Position",
        "position (rad)",
        outputs["position"],
        window=1,
    )
    save_single_plot(
        rows,
        "time_s",
        "source_velocity_rad_s",
        "RS04 Source Velocity",
        "velocity (rad/s)",
        outputs["velocity"],
        window=smooth_window,
    )
    save_single_plot(
        rows,
        "time_s",
        "source_acceleration_rad_s2",
        "RS04 Source Acceleration",
        "acceleration (rad/s^2)",
        outputs["acceleration"],
        window=smooth_window,
    )
    save_summary_plot(rows, outputs["summary"], window=smooth_window)

    print_diagnostics(rows, smooth_window)
    for name, path in outputs.items():
        print(f"{name}: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
