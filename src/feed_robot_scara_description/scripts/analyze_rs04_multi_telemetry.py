#!/usr/bin/python3

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
import sys


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Summarize multi-motor RS04 position, velocity, and tracking telemetry."
    )
    parser.add_argument("csv", help="CSV written by rs04_usbcan_serial_driver.py telemetry.")
    parser.add_argument(
        "--moving-speed-threshold",
        type=float,
        default=0.02,
        help="Absolute source velocity considered moving, in rad/s.",
    )
    parser.add_argument(
        "--settle-window",
        type=float,
        default=1.0,
        help="Final time window used for residual velocity and tracking error, in seconds.",
    )
    return parser.parse_args(argv)


def optional_float(text):
    text = str(text).strip()
    return None if not text else float(text)


def load_rows(path):
    grouped = defaultdict(list)
    with path.open("r", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        required = {
            "time_s",
            "can_id",
            "raw_position_rad",
            "raw_velocity_rad_s",
            "source_position_rad",
            "source_velocity_rad_s",
            "source_acceleration_rad_s2",
        }
        missing = sorted(required - set(reader.fieldnames or []))
        if missing:
            raise RuntimeError("CSV is missing columns: " + ", ".join(missing))
        for raw in reader:
            can_id = int(raw["can_id"])
            grouped[can_id].append(
                {
                    "time": float(raw["time_s"]),
                    "joint_name": raw.get("joint_name", "") or f"can_id_{can_id}",
                    "raw_position": float(raw["raw_position_rad"]),
                    "raw_velocity": float(raw["raw_velocity_rad_s"]),
                    "source_position": float(raw["source_position_rad"]),
                    "source_velocity": float(raw["source_velocity_rad_s"]),
                    "source_acceleration": float(raw["source_acceleration_rad_s2"]),
                    "source_target": optional_float(raw.get("source_target_rad", "")),
                    "position_error": optional_float(raw.get("position_error_rad", "")),
                }
            )
    return grouped


def unwrap_positions(rows, key, output_key, period=2.0 * math.pi):
    values = [row[key] for row in rows]
    if not values:
        return
    offset = 0.0
    previous = values[0]
    rows[0][output_key] = previous
    for row, current in zip(rows[1:], values[1:]):
        delta = current - previous
        if delta > 0.5 * period:
            offset -= period
        elif delta < -0.5 * period:
            offset += period
        row[output_key] = current + offset
        previous = current


def rms(values):
    return math.sqrt(sum(value * value for value in values) / len(values)) if values else 0.0


def percentile(values, ratio):
    if not values:
        return 0.0
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, int(round((len(ordered) - 1) * ratio))))
    return ordered[index]


def sign_changes(values, threshold):
    signs = [1 if value > threshold else -1 if value < -threshold else 0 for value in values]
    nonzero = [value for value in signs if value]
    return sum(previous != current for previous, current in zip(nonzero, nonzero[1:]))


def summarize(can_id, rows, settle_window, moving_threshold):
    rows.sort(key=lambda item: item["time"])
    unwrap_positions(rows, "source_position", "source_position_unwrapped")
    times = [row["time"] for row in rows]
    positions = [row["source_position_unwrapped"] for row in rows]
    velocities = [row["source_velocity"] for row in rows]
    accelerations = [row["source_acceleration"] for row in rows]
    position_velocities = []
    for previous, current in zip(rows, rows[1:]):
        dt = current["time"] - previous["time"]
        if dt > 1.0e-6:
            position_velocities.append(
                (current["source_position_unwrapped"] - previous["source_position_unwrapped"]) / dt
            )
    errors = [abs(row["position_error"]) for row in rows if row["position_error"] is not None]
    final_start = times[-1] - settle_window
    final_rows = [row for row in rows if row["time"] >= final_start]
    final_velocities = [abs(row["source_velocity"]) for row in final_rows]
    final_position_velocities = []
    for previous, current in zip(final_rows, final_rows[1:]):
        dt = current["time"] - previous["time"]
        if dt > 1.0e-6:
            final_position_velocities.append(
                (current["source_position_unwrapped"] - previous["source_position_unwrapped"]) / dt
            )
    final_errors = [
        abs(row["position_error"])
        for row in final_rows
        if row["position_error"] is not None
    ]

    print(f"CAN ID {can_id}  {rows[0]['joint_name']}")
    print(f"  samples: {len(rows)}, duration: {times[-1] - times[0]:.3f} s")
    print(
        f"  position: min={min(positions):+.4f}, max={max(positions):+.4f}, "
        f"span={max(positions) - min(positions):.4f} rad"
    )
    print(
        f"  reported_velocity: peak={max(abs(value) for value in velocities):.4f}, "
        f"rms={rms(velocities):.4f} rad/s, "
        f"direction_changes={sign_changes(velocities, moving_threshold)}"
    )
    print(
        f"  position_derived_velocity: peak={max((abs(value) for value in position_velocities), default=0.0):.4f}, "
        f"rms={rms(position_velocities):.4f} rad/s"
    )
    print(
        f"  acceleration: p95={percentile([abs(value) for value in accelerations], 0.95):.4f}, "
        f"peak={max(abs(value) for value in accelerations):.4f} rad/s^2"
    )
    if errors:
        print(
            f"  tracking_error: rms={rms(errors):.4f}, p95={percentile(errors, 0.95):.4f}, "
            f"peak={max(errors):.4f} rad"
        )
    print(
        f"  final_{settle_window:g}s: reported_peak_speed={max(final_velocities, default=0.0):.4f}, "
        f"position_derived_peak_speed={max((abs(value) for value in final_position_velocities), default=0.0):.4f} rad/s, "
        f"position_p2p={max((row['source_position_unwrapped'] for row in final_rows), default=0.0) - min((row['source_position_unwrapped'] for row in final_rows), default=0.0):.4f} rad"
        + (
            ""
            if not final_errors
            else f", peak_tracking_error={max(final_errors):.4f} rad"
        )
    )


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    path = Path(args.csv).expanduser()
    if not path.exists():
        raise RuntimeError(f"Telemetry CSV does not exist: {path}")
    grouped = load_rows(path)
    if not grouped:
        raise RuntimeError("Telemetry CSV contains no samples")
    for can_id in sorted(grouped):
        summarize(
            can_id,
            grouped[can_id],
            max(0.0, float(args.settle_window)),
            max(0.0, float(args.moving_speed_threshold)),
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
