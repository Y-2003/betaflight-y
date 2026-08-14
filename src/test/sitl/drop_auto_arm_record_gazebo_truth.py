#!/usr/bin/env python3
"""Record Gazebo ground-truth pose for the drop auto-arm test.

The script subscribes to Gazebo's pose topic, extracts the model pose, and
writes a CSV with relative height and finite-difference velocity.
Use --post-trigger-seconds to keep recording for a fixed window after release.
"""

import argparse
import csv
import json
import math
import subprocess
import sys
import time
from pathlib import Path


DEFAULT_TOPIC = "/world/betaloop_demo/dynamic_pose/info"


def iter_dicts(value):
    if isinstance(value, dict):
        yield value
        for child in value.values():
            yield from iter_dicts(child)
    elif isinstance(value, list):
        for child in value:
            yield from iter_dicts(child)


def get_pose_items(message):
    for item in iter_dicts(message):
        pos = item.get("position")
        if isinstance(pos, dict) and "z" in pos:
            yield item


def pose_name_matches(name, model_name):
    return name == model_name or name.endswith("::" + model_name)


def get_model_pose(message, model_name):
    for item in get_pose_items(message):
        name = str(item.get("name", ""))
        if not pose_name_matches(name, model_name):
            continue
        pos = item.get("position", {})
        orientation = item.get("orientation", {})
        try:
            x = float(pos.get("x", 0.0))
            y = float(pos.get("y", 0.0))
            z = float(pos["z"])
        except (KeyError, TypeError, ValueError):
            return None
        return x, y, z, orientation
    return None


def quaternion_components(orientation):
    try:
        return (
            float(orientation.get("w", 1.0)),
            float(orientation.get("x", 0.0)),
            float(orientation.get("y", 0.0)),
            float(orientation.get("z", 0.0)),
        )
    except (TypeError, ValueError):
        return 1.0, 0.0, 0.0, 0.0


def quaternion_to_euler_deg(orientation):
    w, x, y, z = quaternion_components(orientation)

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def quaternion_tilt_deg(orientation):
    w, x, y, z = quaternion_components(orientation)
    del w, z
    body_up_world_z = 1.0 - 2.0 * (x * x + y * y)
    body_up_world_z = max(-1.0, min(1.0, body_up_world_z))
    return math.degrees(math.acos(body_up_world_z))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default=DEFAULT_TOPIC,
                        help="Gazebo pose topic to subscribe to")
    parser.add_argument("--model", default="iris",
                        help="model name to extract from pose messages")
    parser.add_argument("--duration", type=float, default=180.0,
                        help="maximum wall-clock recording duration in seconds")
    parser.add_argument("--post-trigger-seconds", type=float, default=0.0,
                        help="stop this many seconds after drop trigger; 0 disables")
    parser.add_argument("--trigger-drop-delta", type=float, default=0.02,
                        help="height drop from initial z that marks release")
    parser.add_argument("--output", type=Path, default=Path("/tmp/drop_gazebo_truth.csv"),
                        help="CSV output path")
    parser.add_argument("--debug-names", action="store_true",
                        help="print pose names seen on the topic and exit")
    args = parser.parse_args()

    cmd = [
        "gz", "topic", "-e",
        "-t", args.topic,
        "--json-output",
        "--duration", f"{args.duration:.3f}",
    ]

    start_wall = time.monotonic()
    first_t = None
    first_z = None
    trigger_t = None
    prev_t = None
    prev_x = None
    prev_y = None
    prev_z = None
    rows = []
    seen_names = set()

    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            text=True, bufsize=1)
    assert proc.stdout is not None

    for line in proc.stdout:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            continue

        if args.debug_names:
            for item in get_pose_items(msg):
                name = str(item.get("name", ""))
                if name and name not in seen_names:
                    seen_names.add(name)
                    print(name, flush=True)
            if time.monotonic() - start_wall >= 2.0:
                proc.terminate()
                break
            continue

        pose = get_model_pose(msg, args.model)
        if pose is None:
            continue
        x, y, z, orientation = pose
        roll_deg, pitch_deg, yaw_deg = quaternion_to_euler_deg(orientation)
        tilt_deg = quaternion_tilt_deg(orientation)

        t = time.monotonic() - start_wall
        if first_t is None:
            first_t = t
            first_z = z

        if trigger_t is None and z < first_z - args.trigger_drop_delta:
            trigger_t = t
            print(f"trigger at t={trigger_t - first_t:.3f}s z={z:.3f}m", flush=True)

        rel_t = t - first_t
        rel_z = z - first_z
        trigger_rel_t = "" if trigger_t is None else t - trigger_t
        if prev_t is None or t <= prev_t:
            vx = 0.0
            vy = 0.0
            vz = 0.0
        else:
            dt = t - prev_t
            vx = (x - prev_x) / dt
            vy = (y - prev_y) / dt
            vz = (z - prev_z) / dt
        horizontal_speed = math.hypot(vx, vy)
        rows.append((rel_t, trigger_rel_t, x, y, z, rel_z, vx, vy,
                     horizontal_speed, vz, roll_deg, pitch_deg, yaw_deg, tilt_deg))
        prev_t = t
        prev_x = x
        prev_y = y
        prev_z = z

        if (args.post_trigger_seconds > 0.0 and trigger_t is not None and
                t - trigger_t >= args.post_trigger_seconds):
            proc.terminate()
            break

    _, stderr = proc.communicate(timeout=2)
    if proc.returncode not in (0, -15, None):
        print(stderr, file=sys.stderr)
        return proc.returncode

    if args.debug_names:
        return 0

    if not rows:
        print(f"no samples matched model {args.model!r} on {args.topic}", file=sys.stderr)
        return 1

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_s", "trigger_t_s", "x_m", "y_m", "z_m", "relative_z_m",
                         "vx_mps", "vy_mps", "horizontal_speed_mps", "vertical_speed_mps",
                         "roll_deg", "pitch_deg", "yaw_deg", "tilt_deg"])
        writer.writerows(rows)

    print(f"wrote {len(rows)} samples to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
