#!/usr/bin/env python3
"""Send the RC-only release sequence for the Gazebo drop-auto-arm test.

Gazebo owns the FDM feed on UDP 9003. This script only sends RC packets on UDP
9004: AUX3 enables drop mode, Gazebo is unpaused, then AUX4 marks release.
"""

import argparse
import json
import os
import subprocess
import sys
import threading
import time

try:
    import gz.transport13 as gz_transport
    import gz.msgs10.empty_pb2 as gz_empty
except ImportError:
    gz_transport = None
    gz_empty = None

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, THIS_DIR)

import sitl_harness as h  # noqa: E402


UNPAUSE_CMD = [
    "gz", "service", "-s", "/world/betaloop_demo/control",
    "--reqtype", "gz.msgs.WorldControl",
    "--reptype", "gz.msgs.Boolean",
    "--timeout", "3000",
    "--req", "pause: false",
]


def detach_cmd(topic):
    return ["gz", "topic", "-t", topic, "-m", "gz.msgs.Empty", "-p", "unused: true"]


def remove_model_cmd(world, model_name):
    return [
        "gz", "service", "-s", f"/world/{world}/remove/blocking",
        "--reqtype", "gz.msgs.Entity",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000",
        "--req", f'name: "{model_name}" type: MODEL',
    ]


def remove_model(world, model_name):
    subprocess.run(remove_model_cmd(world, model_name), check=True)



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


def get_model_z(message, model_name):
    for item in get_pose_items(message):
        name = str(item.get("name", ""))
        if not pose_name_matches(name, model_name):
            continue
        pos = item.get("position", {})
        try:
            return float(pos["z"])
        except (KeyError, TypeError, ValueError):
            return None
    return None


class MotionWatcher:
    def __init__(self, topic, model_name, drop_delta_m, vz_threshold_mps, timeout_s):
        self.topic = topic
        self.model_name = model_name
        self.drop_delta_m = drop_delta_m
        self.vz_threshold_mps = vz_threshold_mps
        self.timeout_s = timeout_s
        self.ready = threading.Event()
        self.detected = threading.Event()
        self.done = threading.Event()
        self.proc = None
        self.stderr = ""
        self.detail = ""
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
        self.thread.join(timeout=2.0)

    def wait_ready(self, timeout_s):
        return self.ready.wait(timeout_s)

    def wait_detected(self):
        self.detected.wait(self.timeout_s)
        return self.detected.is_set()

    def _run(self):
        cmd = [
            "gz", "topic", "-e",
            "-t", self.topic,
            "--json-output",
            "--duration", f"{self.timeout_s:.3f}",
        ]

        start_wall = time.monotonic()
        first_t = None
        first_z = None
        prev_t = None
        prev_z = None

        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                     text=True, bufsize=1)
        assert self.proc.stdout is not None

        try:
            for line in self.proc.stdout:
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    continue

                z = get_model_z(msg, self.model_name)
                if z is None:
                    continue

                now = time.monotonic()
                if first_t is None:
                    first_t = now
                    first_z = z
                    prev_t = now
                    prev_z = z
                    self.ready.set()
                    continue

                dt = now - prev_t if prev_t is not None else 0.0
                vz = (z - prev_z) / dt if dt > 0.0 else 0.0
                drop = first_z - z

                if drop >= self.drop_delta_m or vz <= self.vz_threshold_mps:
                    self.detail = (
                        f"dt={now - first_t:.3f}s "
                        f"drop={drop:.4f}m vz={vz:.3f}m/s"
                    )
                    self.detected.set()
                    if self.proc.poll() is None:
                        self.proc.terminate()
                    break

                prev_t = now
                prev_z = z

                if now - start_wall >= self.timeout_s:
                    break
        finally:
            if self.proc.poll() is None:
                self.proc.terminate()
            try:
                _, stderr = self.proc.communicate(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                _, stderr = self.proc.communicate()
            self.stderr = stderr or ""
            self.done.set()


def wait_for_motion(topic, model_name, drop_delta_m, vz_threshold_mps, timeout_s):
    watcher = MotionWatcher(topic, model_name, drop_delta_m, vz_threshold_mps, timeout_s)
    watcher.start()
    if not watcher.wait_ready(min(1.0, timeout_s)):
        watcher.stop()
        if watcher.stderr:
            print(watcher.stderr, file=sys.stderr)
        return False
    detected = watcher.wait_detected()
    watcher.stop()
    if detected:
        print(f"motion detected: {watcher.detail}", flush=True)
        return True
    if watcher.stderr:
        print(watcher.stderr, file=sys.stderr)
    return False

def publish_detach(topic, count=10, interval=0.05):
    if gz_transport is not None and gz_empty is not None:
        node = gz_transport.Node()
        pub = node.advertise(topic, gz_empty.Empty)
        time.sleep(0.2)
        msg = gz_empty.Empty()
        for _ in range(count):
            pub.publish(msg)
            time.sleep(interval)
        return

    for _ in range(count):
        subprocess.run(detach_cmd(topic), check=True)
        time.sleep(interval)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stable-seconds", type=float, default=2.0,
                        help="RC settle time with AUX3/AUX4 low")
    parser.add_argument("--drop-mode-seconds", type=float, default=0.5,
                        help="delay after AUX3 high before release")
    parser.add_argument("--release-delay", type=float, default=0.1,
                        help="delay between Gazebo unpause and AUX4 high")
    parser.add_argument("--hold-seconds", type=float, default=5.0,
                        help="time to keep streaming RC after release")
    parser.add_argument("--no-unpause", action="store_true",
                        help="do not call Gazebo unpause before AUX4")
    parser.add_argument("--aux3", type=int, default=h.RC_HIGH,
                        help="AUX3 drop-mode PWM value")
    parser.add_argument("--aux4", type=int, default=h.RC_HIGH,
                        help="AUX4 release PWM value")
    parser.add_argument("--detach-topic", default="",
                        help="Gazebo DetachableJoint topic to publish when releasing")
    parser.add_argument("--detach-before-release", action="store_true",
                        help="detach the Gazebo clamp before raising AUX4 instead of after")
    parser.add_argument("--remove-model", default="",
                        help="Gazebo model to remove when releasing, such as release_support")
    parser.add_argument("--remove-before-release", action="store_true", default=True,
                        help="remove the Gazebo model before raising AUX4")
    parser.add_argument("--remove-after-release", dest="remove_before_release", action="store_false",
                        help="remove the Gazebo model after raising AUX4")
    parser.add_argument("--remove-before-unpause", action="store_true", default=True,
                        help="remove the Gazebo model while Gazebo is still paused")
    parser.add_argument("--remove-after-unpause", dest="remove_before_unpause", action="store_false",
                        help="remove the Gazebo model after unpausing, preserving the old timing")
    parser.add_argument("--world", default="betaloop_demo",
                        help="Gazebo world name for remove service")
    parser.add_argument("--aux4-on-motion", action="store_true",
                        help="raise AUX4 only after Gazebo pose shows the model moving")
    parser.add_argument("--motion-topic", default="",
                        help="Gazebo pose topic used by --aux4-on-motion")
    parser.add_argument("--motion-model", default="iris",
                        help="Gazebo model name watched by --aux4-on-motion")
    parser.add_argument("--motion-drop-delta", type=float, default=0.01,
                        help="downward z change in meters that triggers AUX4")
    parser.add_argument("--motion-vz-threshold", type=float, default=-0.05,
                        help="vertical velocity in m/s that triggers AUX4")
    parser.add_argument("--motion-timeout", type=float, default=1.0,
                        help="seconds to wait for motion before failing")
    args = parser.parse_args()
    if not args.motion_topic:
        args.motion_topic = f"/world/{args.world}/dynamic_pose/info"

    rc = h.RcFeed()
    try:
        rc.start()
        rc.set(4, h.RC_LOW)   # AUX1 ARM off
        rc.set(2, h.RC_LOW)   # throttle low
        rc.set(6, h.RC_LOW)   # AUX3 drop mode off
        rc.set(7, h.RC_LOW)   # AUX4 release off

        print(f"RC stable {args.stable_seconds:.1f}s: AUX3 low, AUX4 low", flush=True)
        time.sleep(args.stable_seconds)

        print("drop mode ON: AUX3 high", flush=True)
        rc.set(6, args.aux3)
        time.sleep(args.drop_mode_seconds)

        if args.remove_model and args.remove_before_release and args.remove_before_unpause:
            print(f"remove model before unpause: {args.remove_model}", flush=True)
            remove_model(args.world, args.remove_model)

        if not args.no_unpause:
            print("gazebo unpause", flush=True)
            subprocess.run(UNPAUSE_CMD, check=True)
            if not args.aux4_on_motion:
                time.sleep(args.release_delay)

        if args.detach_topic and args.detach_before_release:
            print(f"detach clamp before AUX4: {args.detach_topic}", flush=True)
            publish_detach(args.detach_topic)

        if args.remove_model and args.remove_before_release and not args.remove_before_unpause:
            print(f"remove model before AUX4: {args.remove_model}", flush=True)
            remove_model(args.world, args.remove_model)

        if args.aux4_on_motion:
            if args.remove_model and not args.remove_before_release:
                print(
                    "--aux4-on-motion requires the model to be removed before AUX4",
                    file=sys.stderr,
                )
                return 1

            print(
                "arming Gazebo motion watcher before release: "
                f"model={args.motion_model} topic={args.motion_topic}",
                flush=True,
            )
            watcher = MotionWatcher(
                args.motion_topic,
                args.motion_model,
                args.motion_drop_delta,
                args.motion_vz_threshold,
                args.motion_timeout,
            )
            watcher.start()
            if not watcher.wait_ready(min(1.0, args.motion_timeout)):
                watcher.stop()
                if watcher.stderr:
                    print(watcher.stderr, file=sys.stderr)
                print("Gazebo motion watcher did not receive an initial pose", file=sys.stderr)
                return 1

            detach_thread = None
            if args.detach_topic and not args.detach_before_release:
                print(f"detach clamp while watcher is active: {args.detach_topic}", flush=True)
                detach_thread = threading.Thread(
                    target=publish_detach,
                    args=(args.detach_topic,),
                    daemon=True,
                )
                detach_thread.start()
                args.detach_topic = ""

            if not watcher.wait_detected():
                watcher.stop()
                if detach_thread is not None:
                    detach_thread.join(timeout=2.0)
                if watcher.stderr:
                    print(watcher.stderr, file=sys.stderr)
                print("no Gazebo motion detected; AUX4 not raised", file=sys.stderr)
                return 1

            print(f"motion detected: {watcher.detail}", flush=True)
            watcher.stop()

        print("release ON: AUX4 high", flush=True)
        rc.set(7, args.aux4)

        if args.detach_topic and not args.detach_before_release:
            print(f"detach clamp after AUX4: {args.detach_topic}", flush=True)
            publish_detach(args.detach_topic)
        if args.remove_model and not args.remove_before_release:
            print(f"remove model after AUX4: {args.remove_model}", flush=True)
            remove_model(args.world, args.remove_model)
        time.sleep(args.hold_seconds)

        print("done", flush=True)
    finally:
        rc.shutdown()


if __name__ == "__main__":
    main()
