#!/usr/bin/env python3
"""Drive Betaflight SITL through the drop-auto-arm release sequence.

Prerequisites:
  - betaflight_SITL.elf is already running
  - optional: Betaflight Web App is connected through ws://127.0.0.1:6761

The script sends:
  - RC packets to UDP 9004
  - FDM packets to UDP 9003

Default sequence:
  1. Stable 1g feed for 7 seconds with AUX3/AUX4 low
  2. AUX3 high for drop mode
  3. AUX4 high and 0g FDM for freefall/release
"""

import argparse
import os
import socket
import struct
import sys
import time

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, THIS_DIR)

import sitl_harness as h  # noqa: E402


class SimpleFdm:
    def __init__(self, height_m):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.t0 = time.monotonic()
        self.last_update = self.t0
        self.freefall = False
        self.initial_height_m = height_m
        self.height_m = height_m
        self.velocity_up_mps = 0.0

    def update_kinematics(self):
        now_wall = time.monotonic()
        dt = max(0.0, min(now_wall - self.last_update, 0.1))
        self.last_update = now_wall

        if not self.freefall:
            self.height_m = self.initial_height_m
            self.velocity_up_mps = 0.0
            return

        self.velocity_up_mps -= h.GRAVITY * dt
        self.height_m += self.velocity_up_mps * dt
        if self.height_m <= 0.0:
            self.height_m = 0.0
            self.velocity_up_mps = 0.0

    def send_once(self):
        self.update_kinematics()
        now = time.monotonic() - self.t0
        if self.freefall and self.height_m > 0.0:
            ax = ay = az = 0.0
        else:
            ax = ay = 0.0
            az = -9.80665

        altitude_m = h.HOME_ALT_M + self.height_m
        pressure_pa = 101325.0 * (1.0 - 2.25577e-5 * altitude_m) ** 5.25588

        pkt = struct.pack(
            "<18d",
            now,
            0.0, 0.0, 0.0,                         # gyro rpy
            ax, ay, az,                              # accel packet
            1.0, 0.0, 0.0, 0.0,                      # quaternion
            0.0, 0.0, self.velocity_up_mps,           # ENU velocity
            h.HOME_LON,
            h.HOME_LAT,
            altitude_m,
            pressure_pa,
        )
        self.sock.sendto(pkt, ("127.0.0.1", h.FDM_PORT))

    def pump(self, seconds, freefall=None):
        if freefall is not None:
            self.freefall = freefall
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send_once()
            time.sleep(0.02)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stable-seconds", type=float, default=7.0,
                        help="stable 1g feed duration before drop mode")
    parser.add_argument("--drop-mode-seconds", type=float, default=0.5,
                        help="delay after AUX3 high before release")
    parser.add_argument("--freefall-seconds", type=float, default=2.0,
                        help="0g freefall feed duration after AUX4 high")
    parser.add_argument("--height", type=float, default=2.0,
                        help="simulated release altitude above home, metres")
    parser.add_argument("--aux3", type=int, default=h.RC_HIGH,
                        help="AUX3 drop-mode PWM value")
    parser.add_argument("--aux4", type=int, default=h.RC_HIGH,
                        help="AUX4 release PWM value")
    args = parser.parse_args()

    rc = h.RcFeed()
    fdm = SimpleFdm(args.height)

    try:
        rc.start()

        # AETR + AUX mapping used by SITL RC packet:
        # index 2 = throttle, 4 = AUX1, 6 = AUX3, 7 = AUX4.
        rc.set(4, h.RC_LOW)   # AUX1 ARM off
        rc.set(2, h.RC_LOW)   # throttle low
        rc.set(6, h.RC_LOW)   # AUX3 drop mode off
        rc.set(7, h.RC_LOW)   # AUX4 release off

        print(f"stable feed {args.stable_seconds:.1f}s at {args.height:.2f}m...")
        fdm.pump(args.stable_seconds, freefall=False)

        print("drop mode ON: AUX3 high")
        rc.set(6, args.aux3)
        fdm.pump(args.drop_mode_seconds, freefall=False)

        print("release ON: AUX4 high + freefall")
        rc.set(7, args.aux4)
        fdm.pump(args.freefall_seconds, freefall=True)

        print("done")
    finally:
        rc.shutdown()


if __name__ == "__main__":
    main()
