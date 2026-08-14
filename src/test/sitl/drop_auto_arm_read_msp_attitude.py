#!/usr/bin/env python3
"""Read Betaflight SITL attitude over MSP."""

import argparse
import socket
import struct
import sys
import time
from pathlib import Path

THIS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS_DIR))

from sitl_harness import Msp  # noqa: E402


MSP_ATTITUDE = 108
MSP_RAW_IMU = 102


def read_attitude(msp):
    payload = msp.request(MSP_ATTITUDE)
    if len(payload) < 6:
        raise RuntimeError(f"MSP_ATTITUDE payload too short: {len(payload)}")
    roll_ddeg, pitch_ddeg, yaw_deg = struct.unpack_from("<hhH", payload)
    return roll_ddeg * 0.1, pitch_ddeg * 0.1, float(yaw_deg)


def read_raw_imu(msp):
    payload = msp.request(MSP_RAW_IMU)
    if len(payload) < 18:
        raise RuntimeError(f"MSP_RAW_IMU payload too short: {len(payload)}")
    return struct.unpack_from("<9h", payload)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5761)
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--rate-hz", type=float, default=5.0)
    parser.add_argument("--raw-imu", action="store_true",
                        help="also print MSP_RAW_IMU acc/gyro/mag values")
    args = parser.parse_args()

    delay = 1.0 / args.rate_hz
    with socket.create_connection((args.host, args.port), timeout=5.0) as sock:
        msp = Msp(sock)
        for index in range(args.samples):
            roll, pitch, yaw = read_attitude(msp)
            if args.raw_imu:
                imu = read_raw_imu(msp)
                print(f"{index},{roll:.2f},{pitch:.2f},{yaw:.2f},"
                      f"{imu[0]},{imu[1]},{imu[2]},"
                      f"{imu[3]},{imu[4]},{imu[5]},"
                      f"{imu[6]},{imu[7]},{imu[8]}",
                      flush=True)
            else:
                print(f"{index},{roll:.2f},{pitch:.2f},{yaw:.2f}", flush=True)
            if index + 1 < args.samples:
                time.sleep(delay)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
