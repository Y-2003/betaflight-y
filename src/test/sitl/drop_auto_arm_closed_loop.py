#!/usr/bin/env python3
"""Closed-loop vertical drop-auto-arm SITL feeder.

Prerequisites:
  - betaflight SITL is already running

The script sends RC and FDM packets, listens to SITL motor outputs, and records
ground-truth vertical motion. It is intentionally vertical-only: the goal is to
make the Z sensor inputs self-consistent while letting the FC's own motor output
affect the simulated drop recovery.
"""

import argparse
import csv
import math
import os
import socket
import struct
import sys
import threading
import time

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, THIS_DIR)

import sitl_harness as h  # noqa: E402


class VerticalDropModel:
    def __init__(self, height_m, aircraft_mass_kg, rotor_count,
                 max_rotor_speed_rad_s, thrust_coefficient, motor_tau_s,
                 linear_drag, quadratic_drag, ground_alt_m):
        if aircraft_mass_kg <= 0.0 or rotor_count <= 0:
            raise ValueError("aircraft mass and rotor count must be positive")
        if max_rotor_speed_rad_s <= 0.0 or thrust_coefficient <= 0.0:
            raise ValueError("rotor speed and thrust coefficient must be positive")

        self.initial_height_m = height_m
        self.height_m = height_m
        self.velocity_up_mps = 0.0
        self.accel_up_mps2 = 0.0
        self.specific_force_up_mps2 = h.GRAVITY
        self.aircraft_mass_kg = aircraft_mass_kg
        self.rotor_count = rotor_count
        self.max_rotor_speed_rad_s = max_rotor_speed_rad_s
        self.thrust_coefficient = thrust_coefficient
        self.hover_motor = math.sqrt(
            aircraft_mass_kg * h.GRAVITY /
            (rotor_count * thrust_coefficient)
        ) / max_rotor_speed_rad_s
        self.max_twr = (
            rotor_count * thrust_coefficient * max_rotor_speed_rad_s ** 2 /
            (aircraft_mass_kg * h.GRAVITY)
        )
        self.motor_tau_s = motor_tau_s
        self.linear_drag = linear_drag
        self.quadratic_drag = quadratic_drag
        self.effective_motors = [0.0] * rotor_count
        self.effective_motor = 0.0
        self.thrust_specific_up_mps2 = 0.0
        self.drag_specific_up_mps2 = 0.0
        self.ground_alt_m = ground_alt_m
        self.released = False

    def reset_supported(self):
        self.height_m = self.initial_height_m
        self.velocity_up_mps = 0.0
        self.accel_up_mps2 = 0.0
        self.specific_force_up_mps2 = h.GRAVITY
        self.effective_motors = [0.0] * self.rotor_count
        self.effective_motor = 0.0
        self.thrust_specific_up_mps2 = 0.0
        self.drag_specific_up_mps2 = 0.0

    def step(self, dt, released, motors):
        dt = max(0.0, min(dt, 0.05))
        self.released = released

        motor_commands = [
            max(0.0, min(float(motor), 1.0))
            for motor in motors[:self.rotor_count]
        ]
        motor_commands.extend([0.0] * (self.rotor_count - len(motor_commands)))
        mean_motor = sum(motor_commands) / self.rotor_count

        if not released:
            self.reset_supported()
            return

        if self.height_m <= 0.0 and self.velocity_up_mps <= 0.0 and mean_motor < self.hover_motor * 0.8:
            self.height_m = 0.0
            self.velocity_up_mps = 0.0
            self.accel_up_mps2 = 0.0
            self.specific_force_up_mps2 = h.GRAVITY
            self.effective_motors = [0.0] * self.rotor_count
            self.effective_motor = 0.0
            self.thrust_specific_up_mps2 = 0.0
            self.drag_specific_up_mps2 = 0.0
            return

        if self.motor_tau_s > 0.0:
            alpha = 1.0 - math.exp(-dt / self.motor_tau_s)
        else:
            alpha = 1.0
        for index, motor_command in enumerate(motor_commands):
            self.effective_motors[index] += (
                motor_command - self.effective_motors[index]
            ) * alpha
        self.effective_motor = sum(self.effective_motors) / self.rotor_count

        rotor_speed_scale = self.max_rotor_speed_rad_s
        total_thrust_n = self.thrust_coefficient * rotor_speed_scale ** 2 * sum(
            motor * motor for motor in self.effective_motors
        )
        self.thrust_specific_up_mps2 = total_thrust_n / self.aircraft_mass_kg
        self.drag_specific_up_mps2 = (
            -self.linear_drag * self.velocity_up_mps
            - self.quadratic_drag * self.velocity_up_mps * abs(self.velocity_up_mps)
        )
        self.specific_force_up_mps2 = (
            self.thrust_specific_up_mps2 + self.drag_specific_up_mps2
        )
        self.accel_up_mps2 = self.specific_force_up_mps2 - h.GRAVITY
        self.velocity_up_mps += self.accel_up_mps2 * dt
        self.height_m += self.velocity_up_mps * dt

        if self.height_m <= 0.0:
            self.height_m = 0.0
            if self.velocity_up_mps < 0.0:
                self.velocity_up_mps = 0.0
            self.accel_up_mps2 = 0.0
            self.specific_force_up_mps2 = h.GRAVITY
            self.drag_specific_up_mps2 = 0.0

    def altitude_m(self):
        return self.ground_alt_m + self.height_m

    def pressure_pa(self):
        return 101325.0 * (1.0 - 2.25577e-5 * self.altitude_m()) ** 5.25588


class ClosedLoopFdm(threading.Thread):
    def __init__(self, motors, rc, args):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.motors = motors
        self.rc = rc
        self.model = VerticalDropModel(
            args.height,
            args.aircraft_mass_kg,
            args.rotor_count,
            args.max_rotor_speed_rad_s,
            args.thrust_coefficient,
            args.motor_tau,
            args.linear_drag,
            args.quadratic_drag,
            h.HOME_ALT_M,
        )
        self.running = True
        self.t0 = time.monotonic()
        self.last = self.t0
        self.csv_path = args.csv
        self.csv_file = None
        self.csv_writer = None
        self.decim = 0
        self.fixed_pitch_rad = math.radians(args.fixed_pitch_deg)

    def start_csv(self):
        if not self.csv_path:
            return
        self.csv_file = open(self.csv_path, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "t_s",
            "released",
            "height_m",
            "altitude_m",
            "velocity_up_mps",
            "velocity_down_mps",
            "accel_up_mps2",
            "specific_force_up_mps2",
            "thrust_specific_up_mps2",
            "drag_specific_up_mps2",
            "mean_motor",
            "effective_motor",
            "m0",
            "m1",
            "m2",
            "m3",
        ])
        self.csv_file.flush()

    def write_csv(self, t_s, released, motors, mean_motor):
        if self.csv_writer is None:
            return
        self.decim += 1
        if self.decim < 2:
            return
        self.decim = 0
        self.csv_writer.writerow([
            f"{t_s:.6f}",
            1 if released else 0,
            f"{self.model.height_m:.6f}",
            f"{self.model.altitude_m():.6f}",
            f"{self.model.velocity_up_mps:.6f}",
            f"{-self.model.velocity_up_mps:.6f}",
            f"{self.model.accel_up_mps2:.6f}",
            f"{self.model.specific_force_up_mps2:.6f}",
            f"{self.model.thrust_specific_up_mps2:.6f}",
            f"{self.model.drag_specific_up_mps2:.6f}",
            f"{mean_motor:.6f}",
            f"{self.model.effective_motor:.6f}",
            *(f"{m:.6f}" for m in motors),
        ])
        self.csv_file.flush()

    def send_fdm(self, t_s):
        # Packet accel fields are negated by the Gazebo bridge before the
        # virtual accelerometer sees them. Rotate the world-up specific force
        # into the fixed-pitch body frame for the failed-level-recovery test.
        packet_acc_x = -self.model.specific_force_up_mps2 * math.sin(self.fixed_pitch_rad)
        packet_acc_z = -self.model.specific_force_up_mps2 * math.cos(self.fixed_pitch_rad)
        orientation_w = math.cos(self.fixed_pitch_rad * 0.5)
        orientation_y = -math.sin(self.fixed_pitch_rad * 0.5)
        pkt = struct.pack(
            "<18d",
            t_s,
            0.0, 0.0, 0.0,
            packet_acc_x, 0.0, packet_acc_z,
            orientation_w, 0.0, orientation_y, 0.0,
            0.0, 0.0, self.model.velocity_up_mps,
            h.HOME_LON,
            h.HOME_LAT,
            self.model.altitude_m(),
            self.model.pressure_pa(),
        )
        self.sock.sendto(pkt, ("127.0.0.1", h.FDM_PORT))

    def run(self):
        self.start_csv()
        while self.running:
            now = time.monotonic()
            dt = now - self.last
            self.last = now
            motors = list(self.motors.motors)
            mean_motor = sum(motors) / len(motors) if motors else 0.0
            released = self.rc.channels[7] > h.RC_MID
            self.model.step(dt, released, motors)
            t_s = now - self.t0
            self.send_fdm(t_s)
            self.write_csv(t_s, released, motors, mean_motor)
            time.sleep(0.02)

    def shutdown(self):
        self.running = False
        if self.is_alive():
            self.join(timeout=1.0)
        if self.csv_file is not None:
            self.csv_file.close()
        self.sock.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stable-seconds", type=float, default=9.0,
                        help="supported 1g feed duration before drop mode")
    parser.add_argument("--drop-mode-seconds", type=float, default=0.5,
                        help="delay after AUX3 high before release")
    parser.add_argument("--hold-seconds", type=float, default=5.0,
                        help="closed-loop time to run after AUX4 release")
    parser.add_argument("--height", type=float, default=3.0,
                        help="release height above home altitude, metres")
    parser.add_argument("--aircraft-mass-kg", type=float, default=0.690,
                        help="aircraft mass used by the vertical model, kg")
    parser.add_argument("--rotor-count", type=int, default=4,
                        help="number of powered rotors")
    parser.add_argument("--max-rotor-speed-rad-s", type=float, default=1500.0,
                        help="rotor angular speed at full motor output, rad/s")
    parser.add_argument("--thrust-coefficient", type=float, default=7.6e-6,
                        help="per-rotor thrust coefficient in F=k*omega^2")
    parser.add_argument("--motor-tau", type=float, default=0.12,
                        help="first-order motor/thrust response time constant, seconds")
    parser.add_argument("--linear-drag", type=float, default=0.12,
                        help="linear vertical drag coefficient, 1/s")
    parser.add_argument("--quadratic-drag", type=float, default=0.04,
                        help="quadratic vertical drag coefficient, 1/m")
    parser.add_argument("--fixed-pitch-deg", type=float, default=0.0,
                        help="fixed pitch attitude used to inject a failed-level-recovery condition")
    parser.add_argument("--csv", default="/tmp/drop_auto_arm_closed_loop_truth.csv",
                        help="ground-truth CSV output path")
    parser.add_argument("--aux3", type=int, default=h.RC_HIGH,
                        help="AUX3 drop-mode PWM value")
    parser.add_argument("--aux4", type=int, default=h.RC_HIGH,
                        help="AUX4 release PWM value")
    args = parser.parse_args()

    rc = h.RcFeed()
    motors = h.MotorFeed()
    fdm = ClosedLoopFdm(motors, rc, args)

    try:
        motors.start()
        rc.start()
        fdm.start()

        rc.set(4, h.RC_LOW)   # AUX1 ARM off; autonomous mode owns arming
        rc.set(2, h.RC_LOW)   # throttle low
        rc.set(6, h.RC_LOW)   # AUX3 drop mode off
        rc.set(7, h.RC_LOW)   # AUX4 release off

        print(
            f"supported feed {args.stable_seconds:.1f}s at {args.height:.2f}m "
            f"with fixed pitch {args.fixed_pitch_deg:.1f}deg",
            flush=True,
        )
        print(
            f"plant calibration: hover motor {fdm.model.hover_motor:.4f}, "
            f"maximum TWR {fdm.model.max_twr:.2f}",
            flush=True,
        )
        time.sleep(args.stable_seconds)

        print("drop mode ON: AUX3 high", flush=True)
        rc.set(6, args.aux3)
        time.sleep(args.drop_mode_seconds)

        print("release ON: AUX4 high", flush=True)
        rc.set(7, args.aux4)
        time.sleep(args.hold_seconds)

        print(f"done: truth CSV {args.csv}", flush=True)
    finally:
        fdm.shutdown()
        rc.shutdown()
        motors.shutdown()

if __name__ == "__main__":
    main()
