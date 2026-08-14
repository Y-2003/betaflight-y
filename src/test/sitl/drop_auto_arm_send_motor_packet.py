#!/usr/bin/env python3
import argparse
import socket
import struct
import time

parser = argparse.ArgumentParser(description='Send raw Betaflight SITL motor packet to Gazebo plugin')
parser.add_argument('--host', default='127.0.0.1')
parser.add_argument('--port', type=int, default=9002)
parser.add_argument('--motors', nargs=4, type=float, required=True, metavar=('M0','M1','M2','M3'))
parser.add_argument('--rate-hz', type=float, default=200.0)
parser.add_argument('--duration', type=float, default=2.0)
args = parser.parse_args()

period = 1.0 / args.rate_hz
packet = struct.pack('4f', *args.motors)
addr = (args.host, args.port)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
end = time.monotonic() + args.duration
count = 0
next_t = time.monotonic()
while time.monotonic() < end:
    sock.sendto(packet, addr)
    count += 1
    next_t += period
    delay = next_t - time.monotonic()
    if delay > 0:
        time.sleep(delay)
print(f'sent {count} packets to {args.host}:{args.port} motors={args.motors}')
