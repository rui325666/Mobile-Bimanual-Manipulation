"""Run in a separate terminal. Only the selected source imports its dependencies."""

import argparse
import math
import socket
import time

from .receiver import DEFAULT_PORT, LOOPBACK, packet


def synthetic(t, mobile=False):
    """Small periodic motions around the reset pose for a hardware-free input test."""
    wave = 0.5 - 0.5 * math.cos(math.pi * t)
    drive = math.sin(math.pi * t) if mobile else 0.0
    return {
        side: {"delta_m": [0.015 * wave, sign * 0.01 * wave, 0.02 * wave],
               "rotvec": [0.0, sign * 0.06 * wave, 0.0], "grip": 0.45 * wave}
        for side, sign in (("left", 1), ("right", -1))
    } | {"base": [0.03 * drive, 0.0, 0.0], "lift": 0.01 * drive}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--source", required=True, choices=["synthetic", "quest", "ros2"])
    cli.add_argument("--port", type=int, default=DEFAULT_PORT)
    cli.add_argument("--duration", type=float, default=0, help="Wall seconds, 0 until Ctrl+C")
    cli.add_argument("--mobile", action="store_true", help="Include synthetic base and lift velocities")
    cli.add_argument("--serial", help="Pick one already authorized Quest by ADB serial")
    cli.add_argument("--yaw-deg", type=float, default=0.0, help="Align hand tracking with world Z yaw")
    args = cli.parse_args()
    if args.mobile and args.source != "synthetic":
        cli.error("--mobile applies only to a synthetic test")
    if not 1 <= args.port <= 65535 or not math.isfinite(args.yaw_deg):
        cli.error("Invalid port or yaw")
    if args.duration < 0 or not math.isfinite(args.duration):
        cli.error("--duration must be finite and nonnegative")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        frames = 0

        def send(command):
            nonlocal frames
            sock.sendto(packet(command), (LOOPBACK, args.port))
            if command is not None:
                frames += 1
                if frames == 1:
                    print("First valid VR frame sent", flush=True)

        print(f"VR {args.source} → {LOOPBACK}:{args.port} (simulation only)", flush=True)
        start = time.monotonic()
        end = start + args.duration if args.duration else math.inf
        try:
            if args.source == "synthetic":
                while time.monotonic() < end:
                    send(synthetic(time.monotonic() - start, args.mobile))
                    time.sleep(1.0 / 60)
            elif args.source == "quest":
                from .quest import stream
                stream(send, end, args.yaw_deg, args.serial)
            else:
                from .ros2 import stream
                stream(send, end, args.yaw_deg)
        except KeyboardInterrupt:
            pass
        finally:
            send(None)
            print(f"Sent {frames} target frames and a stop packet", flush=True)


if __name__ == "__main__":
    main()
