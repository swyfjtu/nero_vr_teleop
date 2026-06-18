#!/usr/bin/env python3
"""
Standalone Quest 3 controller pose monitor.

Receives UDP pose streams directly from the Quest 3 Unity app
without ROS2 or robot arm connection.

Displays real-time 6DOF pose (position + Euler angles) for both hands
on a single dynamic line.

Usage:
    python3 vr_pose_monitor.py
    python3 vr_pose_monitor.py --ports 8087,8110
"""

import argparse
import select
import socket
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

DEFAULT_PORTS = {"right": 8087, "left": 8110}


def parse_controller_pose(raw_text: str):
    """Parse 'right:x,y,z,qx,qy,qz,qw' into (side, pos[3], quat[4])."""
    raw_text = raw_text.strip()
    if ":" not in raw_text:
        return None
    side, rest = raw_text.split(":", 1)
    side = side.strip().lower()
    if side not in ("right", "left"):
        return None
    parts = rest.split(",")
    if len(parts) < 7:
        return None
    try:
        nums = [float(p.strip()) for p in parts[:7]]
        pos = np.array(nums[0:3], dtype=np.float64)
        quat = np.array(nums[3:7], dtype=np.float64)
        return side, pos, quat
    except ValueError:
        return None


def quat_to_rpy(quat: np.ndarray) -> np.ndarray:
    """Convert [x,y,z,w] quaternion to roll-pitch-yaw in degrees."""
    return Rotation.from_quat(quat).as_euler("xyz", degrees=True)


def create_socket(port: int) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", port))
    sock.setblocking(False)
    return sock


def format_hand(label: str, pos, quat, ts: float) -> str:
    if pos is None:
        return f"{label}: ---"
    r, p, y = quat_to_rpy(quat)
    age = (time.time() - ts) * 1000.0
    return (
        f"{label}: "
        f"x={pos[0]:6.3f} y={pos[1]:6.3f} z={pos[2]:6.3f} | "
        f"R={r:6.1f} P={p:6.1f} Y={y:6.1f} | "
        f"{age:5.1f}ms"
    )


def main():
    parser = argparse.ArgumentParser(description="Quest 3 controller pose monitor")
    parser.add_argument(
        "--ports",
        type=str,
        default="8087,8110",
        help="Comma-separated UDP ports for right,left (default: 8087,8110)",
    )
    args = parser.parse_args()

    ports_str = args.ports.split(",")
    ports = {
        "right": int(ports_str[0].strip()),
        "left": int(ports_str[1].strip()) if len(ports_str) > 1 else 8110,
    }

    socks = {side: create_socket(port) for side, port in ports.items()}

    latest_pos = {"right": None, "left": None}
    latest_quat = {"right": None, "left": None}
    timestamps = {"right": 0.0, "left": 0.0}

    # Header (printed once, not overwritten)
    print(f"Quest 3 Pose Monitor | R={ports['right']} L={ports['left']} | Ctrl+C to exit")
    print()

    try:
        while True:
            readable, _, _ = select.select(list(socks.values()), [], [], 0.05)

            updated = False
            for sock in readable:
                try:
                    data, _ = sock.recvfrom(1024)
                    parsed = parse_controller_pose(data.decode("utf-8", errors="replace"))
                    if parsed is None:
                        continue
                    side, pos, quat = parsed
                    if side in latest_pos:
                        latest_pos[side] = pos
                        latest_quat[side] = quat
                        timestamps[side] = time.time()
                        updated = True
                except Exception:
                    pass

            if updated:
                right_line = format_hand("RIGHT", latest_pos["right"], latest_quat["right"], timestamps["right"])
                left_line = format_hand("LEFT", latest_pos["left"], latest_quat["left"], timestamps["left"])
                # Move cursor up 2 lines, clear, overwrite
                sys.stdout.write("\033[F\033[F")        # Up 2 lines
                sys.stdout.write(f"\033[2K\r{right_line}\n")
                sys.stdout.write(f"\033[2K\r{left_line}\n")
                sys.stdout.flush()

    except KeyboardInterrupt:
        print("\nExiting.")
    finally:
        for s in socks.values():
            s.close()


if __name__ == "__main__":
    main()
