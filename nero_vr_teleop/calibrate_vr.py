#!/usr/bin/env python3
"""
Interactive VR-to-robot calibration for NeroVR teleop.

Usage:
    1. Launch robot driver (agx_arm_ctrl)
    2. Launch Quest 3 NeroVR app
    3. ros2 run nero_vr_teleop calibrate_vr

The script asks you to move the controller along Unity X+/Y+/Z+.
It computes R_align and saves it for use in teleop.
"""
import os
import socket
import time
import threading
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

from nero_vr_teleop.quest_parser import controller_to_homogeneous


class SimplePoseListener(Node):
    """Minimal ROS2 node that just caches the latest /feedback/tcp_pose."""
    def __init__(self, namespace: str = ""):
        super().__init__("calib_pose_listener")
        self._pose = None
        prefix = f"{namespace.rstrip('/')}/" if namespace else ""
        self.create_subscription(PoseStamped, f"{prefix}feedback/tcp_pose", self._cb, 10)

    def _cb(self, msg: PoseStamped):
        p = msg.pose.position
        q = msg.pose.orientation
        self._pose = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float64)

    def get_pose(self):
        return self._pose


def _drain_to_latest(sock: socket.socket, side: str, timeout: float = 0.2) -> np.ndarray:
    """Drain UDP and return the latest matching pose (not averaged)."""
    latest = None
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            data, _ = sock.recvfrom(1024)
            text = data.decode("utf-8", errors="replace")
            parsed = controller_to_homogeneous(text)
            if parsed and parsed[0] == side:
                latest = parsed[1]
        except BlockingIOError:
            pass
        time.sleep(0.001)
    return latest


def read_vr_pose(sock: socket.socket, side: str, prompt: str) -> np.ndarray:
    """Prompt user, then capture the latest VR pose at Enter-press time.

    A background thread continuously drains the UDP socket while the user
    reads the prompt and moves into position.  When Enter is pressed we
    grab the most recently received frame (sampled over a short 0.2 s
    window to reduce single-packet jitter).
    """
    # Background thread: keep socket drained so we don't get stale data
    stop_flag = {"stop": False}
    latest_holder = {"T": None}

    def _drain_loop():
        while not stop_flag["stop"]:
            T = _drain_to_latest(sock, side, timeout=0.05)
            if T is not None:
                latest_holder["T"] = T

    drain_thread = threading.Thread(target=_drain_loop, daemon=True)
    drain_thread.start()

    input(f"\n>>> {prompt} (then press Enter)")
    # Brief pause to let the drain thread fetch one more fresh packet
    time.sleep(0.15)
    stop_flag["stop"] = True
    drain_thread.join(timeout=0.5)

    T = latest_holder["T"]
    if T is None:
        raise RuntimeError("No VR data received. Is the Quest app running and sending data?")

    pos = T[:3, 3]
    print(f"    Captured: pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})")
    return T


def norm(v):
    n = np.linalg.norm(v)
    return v / n if n > 0.005 else None


def main():
    import argparse
    parser = argparse.ArgumentParser(description="VR-to-robot calibration for NeroVR teleop")
    parser.add_argument("--side", choices=["right", "left"], default="right",
                        help="Which controller side to calibrate")
    parser.add_argument("--namespace", default="",
                        help="Robot ROS namespace (e.g. 'right' or 'left')")
    args = parser.parse_args()

    SIDE = args.side
    HAND_PORT = 8087 if SIDE == "right" else 8110
    OUTPUT = os.path.expanduser(f"~/nero_vr_R_align_{SIDE}.npy")

    # UDP socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", HAND_PORT))
    sock.setblocking(False)

    # ROS2 spin in background thread
    rclpy.init()
    node = SimplePoseListener(namespace=args.namespace)
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print("\n" + "=" * 60)
    print(f" VR-to-Robot Calibration  (side={SIDE}, ns={args.namespace or '/'})")
    print("=" * 60)
    print(f"Waiting for {args.namespace + '/' if args.namespace else ''}feedback/tcp_pose...")
    timeout = time.time() + 10.0
    while node.get_pose() is None and time.time() < timeout:
        time.sleep(0.1)
    if node.get_pose() is None:
        print("ERROR: No /feedback/tcp_pose. Is the arm driver running?")
        rclpy.shutdown()
        return

    arm_pose = node.get_pose()
    print(f"Robot current TCP: pos={arm_pose[:3].round(4)}, quat={arm_pose[3:7].round(4)}")
    print("")
    print("Instructions:")
    print(f"  1. Hold the {SIDE.upper()} controller")
    print("  2. When prompted, move it ~10cm along the specified axis")
    print("  3. Try to keep the controller orientation constant during each step")
    print("")

    try:
        T0 = read_vr_pose(sock, SIDE, "Place controller at a comfortable CENTER position")
        TX = read_vr_pose(sock, SIDE, "Move controller along Unity X+ (to your RIGHT)")
        TY = read_vr_pose(sock, SIDE, "Move controller along Unity Y+ (UPWARD)")
        TZ = read_vr_pose(sock, SIDE, "Move controller along Unity Z+ (FORWARD, away from you)")
    except RuntimeError as e:
        print(f"ERROR: {e}")
        sock.close()
        rclpy.shutdown()
        return

    # Compute axis directions
    dX = norm(TX[:3, 3] - T0[:3, 3])
    dY = norm(TY[:3, 3] - T0[:3, 3])
    dZ = norm(TZ[:3, 3] - T0[:3, 3])

    if dX is None or dY is None or dZ is None:
        print("ERROR: Movement too small. Please move the controller more (~10cm).")
        rclpy.shutdown()
        return

    print("\n" + "-" * 60)
    print(" Measured Unity axis directions (in Unity frame):")
    print(f"   Unity X+ -> {dX.round(3)}")
    print(f"   Unity Y+ -> {dY.round(3)}")
    print(f"   Unity Z+ -> {dZ.round(3)}")

    # Orthonormalize via Gram-Schmidt
    eX = dX
    eY = dY - np.dot(dY, eX) * eX
    eY /= np.linalg.norm(eY)
    eZ = np.cross(eX, eY)
    if np.dot(eZ, dZ) < 0:
        eZ = -eZ

    print(f"\n Orthonormalized Unity basis:")
    print(f"   eX = {eX.round(3)}")
    print(f"   eY = {eY.round(3)}")
    print(f"   eZ = {eZ.round(3)}")

    # Build R_align
    # We assume the controller's home orientation roughly matches the robot's
    # current orientation (user aligned them physically).
    # R_align = R_arm @ R_vr0^T  maps Unity rotations to base rotations.
    R_vr0 = T0[:3, :3]
    R_arm = Rotation.from_quat(arm_pose[3:7]).as_matrix()
    R_align = R_arm @ R_vr0.T

    print(f"\n Estimated R_align (Unity -> robot base rotation):")
    print(R_align.round(3))

    # Save R_align
    np.save(OUTPUT, R_align)
    print(f"\n Saved R_align to: {OUTPUT}")

    # Also save rough vr_to_base 4x4 for compatibility
    T_align = np.eye(4)
    T_align[:3, :3] = R_align
    # Rough translation: align center positions
    T_align[:3, 3] = arm_pose[:3] - R_align @ T0[:3, 3]
    T_path = os.path.expanduser(f"~/nero_vr_vr_to_base_{SIDE}.npy")
    np.save(T_path, T_align)
    print(f" Saved rough vr_to_base to: {T_path}")

    # Display launch command
    print("\n" + "=" * 60)
    print(" Calibration complete!")
    print("=" * 60)
    print("\nNext: test with conservative scale")
    print(f"  ros2 launch nero_vr_teleop vr_teleop.launch.py pos_scale:=0.1")
    print("")
    print("If a direction is wrong (e.g. right goes up), you can manually")
    print("flip the corresponding column of R_align by editing the .npy file.")

    rclpy.shutdown()


if __name__ == "__main__":
    main()
