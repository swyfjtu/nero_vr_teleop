"""
Calibration helper for Nero VR teleop.

Usage (without Quest 3):
    1. Launch robot: ros2 launch agx_arm_ctrl start_single_agx_arm_moveit.launch.py ...
    2. Run: ros2 run nero_vr_teleop calibrate --ros-args -p output_path:=~/calibration.npy

This records the current robot TCP pose and prints a suggested vr_to_base matrix.
The actual Quest-to-base alignment must be done manually when the Quest is available.
"""

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import time
import os


class CalibrationNode(Node):
    def __init__(self):
        super().__init__("nero_calibration_helper")
        self.declare_parameter("output_path", "~/nero_vr_calibration.npy")
        self.declare_parameter("wait_for_pose", True)
        self.declare_parameter("quest_y_up_to_nero_z_up", True)

        self._current_pose = None
        self._sub = self.create_subscription(
            PoseStamped, "/feedback/tcp_pose", 
            self._cb, 10
        )

        if self.get_parameter("wait_for_pose").value:
            self.get_logger().info("Waiting for /feedback/tcp_pose...")
            timeout = 10.0
            start = time.time()
            while self._current_pose is None and time.time() - start < timeout:
                rclpy.spin_once(self, timeout_sec=0.1)
            if self._current_pose is None:
                raise RuntimeError("Timeout: no /feedback/tcp_pose received")

        self._compute_and_save()

    def _cb(self, msg: PoseStamped):
        self._current_pose = msg

    def _compute_and_save(self):
        if self._current_pose is None:
            self.get_logger().error(
                "No pose available. Set wait_for_pose:=true or ensure /feedback/tcp_pose is publishing."
            )
            return
        p = self._current_pose.pose.position
        q = self._current_pose.pose.orientation
        nero_pos = np.array([p.x, p.y, p.z])
        nero_quat = np.array([q.x, q.y, q.z, q.w])

        T_nero = np.eye(4)
        T_nero[:3, :3] = Rotation.from_quat(nero_quat).as_matrix()
        T_nero[:3, 3] = nero_pos

        self.get_logger().info("Current Nero TCP pose:")
        self.get_logger().info(f"  Position:  [{p.x:.4f}, {p.y:.4f}, {p.z:.4f}]")
        self.get_logger().info(f"  Quaternion: [{q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f}]")

        # Suggested vr_to_base for common configurations
        if self.get_parameter("quest_y_up_to_nero_z_up").value:
            # Quest: Y-up (X=right, Y=up, Z=back)
            # Nero:  Z-up (need to inspect URDF for X/Y direction)
            # From URDF: joint1 axis is +Z, link2 extends in -Y direction initially
            # This is a GUESS - you must verify by manual alignment
            R_guess = np.array([
                [0,  0, -1],   # Nero X = -Quest Z (forward)
                [-1, 0,  0],   # Nero Y = -Quest X (left)
                [0,  1,  0],   # Nero Z =  Quest Y (up)
            ])
            T_guess = np.eye(4)
            T_guess[:3, :3] = R_guess
            # Translation will be calibrated manually
            T_guess[:3, 3] = nero_pos  # Start with TCP at current position as reference
        else:
            T_guess = np.eye(4)

        self.get_logger().info("Suggested vr_to_base transformation (GUESS - verify manually!):")
        self.get_logger().info(str(T_guess))

        out_path = os.path.expanduser(
            self.get_parameter("output_path").value
        )
        np.save(out_path, T_guess)
        self.get_logger().info(f"Saved to: {out_path}")

        # Also print a launch file snippet
        self.get_logger().info("\nLaunch file snippet:")
        self.get_logger().info(
            "ros2 launch nero_vr_teleop vr_teleop.launch.py "
            f"pos_scale:=0.5 "
            f"quest_ip:=<your_quest_ip>"
        )


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationNode()
    node.destroy_node()
    rclpy.shutdown()
