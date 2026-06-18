#!/usr/bin/env python3
"""
Verify Nero DH parameters against firmware feedback.

Subscribes to /feedback/joint_states and /feedback/tcp_pose,
computes FK from the vendor-provided DH table, and compares
against the firmware's own TCP pose computation.

Usage:
    cd ~/agx_arm_ws
    source install/setup.bash
    python3 src/nero_vr_teleop/scripts/verify_dh.py
"""
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped


# ============================================================================
# DH Parameters (Modified DH / Craig Convention)
# ============================================================================
# From vendor-provided table:
#   T_i^{i-1} = Rot_x(alpha_{i-1}) * Trans_x(a_{i-1}) * Rot_z(theta_i) * Trans_z(d_i)
#   where theta_i = q_i + theta_offset
#
# joint | a_{i-1} | alpha_{i-1} (deg) | d_i     | theta_offset (deg)
# ------|---------|-------------------|---------|------------------
# j1    | 0       | 0                 | 0.138   | 0
# j2    | 0       | 90                | 0       | 180
# j3    | 0       | 90                | 0.31    | 180
# j4    | 0       | 90                | 0       | 180
# j5    | 0       | 90                | 0.27001 | 90
# j6    | 0       | 90                | 0       | 90
# j7    | 0       | 90                | 0.0235  | 0

DH_TABLE = [
    # (a_{i-1}, alpha_{i-1}, d_i, theta_offset)
    (0.0,      0.0,         0.138,   0.0),
    (0.0,      np.pi/2,     0.0,     np.pi),
    (0.0,      np.pi/2,     0.31,    np.pi),
    (0.0,      np.pi/2,     0.0,     np.pi),
    (0.0,      np.pi/2,     0.27001, np.pi/2),
    (0.0,      np.pi/2,     0.0,     np.pi/2),
    (0.0,      np.pi/2,     0.0235,  0.0),
]

JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]


def dh_transform(a, alpha, d, theta):
    """
    Modified DH (Craig) transform matrix.
    T = Rot_x(alpha) * Trans_x(a) * Rot_z(theta) * Trans_z(d)
    """
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    return np.array([
        [ct,     -st,      0,     a],
        [st*ca,   ct*ca,  -sa,   -sa*d],
        [st*sa,   ct*sa,   ca,    ca*d],
        [0,       0,       0,     1],
    ], dtype=np.float64)


def forward_kinematics(q_joints):
    """
    Compute forward kinematics from 7 joint angles (radians).
    Returns 4x4 homogeneous matrix of TCP in base frame.
    """
    T = np.eye(4)
    for i, (a, alpha, d, theta_offset) in enumerate(DH_TABLE):
        theta = q_joints[i] + theta_offset
        T_i = dh_transform(a, alpha, d, theta)
        T = T @ T_i
    return T


def pose_to_matrix(msg):
    """Convert PoseStamped to 4x4 homogeneous matrix."""
    p = msg.pose.position
    q = msg.pose.orientation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def rotvec_error(R_target, R_current):
    """Rotation error as rotation vector (axis-angle)."""
    R_err = R_target @ R_current.T
    return Rotation.from_matrix(R_err).as_rotvec()


class VerifyDHNode(Node):
    def __init__(self):
        super().__init__("verify_dh")

        self._latest_joints = None
        self._latest_pose = None
        self._joint_names = None
        self._count = 0
        self._errors_pos = []
        self._errors_rot = []

        self.create_subscription(
            JointState, "/feedback/joint_states", 
            self._joints_cb, 10
        )
        self.create_subscription(
            PoseStamped, "/feedback/tcp_pose", 
            self._pose_cb, 10
        )

        self.get_logger().info("Waiting for /feedback/joint_states and /feedback/tcp_pose...")
        self.create_timer(1.0, self._print_stats)

    def _joints_cb(self, msg: JointState):
        """Cache latest joint states."""
        if len(msg.position) < 7:
            return
        self._latest_joints = msg
        self._joint_names = msg.name
        self._check()

    def _pose_cb(self, msg: PoseStamped):
        """Cache latest TCP pose from firmware."""
        self._latest_pose = msg

    def _check(self):
        """Compare DH FK against firmware feedback."""
        if self._latest_joints is None or self._latest_pose is None:
            return

        # Build joint angle array in correct order
        q = np.zeros(7)
        name_to_pos = dict(zip(self._latest_joints.name, self._latest_joints.position))
        for i, name in enumerate(JOINT_NAMES):
            if name not in name_to_pos:
                self.get_logger().warn(f"Joint {name} not found in feedback. Names: {self._latest_joints.name}")
                return
            q[i] = name_to_pos[name]

        # DH FK
        T_dh = forward_kinematics(q)
        p_dh = T_dh[:3, 3]
        R_dh = T_dh[:3, :3]

        # Firmware feedback
        T_fw = pose_to_matrix(self._latest_pose)
        p_fw = T_fw[:3, 3]
        R_fw = T_fw[:3, :3]

        # Errors
        err_pos = np.linalg.norm(p_dh - p_fw)
        err_rotvec = rotvec_error(R_fw, R_dh)
        err_rot = np.linalg.norm(err_rotvec)

        self._errors_pos.append(err_pos)
        self._errors_rot.append(err_rot)
        self._count += 1

        # Print first few samples in detail
        if self._count <= 5:
            self.get_logger().info(
                f"Sample {self._count}:\n"
                f"  Joints (deg): {np.degrees(q).round(1)}\n"
                f"  DH   pos: {p_dh.round(4)}\n"
                f"  FW   pos: {p_fw.round(4)}\n"
                f"  Pos err:  {err_pos*1000:.2f} mm\n"
                f"  Rot err:  {np.degrees(err_rot):.3f} deg"
            )

    def _print_stats(self):
        if not self._errors_pos:
            return
        pos_arr = np.array(self._errors_pos)
        rot_arr = np.array(self._errors_rot)
        self.get_logger().info(
            f"--- Stats (n={len(pos_arr)}) ---\n"
            f"Position error:  mean={pos_arr.mean()*1000:.2f} mm,  "
            f"std={pos_arr.std()*1000:.2f} mm,  "
            f"max={pos_arr.max()*1000:.2f} mm\n"
            f"Rotation error:  mean={np.degrees(rot_arr.mean()):.3f} deg,  "
            f"std={np.degrees(rot_arr.std()):.3f} deg,  "
            f"max={np.degrees(rot_arr.max()):.3f} deg"
        )


def main():
    rclpy.init()
    node = VerifyDHNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
