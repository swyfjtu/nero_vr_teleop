#!/usr/bin/env python3
"""
Verify URDF model accuracy against firmware feedback.

Uses ikpy to load the URDF and compute FK from joint states,
then compares against /feedback/tcp_pose from the firmware.

This is the same verification method as verify_dh.py, but using
the URDF model instead of the DH table.

Usage:
    cd ~/agx_arm_ws
    source install/setup.bash
    python3 src/nero_vr_teleop/scripts/verify_urdf.py
"""
import os
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped


URDF_PATH = os.path.expanduser(
    "~/agx_arm_ws/src/agx_arm_ros/src/agx_arm_description/"
    "agx_arm_urdf/nero/urdf/nero_description.urdf"
)

JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]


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


class VerifyURDFNode(Node):
    def __init__(self):
        super().__init__("verify_urdf")

        # Load URDF via ikpy
        try:
            from ikpy.chain import Chain
            self.chain = Chain.from_urdf_file(URDF_PATH)
            self.get_logger().info(f"Loaded URDF: {URDF_PATH}")
            self.get_logger().info(f"URDF chain has {len(self.chain.links)} links")

            # Find joint indices in the chain
            self.joint_indices = []
            for name in JOINT_NAMES:
                for i, link in enumerate(self.chain.links):
                    if link.name == name:
                        self.joint_indices.append(i)
                        break
            if len(self.joint_indices) != 7:
                self.get_logger().error(
                    f"Expected 7 joints in URDF, found {len(self.joint_indices)}. "
                    f"Indices: {self.joint_indices}"
                )
                raise RuntimeError("URDF joint mismatch")
            self.get_logger().info(f"Joint indices in URDF chain: {self.joint_indices}")

        except Exception as e:
            self.get_logger().error(f"Failed to load URDF: {e}")
            raise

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

    def _q_to_full(self, q_joints):
        """Map 7 joint angles to full chain configuration."""
        q = np.zeros(len(self.chain.links))
        for idx, ji in enumerate(self.joint_indices):
            q[ji] = q_joints[idx]
        return q

    def _check(self):
        """Compare URDF FK against firmware feedback."""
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

        # URDF FK via ikpy
        q_full = self._q_to_full(q)
        T_urdf = self.chain.forward_kinematics(q_full)
        p_urdf = T_urdf[:3, 3]
        R_urdf = T_urdf[:3, :3]

        # Firmware feedback
        T_fw = pose_to_matrix(self._latest_pose)
        p_fw = T_fw[:3, 3]
        R_fw = T_fw[:3, :3]

        # Errors
        err_pos = np.linalg.norm(p_urdf - p_fw)
        err_rotvec = rotvec_error(R_fw, R_urdf)
        err_rot = np.linalg.norm(err_rotvec)

        self._errors_pos.append(err_pos)
        self._errors_rot.append(err_rot)
        self._count += 1

        # Print first few samples in detail
        if self._count <= 5:
            self.get_logger().info(
                f"Sample {self._count}:\n"
                f"  Joints (deg): {np.degrees(q).round(1)}\n"
                f"  URDF pos: {p_urdf.round(4)}\n"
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
            f"--- URDF Stats (n={len(pos_arr)}) ---\n"
            f"Position error:  mean={pos_arr.mean()*1000:.2f} mm,  "
            f"std={pos_arr.std()*1000:.2f} mm,  "
            f"max={pos_arr.max()*1000:.2f} mm\n"
            f"Rotation error:  mean={np.degrees(rot_arr.mean()):.3f} deg,  "
            f"std={np.degrees(rot_arr.std()):.3f} deg,  "
            f"max={np.degrees(rot_arr.max()):.3f} deg"
        )


def main():
    rclpy.init()
    node = VerifyURDFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
