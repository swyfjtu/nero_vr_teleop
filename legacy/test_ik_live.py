#!/usr/bin/env python3
"""
Live IK test: read current joint states, compute FK, then test IK.

Usage:
    cd ~/agx_arm_ws
    source install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 src/nero_vr_teleop/scripts/test_ik_live.py
"""
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped

import sys
import os
sys.path.insert(0, os.path.expanduser("~/agx_arm_ws/src/nero_vr_teleop"))
from nero_vr_teleop.nero_ik import forward_kinematics, inverse_kinematics, JOINT_NAMES


class TestIKNode(Node):
    def __init__(self):
        super().__init__("test_ik_live")
        self._js = None
        self._pose = None
        self.create_subscription(JointState, "/feedback/joint_states", self._js_cb, 10)
        self.create_subscription(PoseStamped, "/feedback/tcp_pose", self._pose_cb, 10)
        self.create_timer(2.0, self._test)

    def _js_cb(self, msg):
        self._js = msg

    def _pose_cb(self, msg):
        self._pose = msg

    def _test(self):
        if self._js is None or self._pose is None:
            self.get_logger().info("Waiting for data...")
            return

        # Build q from joint states
        q = np.zeros(7)
        name_to_pos = dict(zip(self._js.name, self._js.position))
        for i, name in enumerate(JOINT_NAMES):
            q[i] = name_to_pos.get(name, 0.0)

        # FK
        T = forward_kinematics(q)
        p_fw = np.array([self._pose.pose.position.x, self._pose.pose.position.y, self._pose.pose.position.z])
        q_fw = np.array([self._pose.pose.orientation.x, self._pose.pose.orientation.y,
                         self._pose.pose.orientation.z, self._pose.pose.orientation.w])
        R_fw = Rotation.from_quat(q_fw).as_matrix()

        self.get_logger().info(f"Current joints (deg): {np.degrees(q).round(1)}")
        self.get_logger().info(f"FK pos: {T[:3, 3].round(4)}, FW pos: {p_fw.round(4)}")

        # Test 1: IK with exact target (should return ~q)
        self.get_logger().info("--- Test 1: IK from exact target (q as seed) ---")
        q_sol, info = inverse_kinematics(T[:3, 3], T[:3, :3], q_seed=q.copy())
        if q_sol is not None:
            self.get_logger().info(f"SUCCESS: q_diff={np.linalg.norm(q_sol-q):.6f} rad, nfev={info['nfev']}")
        else:
            self.get_logger().error(f"FAILED: {info}")

        # Test 2: IK from firmware target
        self.get_logger().info("--- Test 2: IK from firmware target (q as seed) ---")
        q_sol2, info2 = inverse_kinematics(p_fw, R_fw, q_seed=q.copy())
        if q_sol2 is not None:
            self.get_logger().info(f"SUCCESS: q_diff={np.linalg.norm(q_sol2-q):.6f} rad, nfev={info2['nfev']}")
        else:
            self.get_logger().error(f"FAILED: {info2}")

        # Test 3: IK with zeros seed
        self.get_logger().info("--- Test 3: IK from exact target (zeros seed) ---")
        q_sol3, info3 = inverse_kinematics(T[:3, 3], T[:3, :3], q_seed=np.zeros(7))
        if q_sol3 is not None:
            self.get_logger().info(f"SUCCESS: q_diff={np.linalg.norm(q_sol3-q):.6f} rad, nfev={info3['nfev']}")
        else:
            self.get_logger().error(f"FAILED: {info3}")


def main():
    rclpy.init()
    node = TestIKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
