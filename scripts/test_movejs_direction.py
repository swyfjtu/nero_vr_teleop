#!/usr/bin/env python3
"""
Test move_js direction consistency with feedback joint_states.

For each joint, sends current_q + 0.1 rad via move_js, waits 2s,
then checks if feedback moved +0.1 or -0.1.

WARNING: Arm will move slightly. Ensure safe workspace.

Usage:
    cd ~/agx_arm_ws
    source install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    python3 src/nero_vr_teleop/scripts/test_movejs_direction.py
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import time

JOINT_NAMES = [f"joint{i+1}" for i in range(7)]
TEST_DELTA = 0.1  # rad
WAIT_TIME = 2.0   # seconds


class TestMoveJSDirection(Node):
    def __init__(self):
        super().__init__("test_movejs_direction")
        self._js = None
        self._pub = self.create_publisher(JointState, "/control/move_js", 10)
        self.create_subscription(JointState, "/feedback/joint_states", self._js_cb, 10)

    def _js_cb(self, msg):
        self._js = msg

    def get_q(self):
        while self._js is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        if self._js is None:
            return None
        name_to_pos = dict(zip(self._js.name, self._js.position))
        return np.array([float(name_to_pos.get(n, 0.0)) for n in JOINT_NAMES])

    def send_q(self, q):
        msg = JointState()
        msg.name = JOINT_NAMES
        msg.position = [float(v) for v in q]
        self._pub.publish(msg)
        self.get_logger().info(f"Sent: {np.degrees(q).round(2)}")

    def test_joint(self, joint_idx):
        q0 = self.get_q()
        if q0 is None:
            return

        # Check if near limit
        lo, hi = [-2.70526, -1.74, -2.75, -1.01, -2.75, -0.73, -1.57][joint_idx], \
                 [2.70526, 1.74, 2.75, 2.14, 2.75, 0.95, 1.57][joint_idx]
        if q0[joint_idx] + TEST_DELTA > hi or q0[joint_idx] + TEST_DELTA < lo:
            self.get_logger().warn(f"joint{joint_idx+1} near limit, skipping")
            return

        self.get_logger().info(
            f"\n=== Testing joint{joint_idx+1} ===\n"
            f"Current q: {np.degrees(q0).round(2)}"
        )

        # Send q0 + delta on this joint
        q_test = q0.copy()
        q_test[joint_idx] += TEST_DELTA
        self.send_q(q_test)

        # Wait for motion
        time.sleep(WAIT_TIME)
        for _ in range(20):  # spin to get fresh feedback
            rclpy.spin_once(self, timeout_sec=0.05)

        q1 = self.get_q()
        if q1 is None:
            return

        actual_delta = q1[joint_idx] - q0[joint_idx]
        self.get_logger().info(
            f"After move: {np.degrees(q1).round(2)}\n"
            f"Expected delta: +{np.degrees(TEST_DELTA):.1f} deg\n"
            f"Actual delta: {np.degrees(actual_delta):.1f} deg\n"
            f"RESULT: {'✓ CORRECT' if actual_delta > 0.05 else '✗ REVERSED' if actual_delta < -0.05 else '? NO MOVE'}"
        )

        # Send back to q0
        self.send_q(q0)
        time.sleep(WAIT_TIME)
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        self.get_logger().info("=" * 60)
        self.get_logger().info("move_js Direction Test")
        self.get_logger().info("Arm will move slightly. Press Ctrl+C to abort.")
        self.get_logger().info("=" * 60)
        time.sleep(3.0)

        for i in range(7):
            self.test_joint(i)

        self.get_logger().info("\n=== TEST COMPLETE ===")


def main():
    rclpy.init()
    node = TestMoveJSDirection()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
