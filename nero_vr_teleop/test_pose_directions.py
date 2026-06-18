#!/usr/bin/env python3
"""
Interactive test script: verify which physical direction each rotvec component controls.

Usage:
    ros2 run nero_vr_teleop test_pose_directions
"""
import time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class PoseDirectionTester(Node):
    def __init__(self):
        super().__init__("pose_direction_tester")

        self._pub = self.create_publisher(PoseStamped, "control/move_p", 10)
        self._feedback = None
        self._sub = self.create_subscription(
            PoseStamped, "feedback/tcp_pose", self._feedback_cb, 10
        )

        timeout = 5.0
        start = time.time()
        while self._feedback is None and time.time() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self._feedback is None:
            raise RuntimeError("Timeout waiting for /feedback/tcp_pose")

        self._base_pos = np.array([
            self._feedback.pose.position.x,
            self._feedback.pose.position.y,
            self._feedback.pose.position.z,
        ])
        self._base_quat = np.array([
            self._feedback.pose.orientation.x,
            self._feedback.pose.orientation.y,
            self._feedback.pose.orientation.z,
            self._feedback.pose.orientation.w,
        ])
        self._base_rotvec = Rotation.from_quat(self._base_quat).as_rotvec()

        self.get_logger().info(
            f"Base pose: pos={self._base_pos.round(4)}, "
            f"rotvec={np.degrees(self._base_rotvec).round(1)} deg"
        )
        self.get_logger().info("=" * 60)

    def _feedback_cb(self, msg: PoseStamped):
        self._feedback = msg

    def _send_target(self, pos, rotvec, desc):
        quat = Rotation.from_rotvec(rotvec).as_quat()
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.pose.position.x = float(pos[0])
        msg.pose.position.y = float(pos[1])
        msg.pose.position.z = float(pos[2])
        msg.pose.orientation.x = float(quat[0])
        msg.pose.orientation.y = float(quat[1])
        msg.pose.orientation.z = float(quat[2])
        msg.pose.orientation.w = float(quat[3])
        self._pub.publish(msg)
        self.get_logger().info(f"Sent: {desc}")

    def _read_feedback(self):
        rclpy.spin_once(self, timeout_sec=0.2)
        p = self._feedback.pose.position
        q = self._feedback.pose.orientation
        pos = np.array([p.x, p.y, p.z])
        rotvec = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_rotvec()
        return pos, rotvec

    def run(self):
        angle = np.radians(30.0)
        tests = [
            (np.array([angle, 0.0, 0.0]), "+30° around base X"),
            (np.array([-angle, 0.0, 0.0]), "-30° around base X"),
            (np.array([0.0, angle, 0.0]), "+30° around base Y"),
            (np.array([0.0, -angle, 0.0]), "-30° around base Y"),
            (np.array([0.0, 0.0, angle]), "+30° around base Z"),
            (np.array([0.0, 0.0, -angle]), "-30° around base Z"),
        ]

        for delta_rotvec, desc in tests:
            target_rotvec = self._base_rotvec + delta_rotvec
            self._send_target(self._base_pos, target_rotvec, desc)

            # Fixed wait: 5s for arm to move + 3s extra = 8s total
            self.get_logger().info("Waiting 8 seconds for arm to reach target...")
            time.sleep(8.0)

            pos, rotvec = self._read_feedback()
            delta_measured = np.degrees(rotvec - self._base_rotvec)
            self.get_logger().info(
                f"Feedback: pos={pos.round(4)}, rotvec={np.degrees(rotvec).round(1)} deg"
            )
            self.get_logger().info(
                f"  → delta from base: {delta_measured.round(1)} deg"
            )
            self.get_logger().info("-" * 60)
            input(
                f"\n>>> Step done. Press ENTER to continue to next step <<<\n"
            )

        # Return to base pose
        self._send_target(self._base_pos, self._base_rotvec, "Return to base")
        self.get_logger().info("Waiting 8 seconds...")
        time.sleep(8.0)
        pos, rotvec = self._read_feedback()
        self.get_logger().info(
            f"Final: pos={pos.round(4)}, rotvec={np.degrees(rotvec).round(1)} deg"
        )
        self.get_logger().info("Test complete.")


def main():
    rclpy.init()
    node = PoseDirectionTester()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
