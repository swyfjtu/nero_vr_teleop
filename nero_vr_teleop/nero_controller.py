import time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState

from openteach_core.robot.robot import RobotWrapper


class NeroController(RobotWrapper):
    """ROS2 adapter for Nero arm. Publishes Cartesian targets to /control/move_p.
    Receives current TCP pose from /feedback/tcp_pose.
    """

    def __init__(self, node, namespace: str = ""):
        self._node = node
        self._ns = namespace.rstrip("/")
        prefix = f"{self._ns}/" if self._ns else ""

        self._pub_move_p = node.create_publisher(
            PoseStamped, f"{prefix}control/move_p", 10
        )

        self._current_pose = None
        self._sub_feedback = node.create_subscription(
            PoseStamped,
            f"{prefix}feedback/tcp_pose",
            self._feedback_cb,
            10,
        )

        # Also cache latest joint states for IK seed
        self._current_joints = None
        self._sub_joints = node.create_subscription(
            JointState,
            f"{prefix}feedback/joint_states",
            self._joints_cb,
            10,
        )

        self._pub_move_js = node.create_publisher(
            JointState, f"{prefix}control/move_js", 10
        )

        self._data_frequency = 60
        timeout = 5.0
        start = time.time()
        while self._current_pose is None and time.time() - start < timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
        if self._current_pose is None:
            raise RuntimeError(
                f"Timeout waiting for {prefix}feedback/tcp_pose"
            )

    @property
    def name(self):
        return self._ns or "nero_arm"

    @property
    def recorder_functions(self):
        return {}

    @property
    def data_frequency(self):
        return self._data_frequency

    def get_joint_state(self):
        return None

    def get_joint_position(self):
        return None

    def get_cartesian_position(self):
        msg = self._current_pose
        if msg is None:
            return None
        p = msg.pose.position
        q = msg.pose.orientation
        return np.array(
            [p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float32
        )

    def home(self):
        self._node.get_logger().warn("home() not implemented for Nero")

    def move(self, input_angles):
        self._node.get_logger().warn(
            "move(joints) not supported, use move_coords()"
        )

    def move_coords(self, coords: np.ndarray):
        """Send Cartesian target. coords: [x, y, z, rx, ry, rz] in meters, axis-angle."""
        quat = Rotation.from_rotvec(coords[3:6]).as_quat()
        msg = PoseStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.pose.position.x = float(coords[0])
        msg.pose.position.y = float(coords[1])
        msg.pose.position.z = float(coords[2])
        msg.pose.orientation.x = float(quat[0])
        msg.pose.orientation.y = float(quat[1])
        msg.pose.orientation.z = float(quat[2])
        msg.pose.orientation.w = float(quat[3])
        self._pub_move_p.publish(msg)

    def get_joint_state(self) -> JointState | None:
        return self._current_joints

    def move_joints(self, joint_positions: np.ndarray, joint_names: list[str] | None = None):
        """Send joint target via /control/move_js."""
        if joint_names is None:
            joint_names = [f"joint{i+1}" for i in range(len(joint_positions))]
        msg = JointState()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.name = list(joint_names)
        msg.position = [float(v) for v in joint_positions]
        self._pub_move_js.publish(msg)

    def _feedback_cb(self, msg: PoseStamped):
        self._current_pose = msg

    def _joints_cb(self, msg: JointState):
        self._current_joints = msg
