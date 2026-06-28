import select
import socket
import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node

from nero_vr_teleop.nero_operator import NeroArmOperator
from nero_vr_teleop.quest_parser import parse_button_state, parse_event


class NeroDualTeleopNode(Node):
    """ROS2 node that launches one or two NeroArmOperator threads for VR teleop.

    Uses a single button UDP socket (shared by all operators) to avoid port
    binding conflicts and ensure emergency stop broadcasts to all arms.
    """

    def __init__(self):
        super().__init__("nero_dual_vr_teleop")

        self.declare_parameter("quest_ip", "10.157.71.173")
        self.declare_parameter("right_hand_port", 8087)
        self.declare_parameter("left_hand_port", 8110)
        self.declare_parameter("button_port", 8095)
        self.declare_parameter("right_namespace", "")
        self.declare_parameter("left_namespace", "")
        self.declare_parameter("use_filter", True)
        self.declare_parameter("pos_scale", 0.3)
        self.declare_parameter("rot_scale", 1.0)
        self.declare_parameter("max_step_pos", 0.10)
        self.declare_parameter("enable_right", True)
        self.declare_parameter("enable_left", False)
        self.declare_parameter("relative_mode", True)
        self.declare_parameter("deadman_trigger", True)
        self.declare_parameter("use_ik", False)
        self.declare_parameter("enable_pose_following", True)
        self.declare_parameter("soft_hand_enabled", True)
        self.declare_parameter("soft_hand_hand_id", -1)
        self.declare_parameter("soft_hand_side", "right")
        self.declare_parameter("soft_hand_cmd_topic", "control/soft_hand_cmd")
        self.declare_parameter("soft_hand_deflate_servos", [30, 30])
        self.declare_parameter("soft_hand_right_gesture", "grasp1")
        self.declare_parameter("soft_hand_left_gesture", "grasp1_left")

        quest_ip = self.get_parameter("quest_ip").value
        button_port = self.get_parameter("button_port").value
        use_filter = self.get_parameter("use_filter").value
        pos_scale = self.get_parameter("pos_scale").value
        rot_scale = self.get_parameter("rot_scale").value
        max_step_pos = self.get_parameter("max_step_pos").value
        relative_mode = self.get_parameter("relative_mode").value
        deadman_trigger = self.get_parameter("deadman_trigger").value
        use_ik = self.get_parameter("use_ik").value
        enable_pose_following = self.get_parameter("enable_pose_following").value
        soft_hand_enabled = self.get_parameter("soft_hand_enabled").value
        soft_hand_hand_id = self.get_parameter("soft_hand_hand_id").value
        soft_hand_side = self.get_parameter("soft_hand_side").value
        soft_hand_cmd_topic = self.get_parameter("soft_hand_cmd_topic").value
        soft_hand_deflate_servos = self.get_parameter("soft_hand_deflate_servos").value
        soft_hand_right_gesture = self.get_parameter("soft_hand_right_gesture").value
        soft_hand_left_gesture = self.get_parameter("soft_hand_left_gesture").value
        enable_right = self.get_parameter("enable_right").value
        enable_left = self.get_parameter("enable_left").value
        # If both arms are enabled, automatically enable soft hand on both sides.
        soft_hand_side_param = "both" if (enable_right and enable_left) else soft_hand_side

        self._operators = []
        self._threads = []

        # Shared button socket (single binding to avoid conflicts)
        self._button_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._button_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._button_sock.bind(("0.0.0.0", button_port))
        self._button_sock.setblocking(False)

        self._button_running = True
        self._button_thread = threading.Thread(target=self._button_loop, daemon=True)

        # Right arm
        if self.get_parameter("enable_right").value:
            op = NeroArmOperator(
                node=self,
                host=quest_ip,
                hand_port=self.get_parameter("right_hand_port").value,
                side="right",
                namespace=self.get_parameter("right_namespace").value,
                use_filter=use_filter,
                pos_scale=pos_scale,
                rot_scale=rot_scale,
                relative_mode=relative_mode,
                deadman_trigger=deadman_trigger,
                max_step_pos=max_step_pos,
                use_ik=use_ik,
                enable_pose_following=enable_pose_following,
                soft_hand_enabled=soft_hand_enabled,
                soft_hand_hand_id=soft_hand_hand_id,
                soft_hand_side=soft_hand_side_param,
                soft_hand_cmd_topic=soft_hand_cmd_topic,
                soft_hand_deflate_servos=soft_hand_deflate_servos,
                soft_hand_gesture=soft_hand_right_gesture,
            )
            self._operators.append(op)
            self._threads.append(
                threading.Thread(target=op.stream, daemon=True)
            )

        # Left arm
        if self.get_parameter("enable_left").value:
            op = NeroArmOperator(
                node=self,
                host=quest_ip,
                hand_port=self.get_parameter("left_hand_port").value,
                side="left",
                namespace=self.get_parameter("left_namespace").value,
                use_filter=use_filter,
                pos_scale=pos_scale,
                rot_scale=rot_scale,
                relative_mode=relative_mode,
                deadman_trigger=deadman_trigger,
                max_step_pos=max_step_pos,
                use_ik=use_ik,
                enable_pose_following=enable_pose_following,
                soft_hand_enabled=soft_hand_enabled,
                soft_hand_hand_id=soft_hand_hand_id,
                soft_hand_side=soft_hand_side_param,
                soft_hand_cmd_topic=soft_hand_cmd_topic,
                soft_hand_deflate_servos=soft_hand_deflate_servos,
                soft_hand_gesture=soft_hand_left_gesture,
            )
            self._operators.append(op)
            self._threads.append(
                threading.Thread(target=op.stream, daemon=True)
            )

        for t in self._threads:
            t.start()

        self._button_thread.start()

        self.get_logger().info(
            f"Nero VR teleop started: {len(self._operators)} arm(s), "
            f"relative={relative_mode}, deadman={deadman_trigger}, "
            f"button_port={button_port}, "
            f"soft_hand={soft_hand_enabled}(side={soft_hand_side_param},hand_id={soft_hand_hand_id})"
        )

    def _button_loop(self):
        """Background thread: read button UDP and broadcast to all operators."""
        while self._button_running and rclpy.ok():
            try:
                # Use select to block until data arrives (with 50ms timeout)
                ready, _, _ = select.select([self._button_sock], [], [], 0.05)
                if not ready:
                    continue
                data, _ = self._button_sock.recvfrom(1024)
                text = data.decode("utf-8", errors="replace")

                event = parse_event(text)
                state = parse_button_state(text)

                for op in self._operators:
                    if event:
                        op.feed_button_event(event)
                    if state:
                        op.feed_button_state(state)
            except BlockingIOError:
                time.sleep(0.001)
            except Exception as e:
                self.get_logger().debug(f"Button loop error: {e}")

    def destroy_node(self):
        self._button_running = False
        try:
            self._button_sock.close()
        except Exception:
            pass
        for op in self._operators:
            try:
                op._hand_sock.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = NeroDualTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
