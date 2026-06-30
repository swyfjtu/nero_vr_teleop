"""
Nero VR Operator for Quest 3 controller tracking (custom Unity App).

Receives UDP packets with controller pose data on ports 8087 (right) / 8110 (left),
parses position+quaternion, applies coordinate transform, and sends to Nero.

Control modes:
- Position: INCREMENTAL (delta from previous frame)
- Rotation: INCREMENTAL (delta from previous frame, mapped through R_align)
- Safety: Deadman switch (trigger must be held) or toggle mode (Button A)
"""
import os
import socket
import time
import json
import numpy as np
from scipy.spatial.transform import Rotation

from openteach_core.components.component import Component
from openteach_core.utils.timer import FrequencyTimer

from nero_vr_teleop.nero_controller import NeroController
from nero_vr_teleop.nero_ik_pink import inverse_kinematics, JOINT_NAMES
from nero_vr_teleop.filter import Filter
from nero_vr_teleop.quest_parser import controller_to_homogeneous, parse_button_state, parse_event
from std_msgs.msg import String


VR_FREQ = 60  # Hz, give firmware time to process each move_p
MAX_HAND_DELTA_PER_FRAME = 0.10  # meters, safety clamp for UDP drops


# ---- Soft hand gesture defaults ------------------------------------------
# grasp1 chambers are per-command inflation bursts (ms); they are NOT
# idempotent — re-sending keeps inflating. The operator enforces a
# one-shot lock (deflate to reset) to avoid over-inflating a cavity.
DEFAULT_GRASP1_CHAMBERS = [450, 600, 600, 750, 750, 900, 750, 450, 750]
DEFAULT_GRASP1_SERVOS = [35, 50]
DEFAULT_DEFLATE_SERVOS = [30, 30]


def _build_soft_hand_cmd(hand_id: int, chambers: list, servos: list) -> str:
    """Build a 12-field command for time_control.ino: hand,t1..t9,s1,s2."""
    fields = [str(int(hand_id))]
    fields += [str(int(c)) for c in list(chambers)[:9]]
    fields += [str(int(a)) for a in list(servos)[:2]]
    return ",".join(fields)


def _load_grasp_gesture(gesture_name: str = "grasp1") -> tuple:
    """Return (chambers[9], servos[2], name) for a named grasp gesture.

    Prefer ~/time_control/gestures.json so tuning the keyboard controller
    automatically updates VR control. Fall back to the built-in defaults.

    Returns:
        (chambers, servos, gesture_name)
    """
    for path in (os.path.expanduser("~/time_control/gestures.json"),
                 os.path.expanduser("~/time_control/gestures.json")):
        if os.path.exists(path):
            try:
                with open(path, "r") as f:
                    data = json.load(f)
                g = data.get(gesture_name)
                if g:
                    chambers = (list(g.get("chambers", [])) + [0] * 9)[:9]
                    servos = (list(g.get("servos", [])) + DEFAULT_GRASP1_SERVOS)[:2]
                    return chambers, servos, gesture_name
            except Exception:
                pass
    return list(DEFAULT_GRASP1_CHAMBERS), list(DEFAULT_GRASP1_SERVOS), "default"


def _load_side_gestures(side: str) -> list:
    """Load non-open gestures for one hand side from gestures.json.

    Filters by suffix: right hand uses *_right, left hand uses *_left.
    Excludes gestures whose name starts with 'open'.
    Returns a sorted list of dicts with keys: name, chambers, servos.
    """
    suffix = "_right" if side.lower() == "right" else "_left"
    path = os.path.expanduser("~/time_control/gestures.json")
    gestures = []
    if os.path.exists(path):
        try:
            with open(path, "r") as f:
                data = json.load(f)
            for name in sorted(data.keys()):
                if name.startswith("open") or not name.endswith(suffix):
                    continue
                g = data[name]
                chambers = (list(g.get("chambers", [])) + [0] * 9)[:9]
                servos = (list(g.get("servos", [])) + DEFAULT_GRASP1_SERVOS)[:2]
                gestures.append({"name": name, "chambers": chambers, "servos": servos})
        except Exception:
            pass
    return gestures


def load_calibration(side: str = "right", default_path: str = "~/nero_vr_R_align.npy") -> np.ndarray | None:
    # 1. Side-specific R_align (e.g. ~/nero_vr_R_align_right.npy)
    side_path = os.path.expanduser(f"~/nero_vr_R_align_{side}.npy")
    if os.path.exists(side_path):
        R = np.load(side_path)
        if R.shape == (3, 3):
            return R.astype(np.float64)
    # 2. Default R_align (backward compatibility)
    path = os.path.expanduser(default_path)
    if os.path.exists(path):
        R = np.load(path)
        if R.shape == (3, 3):
            return R.astype(np.float64)
    # 3. Side-specific vr_to_base
    path2 = os.path.expanduser(f"~/nero_vr_vr_to_base_{side}.npy")
    if os.path.exists(path2):
        T = np.load(path2)
        if T.shape == (4, 4):
            return T[:3, :3].astype(np.float64)
    # 4. Default vr_to_base (backward compatibility)
    path3 = os.path.expanduser("~/nero_vr_vr_to_base.npy")
    if os.path.exists(path3):
        T = np.load(path3)
        if T.shape == (4, 4):
            return T[:3, :3].astype(np.float64)
    return None


class NeroArmOperator(Component):
    """Single-arm VR teleoperator using Quest 3 controller tracking over UDP."""

    def __init__(
        self,
        node,
        host: str,
        hand_port: int,
        side: str = "right",
        namespace: str = "",
        use_filter: bool = True,
        vr_to_base: np.ndarray = None,
        pos_scale: float = 1.0,
        rot_scale: float = 1.0,
        relative_mode: bool = True,
        deadman_trigger: bool = True,
        max_step_pos: float = 0.10,
        use_ik: bool = False,
        enable_pose_following: bool = True,
        soft_hand_enabled: bool = True,
        soft_hand_hand_id: int = -1,
        soft_hand_side: str = "right",
        soft_hand_cmd_topic: str = "control/soft_hand_cmd",
        soft_hand_deflate_servos: list = None,
    ):
        self._node = node
        self._side = side.lower()
        self._host = host  # kept for logging only

        # UDP socket for hand pose data only
        self._hand_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._hand_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._hand_sock.bind(("0.0.0.0", hand_port))
        self._hand_sock.setblocking(False)

        self._robot = NeroController(node, namespace=namespace)
        self._use_ik = use_ik
        self._enable_pose_following = enable_pose_following
        self._timer = FrequencyTimer(VR_FREQ)

        # Coordinate alignment (per-arm calibration file)
        calib_R = load_calibration(side=self._side)
        if calib_R is not None:
            self._R_align = calib_R
            self._node.get_logger().info("Loaded R_align from calibration file")
        elif vr_to_base is not None:
            self._R_align = vr_to_base[:3, :3]
            self._node.get_logger().info("Using R_align from vr_to_base parameter")
        else:
            self._R_align = np.eye(3)
            self._node.get_logger().warn(
                "No calibration found! Using identity R_align. "
                "Run 'ros2 run nero_vr_teleop calibrate_vr' first."
            )
        self._vr_to_base = vr_to_base if vr_to_base is not None else np.eye(4)

        # Rotation alignment: use the SAME coordinate frame alignment as position.
        # R_align already maps the VR controller frame to the arm base frame.
        # Applying it to rotation deltas via similarity transform keeps position
        # and rotation in the same consistent base coordinates.
        self._R_rot_align = self._R_align.copy()

        self._pos_scale = pos_scale
        self._rot_scale = rot_scale
        self._relative_mode = relative_mode
        self._deadman_trigger = deadman_trigger
        self._max_step_pos = max_step_pos

        # Filter is deprecated in incremental mode (no lag to smooth out)
        self._use_filter = use_filter
        self._filter = None
        if use_filter:
            self._node.get_logger().warn(
                "use_filter=True is ignored in incremental control mode"
            )
        self._is_first = True
        self._enabled = False  # Start disabled until trigger held
        self._skip_settle_frame = False  # one-frame settling after re-enable

        # Incremental mode: previous frame poses
        self._p_vr_prev = None
        self._R_vr_prev = None
        # IK seed: use previous IK solution, NOT feedback joints.
        # Critical for 7-DOF: seed continuity prevents solution-family jumping.
        self._q_ik_prev = None
        self._max_dq_per_frame = 0.10  # rad/frame, joint-space interpolation speed limit
        # Joint-space interpolation: smooth convergence to IK target at fixed speed.
        # No sticky lag like low-pass; reaches target naturally when hand stops.
        self._q_interp_current = None  # current executing joint angles
        self._q_interp_goal = None     # latest IK solution to converge toward

        # Incremental target accumulation (NOT based on feedback pose)
        # Prevents drift when arm sags under gravity.
        self._p_target_prev = None
        self._R_target_prev = None

        # Button state fed from external button listener (dual_teleop.py)
        self._button_state = {}
        self._button_events = []
        self._prev_button_a = False

        # Safety: data timeout (only tracked while enabled)
        self._last_data_time = None
        self._timeout_sec = 0.15
        self._has_warned_timeout = False
        self._button_state_time = 0.0

        # ---- Soft pneumatic hand (optional) ----
        # Only the operator whose side matches soft_hand_side drives the hand.
        # A/B/X/Y buttons are idle in the default deadman (trigger) mode, so they
        # do not conflict with arm motion control.
        self._soft_hand_enabled = bool(soft_hand_enabled) and (
            self._side == soft_hand_side.lower() or soft_hand_side.lower() == "both"
        )
        if self._soft_hand_enabled:
            # Default hand_id follows the serial protocol: right=1, left=0.
            # soft_hand_hand_id >= 0 can override this per operator.
            if soft_hand_hand_id >= 0:
                self._soft_hand_hand_id = int(soft_hand_hand_id)
            else:
                self._soft_hand_hand_id = 1 if self._side == "right" else 0
            self._soft_hand_pub = node.create_publisher(String, soft_hand_cmd_topic, 10)

            # Load all non-open gestures for this side from gestures.json.
            self._gestures = _load_side_gestures(self._side)
            if not self._gestures:
                self._node.get_logger().warn(
                    f"No non-open gestures found for {self._side} hand in "
                    "~/time_control/gestures.json; soft hand disabled for this side"
                )
                self._soft_hand_enabled = False
            else:
                self._gesture_idx = 0
                self._current_gesture = self._gestures[0]
                self._deflate_servos = list(soft_hand_deflate_servos) if soft_hand_deflate_servos else list(DEFAULT_DEFLATE_SERVOS)

                # Safety state:
                # _is_open    : True when the hand is assumed to be in open/deflated state.
                #                Only allow gesture switching when True.
                # _soft_hand_step_idx : 0..10, current progress of continuous gesture.
                #                       10 means the gesture has been fully executed.
                self._is_open = True
                self._soft_hand_step_idx = 0

                # Continuous gesture execution state.
                self._soft_hand_button_pressed = False
                self._soft_hand_last_step_time = 0.0
                self._soft_hand_step_interval = 0.15  # 150ms between steps
                self._soft_hand_num_steps = 10

                # Stick axis state for edge detection.
                self._prev_stick_x = 0.0
                self._stick_threshold = 0.5

                # Pre-load open pose for servo interpolation during continuous execution.
                open_name = "open_right" if self._side == "right" else "open_left"
                self._open_chambers, self._open_servos, _ = _load_grasp_gesture(open_name)

                gesture_names = [g["name"] for g in self._gestures]
                self._node.get_logger().info(
                    f"Soft hand ENABLED on {self._side} arm: hand_id={self._soft_hand_hand_id}, "
                    f"gestures={gesture_names}, current={self._current_gesture['name']}, "
                    f"steps={self._soft_hand_num_steps}, interval={self._soft_hand_step_interval}s"
                )

        self.notify_component_start(
            f"NeroArmOperator ({namespace or self._side}) "
            f"relative={relative_mode} deadman={deadman_trigger}"
        )

    # ---- External button feed (called by NeroDualTeleopNode button thread) ----

    def feed_button_state(self, state: dict):
        """Receive latest button state dict from unified button listener."""
        self._button_state = state
        self._button_state_time = time.time()

    def feed_button_event(self, event: str):
        """Receive a button event string from unified button listener."""
        self._button_events.append(event)

    def feed_stick_state(self, stick_state: dict):
        """Receive latest stick axis dict and handle gesture switching.

        Expects keys like right_stick_x / left_stick_x depending on side.
        Only reacts to a lateral axis crossing the threshold from center.
        """
        if not self._soft_hand_enabled:
            return

        axis_key = "right_stick_x" if self._side == "right" else "left_stick_x"
        x = float(stick_state.get(axis_key, 0.0))
        prev_x = self._prev_stick_x
        self._prev_stick_x = x

        threshold = self._stick_threshold
        # Edge detection: axis crosses from near-center to beyond threshold.
        if not (abs(x) > threshold and abs(prev_x) <= threshold):
            return

        if not self._is_open:
            self._node.get_logger().warn(
                "Soft hand gesture switch blocked: hand is not in open state. "
                "Press B/Y to deflate/open first."
            )
            return

        prev_name = self._current_gesture["name"]
        if x > 0:
            self._gesture_idx = (self._gesture_idx + 1) % len(self._gestures)
        else:
            self._gesture_idx = (self._gesture_idx - 1) % len(self._gestures)
        self._current_gesture = self._gestures[self._gesture_idx]
        self._soft_hand_step_idx = 0  # new gesture not yet executed
        self._soft_hand_button_pressed = False
        self._node.get_logger().info(
            f"Soft hand gesture switched ({self._side}): {prev_name} -> {self._current_gesture['name']}"
        )

    # ---- Main loop ----

    def stream(self):
        self._node.get_logger().info(
            f"Starting VR teleop for {self._robot.name} on UDP port "
            f"hand={self._hand_sock.getsockname()[1]}, "
            f"quest_ip={self._host}"
        )
        import rclpy

        while rclpy.ok():
            try:
                self._timer.start_loop()
                self._tick()
                self._timer.end_loop()
            except KeyboardInterrupt:
                break
            except Exception as e:
                self._node.get_logger().error(f"Tick error: {e}")

        self._hand_sock.close()
        self._node.get_logger().info(f"Stopped {self._robot.name}")

    def _drain_udp_to_latest(self, sock: socket.socket) -> str | None:
        """Drain all pending UDP packets and return the latest one."""
        latest = None
        while True:
            try:
                data, _ = sock.recvfrom(1024)
                latest = data.decode("utf-8", errors="replace")
            except BlockingIOError:
                break
        return latest

    def _initialize_prev(self, T_vr: np.ndarray, p_current: np.ndarray, R_current: np.ndarray):
        """Capture previous frame pose for incremental mode."""
        self._p_vr_prev = T_vr[:3, 3].copy()
        self._R_vr_prev = T_vr[:3, :3].copy()

        # Initialize target from current feedback (only once on activation)
        self._p_target_prev = p_current.copy()
        self._R_target_prev = R_current.copy()

        # Sync IK seed and interpolation state to actual robot joints.
        # Prevents a startup jump caused by stale seed drifting from real joints.
        js = self._robot.get_joint_state()
        if js is not None and len(js.position) >= 7:
            try:
                name_to_pos = dict(zip(js.name, js.position))
                q_actual = np.array([float(name_to_pos.get(n, 0.0)) for n in JOINT_NAMES])
                self._q_ik_prev = q_actual.copy()
                self._q_interp_current = q_actual.copy()
                self._q_interp_goal = q_actual.copy()
            except Exception:
                pass

        # Request one settling frame to absorb controller grip-adjustment motion.
        self._skip_settle_frame = True

        self._last_data_time = time.time()
        self._has_warned_timeout = False
        self._node.get_logger().info(
            f"Incremental control started: vr={self._p_vr_prev.round(3)}"
        )

    def _tick(self):
        # ---- Process button events ----
        for event in list(self._button_events):
            self._handle_event(event)
        self._button_events.clear()

        # ---- Soft hand continuous control ----
        self._update_soft_hand_button_state()
        self._soft_hand_step_tick()

        # ---- Process button state (enable/disable logic) ----
        # Auto-disable if no fresh button state for 150ms (deadman safety)
        if self._deadman_trigger and self._enabled:
            if time.time() - self._button_state_time > 0.15:
                self._enabled = False
                self._is_first = True
                self._node.get_logger().warn(
                    "Teleop PAUSED (button state timeout - deadman safety)"
                )

        if self._button_state:
            self._update_enable_state(self._button_state)

        if not self._enabled:
            return

        # ---- Read controller pose (drain to latest) ----
        hand_text = self._drain_udp_to_latest(self._hand_sock)
        if hand_text is None:
            if self._last_data_time is not None:
                elapsed = time.time() - self._last_data_time
                if elapsed > self._timeout_sec and not self._has_warned_timeout:
                    self._node.get_logger().warn(
                        f"No data for {elapsed:.1f}s - check Quest 3 connection"
                    )
                    self._has_warned_timeout = True
            return

        self._last_data_time = time.time()
        self._has_warned_timeout = False

        parsed = controller_to_homogeneous(hand_text)
        if parsed is None:
            return

        side, T_vr = parsed
        if side != self._side:
            return

        # Get current arm pose once per tick (needed for init and control)
        arm_pose = self._robot.get_cartesian_position()
        if arm_pose is not None:
            p_current = arm_pose[:3]
            R_current = Rotation.from_quat(arm_pose[3:7]).as_matrix()
        else:
            p_current = np.zeros(3)
            R_current = np.eye(3)

        # Initialize previous frame on first tick after enabled
        if self._is_first:
            self._initialize_prev(T_vr, p_current, R_current)
            self._is_first = False
            return

        # ---- Compute target pose ----
        p_vr = T_vr[:3, 3]
        R_vr = T_vr[:3, :3]

        # One-frame settling after re-enable: update VR baselines without
        # computing delta, so grip-adjustment motion during rest is absorbed.
        if self._skip_settle_frame:
            self._p_vr_prev = p_vr.copy()
            self._R_vr_prev = R_vr.copy()
            self._skip_settle_frame = False
            return

        if self._relative_mode:
            # ---- Incremental position control ----
            delta_p = p_vr - self._p_vr_prev

            # Safety: clamp large frame-to-frame jumps (UDP drop / tracking glitch)
            delta_norm = np.linalg.norm(delta_p)
            if delta_norm > MAX_HAND_DELTA_PER_FRAME:
                self._node.get_logger().warn(
                    f"Hand delta clamped: {delta_norm:.3f}m -> {MAX_HAND_DELTA_PER_FRAME}m"
                )
                delta_p = delta_p / delta_norm * MAX_HAND_DELTA_PER_FRAME

            # Deadzone: ignore tiny hand drift (IMU zero-offset)
            if delta_norm < 0.002:  # 2 mm
                delta_p = np.zeros(3)

            # Map to arm base frame and scale
            delta_p_base = self._R_align @ delta_p * self._pos_scale
            # Accumulate target from previous target, NOT feedback pose
            # This prevents gravity sag from creating a drift loop.
            p_target = self._p_target_prev + delta_p_base
            self._p_target_prev = p_target.copy()

            # ---- Incremental rotation control ----
            delta_R = R_vr @ self._R_vr_prev.T

            # Deadzone for rotation drift
            rotvec_delta = Rotation.from_matrix(delta_R).as_rotvec()
            angle = np.linalg.norm(rotvec_delta)
            if angle < 0.02:  # ~1.1 deg
                delta_R = np.eye(3)
                angle = 0.0

            # Scale rotation angle (applied to the delta, not the absolute pose)
            if angle > 1e-6:
                scaled_rotvec = rotvec_delta / angle * (angle * self._rot_scale)
                delta_R_scaled = Rotation.from_rotvec(scaled_rotvec).as_matrix()
            else:
                delta_R_scaled = delta_R

            R_delta_base = self._R_rot_align @ delta_R_scaled @ self._R_rot_align.T
            # Accumulate rotation from previous target, NOT feedback
            R_target = R_delta_base @ self._R_target_prev
            self._R_target_prev = R_target.copy()

            # DIAGNOSTIC: only log when rotation is actually detected (> deadzone)
            delta_deg = np.degrees(angle)
            if angle >= 0.02:
                self._node.get_logger().info(
                    f"ROT: delta={delta_deg:.2f}deg, scale={self._rot_scale}, "
                    f"trace(R_vr)={np.trace(R_vr):.3f}, trace(_R_vr_prev)={np.trace(self._R_vr_prev):.3f}"
                )

            # Update previous frame for next tick
            self._p_vr_prev = p_vr.copy()
            self._R_vr_prev = R_vr.copy()
        else:
            # Legacy absolute mode (not recommended for VR headset tracking)
            T_base = self._vr_to_base @ T_vr
            p_target = T_base[:3, 3] * self._pos_scale
            R_target = T_base[:3, :3]
            self._p_target_prev = p_target.copy()
            self._R_target_prev = R_target.copy()

        target_rotvec = Rotation.from_matrix(R_target).as_rotvec()
        target = np.concatenate([p_target, target_rotvec])

        # ---- Safety: clamp single-step position change ----
        # In incremental mode step is usually small, but keep as safety net
        step = target[:3] - p_current
        step_norm = np.linalg.norm(step)
        if step_norm > self._max_step_pos:
            self._node.get_logger().warn(
                f"Step clamped: {step_norm:.3f}m -> {self._max_step_pos}m"
            )
            target[:3] = p_current + step / step_norm * self._max_step_pos

        # ---- Send target ----
        step_mm = step_norm * 1000.0
        if self._use_ik:
            # Initialize seed from feedback on first use only
            if self._q_ik_prev is None:
                js = self._robot.get_joint_state()
                if js is not None and len(js.position) >= 7:
                    name_to_pos = dict(zip(js.name, js.position))
                    self._q_ik_prev = np.array([float(name_to_pos.get(n, 0.0)) for n in JOINT_NAMES])
                    self._node.get_logger().info(
                        f"IK seed init: {np.degrees(self._q_ik_prev).round(1)}"
                    )

            q_seed = self._q_ik_prev if self._q_ik_prev is not None else np.zeros(7)
            # Position-only IK for robustness
            if self._enable_pose_following:
                q_sol, info = inverse_kinematics(
                    target[:3],
                    target_rotation=R_target,
                    q_seed=q_seed,
                    rot_weight=0.1,
                    rot_tol=np.pi,  # 180°: never fail due to rotation, but optimizer still tries
                )
            else:
                q_sol, info = inverse_kinematics(
                    target[:3],
                    target_rotation=None,
                    q_seed=q_seed,
                )
            if q_sol is not None:
                # Initialize interpolation state on first valid IK
                if self._q_interp_current is None:
                    self._q_interp_current = q_sol.copy()
                self._q_interp_goal = q_sol.copy()

                # Joint-space interpolation: move toward goal at max_dq_per_frame
                dq = self._q_interp_goal - self._q_interp_current
                dq_norm = np.linalg.norm(dq)
                if dq_norm > self._max_dq_per_frame:
                    self._q_interp_current += dq / dq_norm * self._max_dq_per_frame
                    self._node.get_logger().warn(
                        f"dq interp: {np.degrees(dq_norm):.1f} deg toward goal"
                    )
                else:
                    self._q_interp_current = self._q_interp_goal.copy()

                self._robot.move_joints(self._q_interp_current)
                self._q_ik_prev = q_sol.copy()  # seed follows raw IK chain
                self._node.get_logger().info(
                    f"MOVE_JS: step={step_mm:.1f}mm, nfev={info['nfev']}, "
                    f"pos_err={info['pos_err']*1000:.2f}mm"
                )
            else:
                self._node.get_logger().warn(
                    f"IK failed: {info.get('reason', 'unknown')}, fallback to move_p"
                )
                self._robot.move_coords(target)
        else:
            self._node.get_logger().info(
                f"MOVE: cur={p_current.round(3)}, step={step_mm:.1f}mm, "
                f"tgt={target[:3].round(3)}"
            )
            self._robot.move_coords(target)

    def _update_enable_state(self, state: dict):
        """Handle enable/disable logic based on deadman switch or toggle button."""
        if self._deadman_trigger:
            # Use trigger on the corresponding hand as deadman switch
            trigger_key = "right_trigger" if self._side == "right" else "left_trigger"
            trigger_pressed = state.get(trigger_key, False)

            if trigger_pressed and not self._enabled:
                self._enabled = True
                self._is_first = True  # Re-capture previous frame on activation
                self._node.get_logger().info(
                    f"Teleop ENABLED ({self._side} trigger held)"
                )
            elif not trigger_pressed and self._enabled:
                self._enabled = False
                self._is_first = True
                self._p_target_prev = None
                self._R_target_prev = None
                self._q_interp_current = None
                self._q_interp_goal = None
                self._node.get_logger().info(
                    f"Teleop PAUSED ({self._side} trigger released)"
                )
        else:
            # Non-deadman mode: button A toggles enable (edge-triggered)
            button_a = state.get("button_a", False)
            if button_a and not self._prev_button_a:
                self._enabled = not self._enabled
                self._is_first = True
                if not self._enabled:
                    self._p_target_prev = None
                    self._R_target_prev = None
                    self._q_interp_current = None
                    self._q_interp_goal = None
                self._node.get_logger().info(
                    f"Teleop {'ENABLED' if self._enabled else 'PAUSED'} (button A)"
                )
            self._prev_button_a = button_a

    def _handle_event(self, event: str):
        # ---- Soft hand buttons ----
        # Only active when soft hand is enabled AND we are in deadman mode,
        # where A/X/B/Y are otherwise idle (in non-deadman mode A toggles teleop).
        if not self._soft_hand_enabled or not self._deadman_trigger:
            return

        # Right controller A/B controls the right soft hand.
        if self._side == "right":
            if event == "button_a_press":
                self._soft_hand_start_gesture()
            elif event == "button_b_press":
                self._soft_hand_open()

        # Left controller X/Y controls the left soft hand.
        elif self._side == "left":
            if event == "button_x_press":
                self._soft_hand_start_gesture()
            elif event == "button_y_press":
                self._soft_hand_open()

    # ---- Soft hand actions ----

    def _soft_hand_publish(self, cmd: str):
        msg = String()
        msg.data = cmd
        self._soft_hand_pub.publish(msg)

    def _soft_hand_start_gesture(self):
        """Begin/resume continuous execution of the current gesture.

        Each gesture is split into 10 steps sent 150ms apart. Releasing the
        button pauses; pressing again resumes. Once all 10 steps are sent,
        further presses are ignored until B/Y open or stick switch.
        """
        if self._soft_hand_step_idx >= self._soft_hand_num_steps:
            self._node.get_logger().warn(
                f"Soft hand ({self._side}): gesture {self._current_gesture['name']} "
                "already complete; press B/Y to open or switch gesture first"
            )
            return

        self._soft_hand_button_pressed = True
        self._is_open = False
        self._soft_hand_last_step_time = time.time()
        self._node.get_logger().info(
            f"Soft hand START continuous ({self._side}): "
            f"gesture={self._current_gesture['name']}, "
            f"step={self._soft_hand_step_idx}/{self._soft_hand_num_steps}"
        )

    def _soft_hand_stop_gesture(self):
        """Pause continuous execution when the button is released."""
        if self._soft_hand_button_pressed:
            self._soft_hand_button_pressed = False
            self._node.get_logger().info(
                f"Soft hand PAUSE continuous ({self._side}): "
                f"step={self._soft_hand_step_idx}/{self._soft_hand_num_steps}"
            )

    def _soft_hand_step_tick(self):
        """Send the next incremental step if button is held and interval elapsed."""
        if not self._soft_hand_button_pressed:
            return
        if self._soft_hand_step_idx >= self._soft_hand_num_steps:
            return

        now = time.time()
        if now - self._soft_hand_last_step_time < self._soft_hand_step_interval:
            return

        target = self._current_gesture
        ratio = (self._soft_hand_step_idx + 1) / self._soft_hand_num_steps

        # Chambers: send 1/N of the target each step.
        step_chambers = [int(c / self._soft_hand_num_steps) for c in target["chambers"]]

        # Servos: linearly interpolate from open pose to target pose.
        step_servos = [
            int(self._open_servos[i] + ratio * (target["servos"][i] - self._open_servos[i]))
            for i in range(2)
        ]

        cmd = _build_soft_hand_cmd(
            self._soft_hand_hand_id, step_chambers, step_servos
        )
        self._soft_hand_publish(cmd)

        self._soft_hand_step_idx += 1
        self._soft_hand_last_step_time = now

        if self._soft_hand_step_idx >= self._soft_hand_num_steps:
            self._soft_hand_button_pressed = False
            self._node.get_logger().info(
                f"Soft hand COMPLETE ({self._side}): gesture={target['name']}"
            )

    def _update_soft_hand_button_state(self):
        """Detect button release for continuous gesture control.

        Button press is handled by the event:button_a/x_press from Unity.
        Here we monitor the continuous btn: state to detect release.
        """
        if not self._soft_hand_enabled:
            return
        if not self._button_state:
            return

        button_key = "button_a" if self._side == "right" else "button_x"
        currently_pressed = bool(self._button_state.get(button_key, False))
        if self._soft_hand_button_pressed and not currently_pressed:
            self._soft_hand_stop_gesture()

    def _soft_hand_open(self):
        """Deflate then move servos to the open pose for this hand."""
        open_name = "open_right" if self._side == "right" else "open_left"
        chambers, servos, _ = _load_grasp_gesture(open_name)

        # 1. Deflate all chambers first so the hand can actually relax.
        self._soft_hand_publish(f"DEFLATE,{self._soft_hand_hand_id}")
        # 2. Send open pose (chambers should be zero, servos to open angles).
        cmd = _build_soft_hand_cmd(self._soft_hand_hand_id, chambers, servos)
        self._soft_hand_publish(cmd)

        self._is_open = True
        self._soft_hand_step_idx = 0
        self._soft_hand_button_pressed = False
        self._node.get_logger().info(
            f"Soft hand OPEN ({self._side}, hand {self._soft_hand_hand_id}): "
            f"gesture={open_name}, servos={servos}"
        )
