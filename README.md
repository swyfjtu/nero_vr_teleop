# nero_vr_teleop

Meta Quest 3 VR teleoperation for the **Nero 7-DOF dual-arm robot**.

Control the robot arms by moving Quest 3 controllers in space — the robot
end-effector follows your hand motion in real time. Also supports soft
pneumatic hand control via controller buttons.

---

## Features

- **Incremental Cartesian control** — controller delta → end-effector delta (no absolute tracking drift)
- **7-DOF IK mode** — joint-space control via Pinocchio + Pink differential IK
- **Dual-arm support** — run one operator per arm, each in its own namespace
- **Soft pneumatic hand** — stick to switch gestures, button to execute, auto-deflate
- **Deadman safety** — trigger must be held; release = immediate stop
- **Per-arm calibration** — compensate for different controller orientations
- **UDP diagnostics** — built-in connection test and pose monitor

---

## Hardware Requirements

| Component | Details |
|---|---|
| Robot arms | Nero 7-DOF (×1 or ×2) |
| VR headset | Meta Quest 3 with custom sender app (NeroVR.apk) |
| PC | Ubuntu 24.04 + ROS2 Jazzy |
| Network | 5 GHz Wi-Fi (Quest ↔ PC on same subnet) |
| Soft hands (optional) | Pneumatic hands with `time_control.ino` serial bridge |

---

## Software Dependencies

### ROS2 packages (apt)

```bash
# Core
sudo apt install ros-jazzy-rclpy ros-jazzy-geometry-msgs ros-jazzy-std-msgs ros-jazzy-sensor-msgs

# IK solver chain
pip install pin-pink qpsolvers clarabel
```

### Colcon workspace packages (must be in same workspace)

| Package | What it provides |
|---|---|
| `agx_arm_msgs` | Custom ROS2 message definitions |
| `agx_arm_description` | `nero_description.urdf` (required for IK mode) |
| `agx_arm_ctrl` | Firmware bridge: `/control/move_p`, `/control/move_js`, `/feedback/tcp_pose`, `/feedback/joint_states` |

### Optional (soft hand)

| Component | Location |
|---|---|
| `~/time_control/gestures.json` | Soft hand gesture definitions |
| `soft_hand_bridge.py` | Serial bridge to `time_control.ino` firmware |
| Unity Quest app (NeroVR.apk) | Sends controller pose + button data over UDP |

> **Tip:** Set `NERO_URDF_PATH` to point to `nero_description.urdf` if the
> automatic resolution doesn't find it in your workspace layout.

---

## Build

```bash
cd <your_workspace>
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nero_vr_teleop --symlink-install
source install/setup.bash
```

---

## Quick Start

### 1. Verify UDP connectivity

Make sure the Quest 3 app is running and sending data to your PC:

```bash
# With ROS2
ros2 run nero_vr_teleop test_vr_connection

# Without ROS2 (any Python 3 environment)
python3 nero_vr_teleop/test_receiver.py
```

### 2. Calibrate VR ↔ robot alignment

This is **required** before first use — otherwise the robot moves in the wrong
direction. Run with the arm driver active and Quest connected:

```bash
ros2 run nero_vr_teleop calibrate_vr -- --side right
```

Follow the on-screen prompts. The script saves `~/nero_vr_R_align_right.npy`
which is loaded automatically next teleop session.

### 3. Launch VR teleop

```bash
# Single arm (right), Cartesian mode
ros2 launch nero_vr_teleop vr_teleop.launch.py

# With IK
ros2 launch nero_vr_teleop vr_teleop.launch.py use_ik:=true

# Dual-arm + soft hand
ros2 launch nero_vr_teleop vr_teleop.launch.py \
    enable_right:=true enable_left:=true \
    right_namespace:=right left_namespace:=left
```

---

## Controller Mapping

### Arm control (always active while trigger held)

| Input | Action |
|---|---|
| **Trigger** (hold) | Enable teleop (deadman switch) |
| **Move controller** | Robot end-effector follows delta (position + rotation) |

### Soft hand (deadman mode only)

| Right controller | Left controller | Action |
|---|---|---|
| **A** (hold) | **X** (hold) | Execute current gesture (10 steps, 150ms interval) |
| **B** | **Y** | Deflate → open pose |
| **Right stick L/R** | **Left stick L/R** | Switch to next/previous gesture (only when hand is open) |

---

## Launch Parameters

| Parameter | Default | Description |
|---|---|---|
| `quest_ip` | `10.157.71.173` | Quest 3 IP (for logging only; UDP listens on `0.0.0.0`) |
| `right_hand_port` | `8087` | Right controller pose UDP port |
| `left_hand_port` | `8110` | Left controller pose UDP port |
| `button_port` | `8095` | Shared button/event UDP port |
| `pos_scale` | `0.3` | Position sensitivity (controller m → robot m) |
| `rot_scale` | `1.0` | Rotation sensitivity |
| `max_step_pos` | `0.10` | Safety clamp per frame (m) |
| `use_ik` | `false` | Enable joint-space IK control |
| `enable_pose_following` | `true` | IK tracks both position and orientation |
| `relative_mode` | `true` | Incremental control (recommended) |
| `deadman_trigger` | `true` | Trigger must be held to move |
| `enable_right` | `true` | Enable right arm operator |
| `enable_left` | `false` | Enable left arm operator |
| `soft_hand_enabled` | `true` | Enable soft pneumatic hand |
| `soft_hand_side` | `right` | Which side drives the hand (`right`/`left`/`both`) |
| `soft_hand_hand_id` | `-1` | Hand ID (-1 = auto: right→1, left→0) |
| `soft_hand_cmd_topic` | `control/soft_hand_cmd` | Soft hand command topic |
| `soft_hand_deflate_servos` | `[30, 30]` | Servo angles for open/deflated position |

---

## Topic Interface

### Subscribed (by `NeroController`)

| Topic | Type | Purpose |
|---|---|---|
| `{ns}/feedback/tcp_pose` | `geometry_msgs/PoseStamped` | Current TCP Cartesian pose |
| `{ns}/feedback/joint_states` | `sensor_msgs/JointState` | Current joint angles (IK seed) |

### Published (by `NeroController`)

| Topic | Type | Purpose |
|---|---|---|
| `{ns}/control/move_p` | `geometry_msgs/PoseStamped` | Cartesian target (position + axis-angle) |
| `{ns}/control/move_js` | `sensor_msgs/JointState` | Joint-space target (7 angles) |
| `control/soft_hand_cmd` | `std_msgs/String` | Soft hand serial command |

### Calibration files

| File | Purpose |
|---|---|
| `~/nero_vr_R_align_{side}.npy` | 3×3 rotation alignment (saved by `calibrate_vr`) |
| `~/nero_vr_vr_to_base_{side}.npy` | 4×4 full transform (backup, for absolute mode) |

---

## Directory Structure

```
nero_vr_teleop/
├── launch/vr_teleop.launch.py      # Entry point — all tunable parameters
├── nero_vr_teleop/
│   ├── dual_teleop.py              # ROS2 node: spawns 1-2 NeroArmOperator threads
│   ├── nero_operator.py            # Core teleop loop + soft hand state machine
│   ├── nero_controller.py          # ROS2 adapter: feedback subs + command pubs
│   ├── nero_ik_pink.py             # 7-DOF IK (Pinocchio + Pink)
│   ├── quest_parser.py             # UDP packet parser (pose, button, event, stick)
│   ├── filter.py                   # Low-pass filter (deprecated in incremental mode)
│   ├── calibrate_vr.py             # Interactive VR↔robot calibration
│   ├── calibration_helper.py       # Offline calibration estimate (no Quest needed)
│   ├── vr_connection_test.py       # UDP connectivity diagnostic
│   ├── test_receiver.py            # Standalone UDP monitor (no ROS2)
│   └── test_pose_directions.py     # Rotvec direction tester
├── openteach_core/                 # Base classes + utilities (Component, Timer, Vectors)
├── scripts/
│   ├── pc_discovery_broadcaster.py # UDP broadcast for Quest IP discovery
│   └── vr_pose_monitor.py          # Real-time 6DOF pose terminal display
├── legacy/                         # Deprecated IK + one-shot test scripts
├── package.xml
├── setup.py
└── README.md
```

---

## Troubleshooting

### Robot doesn't move

1. Is `agx_arm_ctrl` running? Check `/feedback/tcp_pose`:
   ```bash
   ros2 topic echo /feedback/tcp_pose
   ```
2. Is Quest 3 sending UDP? Run `test_vr_connection`.
3. Is the deadman trigger held? Check the launch output for `PAUSED`.

### Robot moves in wrong direction

Run calibration: `ros2 run nero_vr_teleop calibrate_vr -- --side right`
This generates `~/nero_vr_R_align_right.npy`. Check the launch log for
"Loaded R_align".

### IK fails at startup

Set `NERO_URDF_PATH` if the URDF isn't found:
```bash
export NERO_URDF_PATH=/path/to/agx_arm_ros/src/agx_arm_description/agx_arm_urdf/nero/urdf/nero_description.urdf
```

### Stuttering / laggy motion

This is nearly always a **network issue** (UDP packet loss), not a code bug:
- Quest 3 and PC must be on the same **5 GHz Wi-Fi**
- PC should use wired Ethernet to the router
- Minimize other Wi-Fi traffic during teleop

### Soft hand doesn't respond

1. Is the serial bridge running? `python3 ~/time_control/soft_hand_bridge.py --port /dev/ttyACM0 --baud 115200`
2. Does `~/time_control/gestures.json` exist with side-suffixed gestures?
3. Check launch output for "Soft hand ENABLED" or error messages.

---

## License

MIT
