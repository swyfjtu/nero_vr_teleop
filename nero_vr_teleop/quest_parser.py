"""
Parser for Quest 3 controller pose data from custom Unity App.

Data formats:
    right:px,py,pz,qx,qy,qz,qw
    left:px,py,pz,qx,qy,qz,qw
    btn:rTrig,lTrig,rGrip,lGrip,btnA,btnX,btnB,btnY   (btnB/btnY optional, older app omits them)
    stick:rx,ry,lx,ly
    event:right_trigger_press
    event:left_trigger_press
    event:right_grip_press
    event:left_grip_press
    event:button_a_press
    event:button_b_press
    event:button_x_press
    event:button_y_press

Position in meters, quaternion [x, y, z, w].
"""
import numpy as np
from scipy.spatial.transform import Rotation


def parse_controller_pose(raw_text: str) -> tuple:
    """Parse 'right:px,py,pz,qx,qy,qz,qw' into (side, position, quaternion).

    Returns:
        (side: str, pos: np.ndarray[3], quat: np.ndarray[4]) or None if invalid.
    """
    raw_text = raw_text.strip()
    if not raw_text:
        return None

    # Handle legacy hand-tracking format (from Open-Teach prebuilt APK)
    if raw_text.startswith("absolute:"):
        # Legacy fallback: parse first bone as approximate position
        try:
            body = raw_text[len("absolute:"):].rstrip(":")
            first_point = body.split("|")[0]
            coords = [float(x) for x in first_point.split(",")]
            pos = np.array(coords[:3], dtype=np.float64)
            return ("right", pos, np.array([0, 0, 0, 1], dtype=np.float64))
        except Exception:
            return None

    # New controller format: side:px,py,pz,qx,qy,qz,qw
    if ":" not in raw_text:
        return None

    side, rest = raw_text.split(":", 1)
    side = side.strip().lower()
    if side not in ("right", "left"):
        return None

    parts = rest.split(",")
    if len(parts) < 7:
        return None

    try:
        nums = [float(p.strip()) for p in parts[:7]]
        pos = np.array(nums[0:3], dtype=np.float64)
        quat = np.array(nums[3:7], dtype=np.float64)
        return (side, pos, quat)
    except ValueError:
        return None


def parse_button_state(raw_text: str) -> dict:
    """Parse button state packet into a dict.

    Format (newest app, 8 fields):
        btn:rTrig,lTrig,rGrip,lGrip,btnA,btnX,btnB,btnY
    Legacy formats (6 or 7 fields) are still accepted; missing buttons default to False.
    """
    raw_text = raw_text.strip()
    if not raw_text.startswith("btn:"):
        return {}
    try:
        parts = raw_text[4:].split(",")
        if len(parts) < 6:
            return {}
        vals = [int(p.strip()) for p in parts[:8]]
        # pad to 8 so older 6/7-field packets keep working
        if len(vals) < 8:
            vals += [0] * (8 - len(vals))
        return {
            "right_trigger": bool(vals[0]),
            "left_trigger": bool(vals[1]),
            "right_grip": bool(vals[2]),
            "left_grip": bool(vals[3]),
            "button_a": bool(vals[4]),
            "button_x": bool(vals[5]),
            "button_b": bool(vals[6]),  # right controller B (secondaryButton)
            "button_y": bool(vals[7]),  # left controller Y (tertiaryButton)
        }
    except Exception:
        return {}


def parse_event(raw_text: str) -> str:
    """Parse 'event:xxx' and return event name, or empty string."""
    raw_text = raw_text.strip()
    if raw_text.startswith("event:"):
        return raw_text[6:].strip()
    return ""


def parse_stick_state(raw_text: str) -> dict:
    """Parse continuous stick axis packet into a dict.

    Format:
        stick:rx,ry,lx,ly

    Returns:
        {"right_stick_x": float, "right_stick_y": float,
         "left_stick_x": float, "left_stick_y": float}
        or {} if invalid.
    """
    raw_text = raw_text.strip()
    if not raw_text.startswith("stick:"):
        return {}
    try:
        parts = raw_text[6:].split(",")
        if len(parts) < 4:
            return {}
        vals = [float(p.strip()) for p in parts[:4]]
        return {
            "right_stick_x": vals[0],
            "right_stick_y": vals[1],
            "left_stick_x": vals[2],
            "left_stick_y": vals[3],
        }
    except Exception:
        return {}


def controller_to_homogeneous(raw_text: str) -> tuple:
    """Convert raw controller text to 4x4 homogeneous matrix.

    Returns:
        (side: str, T: np.ndarray[4,4]) or None.
    """
    parsed = parse_controller_pose(raw_text)
    if parsed is None:
        return None
    side, pos, quat = parsed
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(quat).as_matrix()
    T[:3, 3] = pos
    return side, T
