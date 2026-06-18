"""
IK solver for Nero 7-DOF arm.

Uses verified DH parameters for FK and scipy.optimize.least_squares for IK.
Critical: seed continuity to avoid 7-DOF solution-family jumping.
"""
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares


# ============================================================================
# DH Parameters (Modified DH / Craig Convention)
# Verified against firmware: position error < 0.02 mm
# ============================================================================
DH_TABLE = [
    # (a_{i-1}, alpha_{i-1}, d_i, theta_offset)
    (0.0, 0.0, 0.138, 0.0),
    (0.0, np.pi / 2, 0.0, np.pi),
    (0.0, np.pi / 2, 0.31, np.pi),
    (0.0, np.pi / 2, 0.0, np.pi),
    (0.0, np.pi / 2, 0.27001, np.pi / 2),
    (0.0, np.pi / 2, 0.0, np.pi / 2),
    (0.0, np.pi / 2, 0.0235, 0.0),
]

# Joint limits from URDF (verified)
JOINT_LIMITS = np.array([
    [-2.70526, 2.70526],
    [-1.74, 1.74],
    [-2.75, 2.75],
    [-1.01, 2.14],
    [-2.75, 2.75],
    [-0.73, 0.95],
    [-1.5707963, 1.5707963],
])

JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]


def _dh_transform(a, alpha, d, theta):
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    return np.array([
        [ct, -st, 0, a],
        [st * ca, ct * ca, -sa, -sa * d],
        [st * sa, ct * sa, ca, ca * d],
        [0, 0, 0, 1],
    ], dtype=np.float64)


def forward_kinematics(q_joints):
    """FK: 7 joint angles (rad) → 4x4 homogeneous matrix."""
    T = np.eye(4)
    for i, (a, alpha, d, theta_offset) in enumerate(DH_TABLE):
        theta = q_joints[i] + theta_offset
        T = T @ _dh_transform(a, alpha, d, theta)
    return T


def inverse_kinematics(
    target_position,
    target_rotation=None,
    q_seed=None,
    pos_weight=1.0,
    rot_weight=0.3,
    max_nfev=1000,
    pos_tol=0.010,
    rot_tol=0.262,  # ~15 deg
):
    """
    Numerical IK using scipy.optimize.least_squares.

    Args:
        target_position: [x, y, z] in meters
        target_rotation: 3x3 rotation matrix, or None for position-only
        q_seed: initial guess (rad). MUST be continuous across calls.
        pos_weight: position residual weight
        rot_weight: rotation residual weight
        max_nfev: max function evaluations
        pos_tol: position convergence tolerance (meters)
        rot_tol: rotation convergence tolerance (rad)

    Returns:
        (q_solution, info_dict) or (None, error_dict) if failed
    """
    if q_seed is None:
        q_seed = np.zeros(7)

    def residual(q):
        T = forward_kinematics(q)
        err_pos = (target_position - T[:3, 3]) * pos_weight
        # Null-space: prefer minimum joint motion from seed (prevents 7-DOF jumping)
        err_null = (q - q_seed) * 0.05
        if target_rotation is None:
            return np.concatenate([err_pos, err_null])
        try:
            R_err = target_rotation @ T[:3, :3].T
            err_rot = Rotation.from_matrix(R_err, check=False).as_rotvec() * rot_weight
        except Exception:
            err_rot = np.array([10.0, 10.0, 10.0]) * rot_weight
        return np.concatenate([err_pos, err_rot, err_null])

    # Clamp seed to bounds (TRF requires feasible x0)
    q_seed = np.clip(q_seed, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])

    try:
        result = least_squares(
            residual,
            q_seed,
            method="trf",
            bounds=(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1]),
            ftol=1e-8,
            xtol=1e-8,
            gtol=1e-8,
            max_nfev=max_nfev,
        )
    except Exception as e:
        import traceback
        return None, {
            "error": str(e),
            "traceback": traceback.format_exc(),
            "nfev": 0,
            "reason": f"least_squares crashed: {e}",
        }

    q_sol = result.x

    # Verify accuracy
    T_check = forward_kinematics(q_sol)
    pos_err = np.linalg.norm(T_check[:3, 3] - target_position)
    if target_rotation is not None:
        R_err = target_rotation @ T_check[:3, :3].T
        rot_err = np.linalg.norm(Rotation.from_matrix(R_err).as_rotvec())
    else:
        rot_err = 0.0

    info = {
        "success": result.success,
        "cost": result.cost,
        "nfev": result.nfev,
        "pos_err": pos_err,
        "rot_err": rot_err,
    }

    # Accept if position error is within tolerance
    if pos_err > pos_tol:
        info["reason"] = f"pos_err {pos_err*1000:.2f}mm > tol {pos_tol*1000:.2f}mm"
        return None, info

    if target_rotation is not None and rot_err > rot_tol:
        info["reason"] = f"rot_err {np.degrees(rot_err):.3f}deg > tol {np.degrees(rot_tol):.3f}deg"
        return None, info

    return q_sol, info
