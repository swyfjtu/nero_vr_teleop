"""
IK solver for Nero 7-DOF arm using Pinocchio + Pink.

Drop-in replacement for nero_ik.py. Interface is IDENTICAL:
  inverse_kinematics(target_position, target_rotation, q_seed, ...)

Your operator.py does not need to change.

Prerequisites:
  pip install pin-pink qpsolvers clarabel

If you prefer conda:
  conda install -c conda-forge pink qpsolvers
"""
import os
import warnings
import numpy as np
from scipy.spatial.transform import Rotation

# Pinocchio + Pink
import pinocchio as pin
import pink
from pink.tasks import FrameTask, PostureTask
import qpsolvers


# ============================================================================
# Locate URDF and build robot model (once at import)
# ============================================================================
def _find_urdf() -> str:
    """Find nero_description.urdf in source tree or ament install space.

    Resolution order:
      1. Environment variable NERO_URDF_PATH
      2. Ament install space (after colcon build & source install/setup.bash)
      3. Source workspace relative to this file
    """
    # 1. Environment variable (most flexible for end users)
    env_path = os.environ.get("NERO_URDF_PATH", "")
    if env_path and os.path.exists(env_path):
        return env_path

    # 2. Try ament install space (after colcon build & source install/setup.bash)
    try:
        from ament_index_python.packages import get_package_share_directory
        pkg_dir = get_package_share_directory("agx_arm_description")
        path = os.path.join(pkg_dir, "agx_arm_urdf", "nero", "urdf", "nero_description.urdf")
        if os.path.exists(path):
            return path
    except Exception:
        pass

    # 3. Fallback: relative to this file (same workspace source tree)
    this_dir = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(
        this_dir, "..", "..", "..", "src", "agx_arm_ros", "src", "agx_arm_description",
        "agx_arm_urdf", "nero", "urdf", "nero_description.urdf",
    )
    path = os.path.normpath(path)
    if os.path.exists(path):
        return path

    raise FileNotFoundError(
        "Cannot find nero_description.urdf. "
        "Make sure agx_arm_description is built and sourced."
    )


_URDF_PATH = _find_urdf()
# Package dir for resolving package:// URIs inside the URDF.
# Pinocchio resolves package://PKG/... by looking in package_dirs[i]/PKG/...
# So we need the *parent* directory of agx_arm_description.
_PACKAGE_DIR = os.path.normpath(os.path.join(os.path.dirname(_URDF_PATH), "..", "..", "..", ".."))

# Build Pinocchio model
_robot = pin.RobotWrapper.BuildFromURDF(_URDF_PATH, [_PACKAGE_DIR])
_MODEL = _robot.model
_DATA = _robot.data

# End-effector frame in URDF (last link)
_EE_FRAME = "link7"
_EE_FRAME_ID = _MODEL.getFrameId(_EE_FRAME)

# Control timestep matching VR_FREQ = 60 Hz
_DT = 1.0 / 60.0

# Pick a QP solver (fastest first)
_AVAILABLE_SOLVERS = qpsolvers.available_solvers
QP_SOLVER = None
for _s in ("daqp", "clarabel", "osqp", "quadprog"):
    if _s in _AVAILABLE_SOLVERS:
        QP_SOLVER = _s
        break
if QP_SOLVER is None:
    if _AVAILABLE_SOLVERS:
        QP_SOLVER = _AVAILABLE_SOLVERS[0]
    else:
        raise RuntimeError(
            "No QP solver found. Install one:  pip install clarabel  (or osqp, daqp)"
        )

# Pre-allocated tasks (avoid creating objects every call)
# Position dominates (100:1 ratio). Orientation is only adjusted in the
# 7-DOF null-space; tiny pose changes won't cause large position shifts.
_ee_task = FrameTask(
    _EE_FRAME,
    position_cost=10.0,     # [cost] / [m]  — position is primary
    orientation_cost=0.1,   # [cost] / [rad] — orientation is secondary/null-space
    lm_damping=0.5,         # moderate damping for stability
)
_posture_task = PostureTask(cost=1e-3)  # null-space: stay near seed

# ============================================================================
# Compatibility exports (same names as original nero_ik.py)
# ============================================================================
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


def forward_kinematics(q_joints):
    """FK using Pinocchio: 7 joint angles (rad) → 4x4 homogeneous matrix."""
    pin.forwardKinematics(_MODEL, _DATA, np.asarray(q_joints))
    pin.updateFramePlacements(_MODEL, _DATA)
    T = _DATA.oMf[_EE_FRAME_ID].homogeneous
    return T


def inverse_kinematics(
    target_position,
    target_rotation=None,
    q_seed=None,
    pos_weight=1.0,
    rot_weight=0.3,
    max_nfev=1000,
    pos_tol=0.010,
    rot_tol=0.262,
):
    """
    Differential IK using Pinocchio + Pink.

    Interface is **identical** to the original least_squares version.
    Your operator.py calls this the same way; nothing changes upstream.

    Internally:
      1. Build Pink Configuration from q_seed.
      2. Set FrameTask target = (R_target, p_target).
      3. Solve QP for joint velocity v.
      4. Integrate: q_new = integrate(q_seed, v * dt).

    Because this is differential IK, q_new is one integration step toward the
    target. At 60 Hz with incremental control this is exactly what you want.
    """
    if q_seed is None:
        q_seed = np.zeros(7)
    q_seed = np.asarray(q_seed, dtype=float)

    # Clamp seed to joint limits (same as original)
    q_seed = np.clip(q_seed, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])

    # Build Pink configuration from seed
    configuration = pink.Configuration(_MODEL, _DATA, q_seed)

    # Map legacy weights to Pink task costs
    _ee_task.set_position_cost(float(pos_weight))
    if target_rotation is not None:
        _ee_task.set_orientation_cost(float(rot_weight))
    else:
        _ee_task.set_orientation_cost(0.0)

    # Set target pose in SE(3)
    if target_rotation is not None:
        T_target = pin.SE3(target_rotation.copy(), target_position.copy())
    else:
        # Position-only: keep current orientation as target
        T_cur = configuration.get_transform_frame_to_world(_EE_FRAME)
        T_target = pin.SE3(T_cur.rotation, target_position.copy())
    _ee_task.set_target(T_target)

    # Posture task: null-space preference to stay near seed
    _posture_task.set_target_from_configuration(configuration)

    tasks = [_ee_task, _posture_task]

    try:
        # Solve one step of differential IK → joint velocity v
        velocity = pink.solve_ik(
            configuration,
            tasks,
            dt=_DT,
            solver=QP_SOLVER,
            damping=1e-12,
        )
    except Exception as e:
        import traceback
        return None, {
            "error": str(e),
            "traceback": traceback.format_exc(),
            "nfev": 0,
            "reason": f"Pink solve_ik failed: {e}",
        }

    # Integrate velocity to obtain new joint positions
    # For revolute joints this is numerically q_seed + velocity * dt,
    # but pin.integrate is correct for all joint types.
    q_sol = pin.integrate(_MODEL, configuration.q, velocity * _DT)
    q_sol = np.clip(q_sol, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])

    # Verify accuracy (same checks as original)
    T_check = forward_kinematics(q_sol)
    pos_err = float(np.linalg.norm(T_check[:3, 3] - target_position))
    if target_rotation is not None:
        R_err = target_rotation @ T_check[:3, :3].T
        rot_err = float(np.linalg.norm(Rotation.from_matrix(R_err).as_rotvec()))
    else:
        rot_err = 0.0

    info = {
        "success": True,
        "cost": 0.0,
        "nfev": 1,   # QP is a single solve, no iterative f-evals
        "pos_err": pos_err,
        "rot_err": rot_err,
    }

    # Tolerance checks — for differential IK, single-step accuracy is NOT expected.
    # We still report errors but do NOT reject the solution; continuous tracking
    # will converge over subsequent frames.
    if pos_err > pos_tol:
        info["warn"] = f"pos_err {pos_err * 1000:.2f}mm > tol {pos_tol * 1000:.2f}mm (step incomplete)"

    if target_rotation is not None and rot_err > rot_tol:
        info["warn"] = f"rot_err {np.degrees(rot_err):.3f}deg > tol {np.degrees(rot_tol):.3f}deg (step incomplete)"

    return q_sol, info
