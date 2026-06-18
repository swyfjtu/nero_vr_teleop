#!/usr/bin/env python3
"""
Diagnose why IK failed previously.

Tests multiple aspects:
1. FK self-consistency: q -> FK -> IK -> q' (should return to ~q)
2. Compare ikpy built-in IK vs scipy least_squares
3. Solution continuity: small target changes -> small q changes?
4. Multiple seeds: does different seed converge to different solution families?
5. 7-DOF null-space behavior
6. Position-only vs position+orientation IK

Usage:
    cd ~/agx_arm_ws
    source install/setup.bash
    python3 src/nero_vr_teleop/scripts/diagnose_ik.py
"""
import os
import sys
import time
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

sys.path.insert(0, os.path.expanduser("~/agx_arm_ws/src/nero_vr_teleop"))
from nero_vr_teleop.nero_ik import NeroIK, JOINT_LIMITS, JOINT_NAMES


np.set_printoptions(precision=4, suppress=True)


def q_deg(q):
    return np.degrees(q).round(1)


def ik_scipy(ik: NeroIK, target_pos, target_rot=None, q_seed=None,
             pos_only=False, max_nfev=300, verbose=False):
    """Run scipy IK with detailed diagnostics."""
    if q_seed is None:
        q_seed = np.zeros(7)

    def residual(q):
        T = ik.forward_kinematics(q)
        err_pos = target_pos - T[:3, 3]
        if pos_only or target_rot is None:
            return err_pos
        R_current = T[:3, :3]
        R_err = target_rot @ R_current.T
        err_rot = Rotation.from_matrix(R_err).as_rotvec()
        return np.concatenate([err_pos, 0.3 * err_rot])

    t0 = time.time()
    try:
        result = least_squares(
            residual,
            q_seed,
            method="trf",
            bounds=(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1]),
            ftol=1e-9,
            xtol=1e-9,
            max_nfev=max_nfev,
            verbose=2 if verbose else 0,
        )
    except Exception as e:
        return None, f"Exception: {e}"

    elapsed = time.time() - t0
    q_sol = result.x

    # Verify
    T_check = ik.forward_kinematics(q_sol)
    pos_err = np.linalg.norm(T_check[:3, 3] - target_pos)
    if target_rot is not None:
        R_err = target_rot @ T_check[:3, :3].T
        rot_err = np.linalg.norm(Rotation.from_matrix(R_err).as_rotvec())
    else:
        rot_err = None

    info = {
        "success": result.success,
        "cost": result.cost,
        "nfev": result.nfev,
        "time_ms": elapsed * 1000,
        "pos_err_mm": pos_err * 1000,
        "rot_err_deg": np.degrees(rot_err) if rot_err is not None else None,
        "q_sol": q_sol,
        "q_seed": q_seed,
    }
    return q_sol, info


def ik_ikpy_builtin(ik: NeroIK, target_pos, target_rot=None, q_seed=None):
    """Run ikpy's built-in inverse_kinematics."""
    q_full_seed = ik._q_to_full(q_seed if q_seed is not None else np.zeros(7))

    t0 = time.time()
    try:
        if target_rot is not None:
            q_full = ik.chain.inverse_kinematics(
                target_position=target_pos,
                target_orientation=target_rot,
                orientation_mode="all",
                initial_position=q_full_seed,
            )
        else:
            q_full = ik.chain.inverse_kinematics(
                target_position=target_pos,
                initial_position=q_full_seed,
            )
    except Exception as e:
        return None, f"Exception: {e}"

    elapsed = time.time() - t0
    q_sol = np.array([q_full[i] for i in ik.joint_indices])

    # Verify
    T_check = ik.forward_kinematics(q_sol)
    pos_err = np.linalg.norm(T_check[:3, 3] - target_pos)
    if target_rot is not None:
        R_err = target_rot @ T_check[:3, :3].T
        rot_err = np.linalg.norm(Rotation.from_matrix(R_err).as_rotvec())
    else:
        rot_err = None

    info = {
        "success": True,  # ikpy always returns something
        "time_ms": elapsed * 1000,
        "pos_err_mm": pos_err * 1000,
        "rot_err_deg": np.degrees(rot_err) if rot_err is not None else None,
        "q_sol": q_sol,
        "q_seed": q_seed if q_seed is not None else np.zeros(7),
    }
    return q_sol, info


def test_fk_self_consistency(ik: NeroIK, n_tests=10):
    """Test 1: q -> FK -> IK -> q'. Should return close to original q."""
    print("=" * 70)
    print("TEST 1: FK Self-Consistency (q -> FK -> IK -> q')")
    print("=" * 70)

    rng = np.random.RandomState(42)
    success_count = 0
    total_pos_err = []
    total_q_diff = []

    for i in range(n_tests):
        # Random joint angles within limits
        q_true = rng.uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])

        # FK
        T = ik.forward_kinematics(q_true)
        p_target = T[:3, 3]
        R_target = T[:3, :3]

        # IK with same q as seed (best case)
        q_sol, info = ik_scipy(ik, p_target, R_target, q_seed=q_true.copy())

        if q_sol is None:
            print(f"  Test {i+1}: FAILED (IK returned None)")
            print(f"    q_true = {q_deg(q_true)}")
            continue

        q_diff = np.linalg.norm(q_sol - q_true)
        pos_err = info["pos_err_mm"]
        total_pos_err.append(pos_err)
        total_q_diff.append(q_diff)

        status = "OK" if pos_err < 20 and q_diff < 0.1 else "WARN"
        if status == "WARN" or i < 3:
            print(f"  Test {i+1}: {status}")
            print(f"    q_true    = {q_deg(q_true)}")
            print(f"    q_sol     = {q_deg(q_sol)}")
            print(f"    q_diff    = {q_diff:.4f} rad ({np.degrees(q_diff):.2f} deg)")
            print(f"    pos_err   = {pos_err:.2f} mm")
            print(f"    rot_err   = {info['rot_err_deg']:.4f} deg")
            print(f"    nfev      = {info['nfev']}, time = {info['time_ms']:.1f} ms")

        if pos_err < 20:
            success_count += 1

    print(f"\n  Summary: {success_count}/{n_tests} converged")
    if total_pos_err:
        print(f"  Pos err:  mean={np.mean(total_pos_err):.2f} mm, max={np.max(total_pos_err):.2f} mm")
        print(f"  q diff:   mean={np.mean(total_q_diff):.4f} rad, max={np.max(total_q_diff):.4f} rad")
    print()


def test_ikpy_vs_scipy(ik: NeroIK, n_tests=10):
    """Test 2: Compare ikpy built-in IK vs scipy least_squares."""
    print("=" * 70)
    print("TEST 2: ikpy built-in IK vs scipy least_squares")
    print("=" * 70)

    rng = np.random.RandomState(123)

    for i in range(n_tests):
        q_true = rng.uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
        T = ik.forward_kinematics(q_true)
        p_target = T[:3, 3]
        R_target = T[:3, :3]

        # ikpy built-in
        q_ikpy, info_ikpy = ik_ikpy_builtin(ik, p_target, R_target, q_seed=q_true.copy())

        # scipy
        q_scipy, info_scipy = ik_scipy(ik, p_target, R_target, q_seed=q_true.copy())

        print(f"\n  Test {i+1}:")
        print(f"    q_true = {q_deg(q_true)}")

        if q_ikpy is not None:
            print(f"    ikpy:   pos_err={info_ikpy['pos_err_mm']:.2f} mm, "
                  f"rot_err={info_ikpy['rot_err_deg']:.4f} deg, "
                  f"time={info_ikpy['time_ms']:.1f} ms")
            print(f"            q_diff={np.linalg.norm(q_ikpy - q_true):.4f} rad")
        else:
            print(f"    ikpy:   FAILED")

        if q_scipy is not None:
            print(f"    scipy:  pos_err={info_scipy['pos_err_mm']:.2f} mm, "
                  f"rot_err={info_scipy['rot_err_deg']:.4f} deg, "
                  f"time={info_scipy['time_ms']:.1f} ms, nfev={info_scipy['nfev']}")
            print(f"            q_diff={np.linalg.norm(q_scipy - q_true):.4f} rad")
        else:
            print(f"    scipy:  FAILED")
    print()


def test_continuity(ik: NeroIK):
    """Test 3: Small target changes should give small q changes."""
    print("=" * 70)
    print("TEST 3: Solution Continuity")
    print("=" * 70)

    # Start from a known configuration
    q0 = np.array([0.0, -0.5, 0.5, -0.5, 0.0, 0.0, 0.0])
    T0 = ik.forward_kinematics(q0)
    p0 = T0[:3, 3]
    R0 = T0[:3, :3]

    # Small perturbations in position
    deltas = [0.001, 0.005, 0.01, 0.02, 0.05]  # meters

    print(f"  Base: q0 = {q_deg(q0)}, p0 = {p0.round(4)}")
    print()

    for delta in deltas:
        p_target = p0 + np.array([delta, 0, 0])
        q_prev = q0.copy()

        q_sol, info = ik_scipy(ik, p_target, R0, q_seed=q_prev.copy())
        if q_sol is None:
            print(f"  delta={delta*1000:.1f} mm: FAILED")
            continue

        q_diff = np.linalg.norm(q_sol - q_prev)
        print(f"  delta={delta*1000:.1f} mm: q_diff={q_diff:.4f} rad ({np.degrees(q_diff):.2f} deg), "
              f"pos_err={info['pos_err_mm']:.2f} mm")
        print(f"         q_sol = {q_deg(q_sol)}")
    print()


def test_seed_sensitivity(ik: NeroIK):
    """Test 4: Different seeds converge to different solutions?"""
    print("=" * 70)
    print("TEST 4: Seed Sensitivity (Multiple Seeds for Same Target)")
    print("=" * 70)

    # Pick a target
    q_true = np.array([0.5, -0.3, 0.2, -0.4, 0.1, -0.1, 0.0])
    T = ik.forward_kinematics(q_true)
    p_target = T[:3, 3]
    R_target = T[:3, :3]

    print(f"  Target from q_true = {q_deg(q_true)}")
    print(f"  Target pos = {p_target.round(4)}")
    print()

    seeds = [
        ("q_true", q_true.copy()),
        ("zeros", np.zeros(7)),
        ("mid", (JOINT_LIMITS[:, 0] + JOINT_LIMITS[:, 1]) / 2),
        ("random1", np.random.RandomState(1).uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])),
        ("random2", np.random.RandomState(2).uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])),
    ]

    solutions = []
    for name, seed in seeds:
        q_sol, info = ik_scipy(ik, p_target, R_target, q_seed=seed.copy())
        if q_sol is not None:
            solutions.append((name, q_sol, info))
            print(f"  Seed '{name}': pos_err={info['pos_err_mm']:.2f} mm, "
                  f"q_diff_from_true={np.linalg.norm(q_sol - q_true):.4f} rad")
            print(f"           q = {q_deg(q_sol)}")
        else:
            print(f"  Seed '{name}': FAILED")

    # Check if solutions are in different families
    if len(solutions) > 1:
        print(f"\n  Pairwise q differences between solutions:")
        for i in range(len(solutions)):
            for j in range(i+1, len(solutions)):
                name_i, q_i, _ = solutions[i]
                name_j, q_j, _ = solutions[j]
                diff = np.linalg.norm(q_i - q_j)
                print(f"    {name_i} vs {name_j}: {diff:.4f} rad ({np.degrees(diff):.1f} deg)")
    print()


def test_position_only(ik: NeroIK):
    """Test 5: Position-only IK (no orientation constraint)."""
    print("=" * 70)
    print("TEST 5: Position-Only IK")
    print("=" * 70)

    q_true = np.array([0.5, -0.3, 0.2, -0.4, 0.1, -0.1, 0.0])
    T = ik.forward_kinematics(q_true)
    p_target = T[:3, 3]

    print(f"  Target pos = {p_target.round(4)}")
    print(f"  True q = {q_deg(q_true)}")
    print()

    q_sol, info = ik_scipy(ik, p_target, target_rot=None, q_seed=q_true.copy(), pos_only=True)
    if q_sol is not None:
        print(f"  Solution: pos_err={info['pos_err_mm']:.2f} mm")
        print(f"            q = {q_deg(q_sol)}")
        print(f"            q_diff_from_true = {np.linalg.norm(q_sol - q_true):.4f} rad")
    else:
        print(f"  FAILED")
    print()


def test_far_targets(ik: NeroIK):
    """Test 6: Targets far from seed."""
    print("=" * 70)
    print("TEST 6: Far Targets (seed at zero, target at workspace edge)")
    print("=" * 70)

    # Some reachable positions based on arm geometry
    test_targets = [
        ("forward", np.array([0.4, 0.0, 0.3])),
        ("up", np.array([0.0, 0.0, 0.6])),
        ("side", np.array([0.0, 0.3, 0.3])),
        ("reachable1", np.array([0.2, 0.2, 0.4])),
    ]

    for name, p_target in test_targets:
        q_sol, info = ik_scipy(ik, p_target, target_rot=None, q_seed=np.zeros(7), pos_only=True)
        if q_sol is not None:
            T_check = ik.forward_kinematics(q_sol)
            print(f"  {name}: p_target={p_target.round(3)}, "
                  f"p_reached={T_check[:3, 3].round(3)}, "
                  f"pos_err={info['pos_err_mm']:.2f} mm, "
                  f"nfev={info['nfev']}")
        else:
            print(f"  {name}: p_target={p_target.round(3)}, FAILED")
    print()


def main():
    print("IK Diagnosis for Nero 7-DOF Arm")
    print("=" * 70)
    print()

    ik = NeroIK()
    print(f"Loaded URDF: {ik.chain.name}")
    print(f"Chain links: {len(ik.chain.links)}")
    print(f"Joint indices in chain: {ik.joint_indices}")
    print()

    test_fk_self_consistency(ik, n_tests=20)
    test_ikpy_vs_scipy(ik, n_tests=5)
    test_continuity(ik)
    test_seed_sensitivity(ik)
    test_position_only(ik)
    test_far_targets(ik)

    print("=" * 70)
    print("DIAGNOSIS COMPLETE")
    print("=" * 70)


if __name__ == "__main__":
    main()
