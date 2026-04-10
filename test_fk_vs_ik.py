#!/usr/bin/env python3
"""
FK vs IK evaluation script.

Compares the FK (direct mapping) and IK (Jacobian solving) retargeting methods
by analyzing the pre-generated pkl files.

Metrics:
1. Wrist position difference (FK vs IK in task space)
2. Joint angle difference
3. Smoothness (joint velocity / jerk)
"""

import pickle
import numpy as np
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent / "src" / "openarmx_shadow"))

import mujoco
from openarm_ik.config import get_robot_xml

SMPL_DATA_DIR = Path(__file__).parent.parent / "smpl_data_2_eric"
ROBOT = "openarmx"


def compute_wrist_positions(qpos_seq: np.ndarray, robot: str = ROBOT) -> tuple:
    """Apply FK in MuJoCo to get wrist positions from joint angles."""
    model = mujoco.MjModel.from_xml_path(get_robot_xml(robot))
    data = mujoco.MjData(model)

    left_wrist_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "openarmx_left_link7")
    right_wrist_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "openarmx_right_link7")

    T = qpos_seq.shape[0]
    left_pos = np.zeros((T, 3))
    right_pos = np.zeros((T, 3))

    for i in range(T):
        data.qpos[:] = qpos_seq[i]
        mujoco.mj_forward(model, data)
        left_pos[i] = data.xpos[left_wrist_id].copy()
        right_pos[i] = data.xpos[right_wrist_id].copy()

    return left_pos, right_pos


def compute_smoothness(qpos_seq: np.ndarray, fps: float = 30.0) -> dict:
    """Compute smoothness metrics: velocity and jerk."""
    dt = 1.0 / fps
    vel = np.diff(qpos_seq, axis=0) / dt
    acc = np.diff(vel, axis=0) / dt
    jerk = np.diff(acc, axis=0) / dt

    return {
        "max_velocity": np.max(np.abs(vel)),
        "mean_velocity": np.mean(np.abs(vel)),
        "max_jerk": np.max(np.abs(jerk)),
        "mean_jerk": np.mean(np.abs(jerk)),
    }


def load_motion_pkl(path: Path) -> tuple:
    """Load a motion pkl file, return (dof_pos, fps)."""
    with open(path, "rb") as f:
        data = pickle.load(f)
    return data["dof_pos"], data.get("fps", 30)


def evaluate_motion(motion_dir: Path, robot: str = ROBOT):
    """Compare FK and IK pkl files for the same motion."""
    name = motion_dir.name
    print(f"\n{'=' * 60}")
    print(f"Motion: {name}")
    print("=" * 60)

    # Load IK and FK pkl files
    ik_path = motion_dir / "openarmx_motion.pkl"
    fk_path = motion_dir / "openarmx_fk_motion.pkl"

    if not ik_path.exists():
        print(f"  SKIP: No IK pkl file (openarmx_motion.pkl)")
        return None
    if not fk_path.exists():
        print(f"  SKIP: No FK pkl file (openarmx_fk_motion.pkl)")
        return None

    qpos_ik, fps_ik = load_motion_pkl(ik_path)
    qpos_fk, fps_fk = load_motion_pkl(fk_path)

    T = min(qpos_ik.shape[0], qpos_fk.shape[0])
    qpos_ik = qpos_ik[:T]
    qpos_fk = qpos_fk[:T]
    fps = fps_ik

    print(f"  Frames: {T}, FPS: {fps}")

    # Compute wrist positions from both
    fk_left_wrist, fk_right_wrist = compute_wrist_positions(qpos_fk, robot)
    ik_left_wrist, ik_right_wrist = compute_wrist_positions(qpos_ik, robot)

    # Position difference between FK and IK results
    left_diff = np.linalg.norm(fk_left_wrist - ik_left_wrist, axis=1)
    right_diff = np.linalg.norm(fk_right_wrist - ik_right_wrist, axis=1)

    # Smoothness
    fk_smooth = compute_smoothness(qpos_fk, fps)
    ik_smooth = compute_smoothness(qpos_ik, fps)

    # Print results
    print(f"\n  Wrist Position Difference (FK vs IK):")
    print(f"    Left:  mean={left_diff.mean() * 100:.2f} cm, max={left_diff.max() * 100:.2f} cm")
    print(f"    Right: mean={right_diff.mean() * 100:.2f} cm, max={right_diff.max() * 100:.2f} cm")
    print(f"    Total: mean={(left_diff.mean() + right_diff.mean()) * 50:.2f} cm")

    print(f"\n  Smoothness (FK):")
    print(f"    Max velocity: {fk_smooth['max_velocity']:.2f} rad/s")
    print(f"    Max jerk: {fk_smooth['max_jerk']:.2f} rad/s³")

    print(f"\n  Smoothness (IK):")
    print(f"    Max velocity: {ik_smooth['max_velocity']:.2f} rad/s")
    print(f"    Max jerk: {ik_smooth['max_jerk']:.2f} rad/s³")

    # Joint angle difference
    joint_diff = np.abs(qpos_fk - qpos_ik)
    print(f"\n  Joint Angle Difference:")
    print(f"    Mean: {np.degrees(joint_diff.mean()):.2f}°")
    print(f"    Max:  {np.degrees(joint_diff.max()):.2f}°")

    # Per-joint analysis
    print(f"\n  Per-Joint Mean Difference (degrees):")
    joint_names = [
        "L_J1", "L_J2", "L_J3", "L_J4", "L_J5", "L_J6", "L_J7", "L_grip", "L_grip2",
        "R_J1", "R_J2", "R_J3", "R_J4", "R_J5", "R_J6", "R_J7", "R_grip", "R_grip2",
    ]
    for j in range(min(18, qpos_fk.shape[1])):
        jname = joint_names[j] if j < len(joint_names) else f"J{j}"
        diff_j = np.degrees(np.abs(qpos_fk[:, j] - qpos_ik[:, j]).mean())
        print(f"    {jname:8s}: {diff_j:6.2f}°")

    return {
        "name": name,
        "frames": T,
        "wrist_diff_left_cm": left_diff.mean() * 100,
        "wrist_diff_right_cm": right_diff.mean() * 100,
        "fk_max_velocity": fk_smooth["max_velocity"],
        "ik_max_velocity": ik_smooth["max_velocity"],
        "fk_max_jerk": fk_smooth["max_jerk"],
        "ik_max_jerk": ik_smooth["max_jerk"],
        "joint_diff_deg": np.degrees(joint_diff.mean()),
    }


def main():
    print("=" * 60)
    print("FK vs IK Retargeting Comparison")
    print("=" * 60)
    print("Comparing pre-generated FK and IK motion pkl files.")

    # Find motion directories
    motion_dirs = [d for d in SMPL_DATA_DIR.iterdir() if d.is_dir() and not d.name.startswith("_")]
    if not motion_dirs:
        print("No motion directories found")
        return

    results = []
    for motion_dir in sorted(motion_dirs):
        try:
            r = evaluate_motion(motion_dir)
            if r:
                results.append(r)
        except Exception as e:
            print(f"  ERROR: {e}")
            import traceback
            traceback.print_exc()

    if not results:
        print("No results to summarize")
        return

    # Summary
    print("\n" + "=" * 60)
    print("SUMMARY")
    print("=" * 60)
    wrist_diff_left = np.mean([r["wrist_diff_left_cm"] for r in results])
    wrist_diff_right = np.mean([r["wrist_diff_right_cm"] for r in results])
    wrist_diff_avg = (wrist_diff_left + wrist_diff_right) / 2
    joint_diff_avg = np.mean([r["joint_diff_deg"] for r in results])

    print(f"\n  Wrist Position Difference (FK vs IK, averaged):")
    print(f"    Left:  {wrist_diff_left:.2f} cm")
    print(f"    Right: {wrist_diff_right:.2f} cm")
    print(f"    Total: {wrist_diff_avg:.2f} cm")

    print(f"\n  Joint Angle Difference (averaged):")
    print(f"    Mean: {joint_diff_avg:.2f}°")

    print(f"\n  Smoothness Comparison (averaged):")
    fk_vel_avg = np.mean([r["fk_max_velocity"] for r in results])
    ik_vel_avg = np.mean([r["ik_max_velocity"] for r in results])
    fk_jerk_avg = np.mean([r["fk_max_jerk"] for r in results])
    ik_jerk_avg = np.mean([r["ik_max_jerk"] for r in results])
    print(f"    FK max velocity: {fk_vel_avg:.1f} rad/s")
    print(f"    IK max velocity: {ik_vel_avg:.1f} rad/s")
    print(f"    FK max jerk: {fk_jerk_avg:.1f} rad/s³")
    print(f"    IK max jerk: {ik_jerk_avg:.1f} rad/s³")

    print("\n" + "-" * 60)
    if fk_jerk_avg < ik_jerk_avg:
        print("  FK produces SMOOTHER motion (lower jerk)")
    else:
        print("  IK produces SMOOTHER motion (lower jerk)")

    print(f"  FK differs from IK by ~{wrist_diff_avg:.1f} cm in wrist position")
    print("-" * 60)


if __name__ == "__main__":
    main()
