"""SO-101 follower forward and inverse kinematics in millimetres.

Link frames follow the public SO-ARM101 / LeRobot new-calib URDF numbers.
The inverse solver holds wrist inclination (lift+elbow+wrist) and wrist roll
from the seed pose, and only adjusts the first three joints — enough for
planar paper work with a marker taped to the gripper.
"""

from __future__ import annotations

import numpy as np

JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
)

# (xyz_mm, rpy_rad) for each joint origin, from the SO101 new-calib URDF.
LINK_ORIGINS = [
    ((38.8353, 0.0, 62.4), (np.pi, 0.0, -np.pi)),
    ((-30.3992, -18.2778, -54.2), (-np.pi / 2, -np.pi / 2, 0.0)),
    ((-112.57, -28.0, 0.0), (0.0, 0.0, np.pi / 2)),
    ((-134.9, 5.2, 0.0), (0.0, 0.0, -np.pi / 2)),
    ((0.0, -61.1, 18.1), (np.pi / 2, 0.0486795, np.pi)),
]

JOINT_LIMITS_DEG = np.array(
    [[-118, 118], [-110, 110], [-102, 102], [-108, 108], [-157, 162.7]],
    dtype=float,
)

# Marker tip in the wrist-roll frame. Local page teaching absorbs mount error.
TIP_IN_WRIST_MM = np.array([-10.0, -107.5, -137.0], dtype=float)


def _rpy_matrix(rpy: tuple[float, float, float]) -> np.ndarray:
    roll, pitch, yaw = rpy
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def _link_transform(xyz, rpy) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = _rpy_matrix(rpy)
    t[:3, 3] = xyz
    return t


_LINKS = [_link_transform(xyz, rpy) for xyz, rpy in LINK_ORIGINS]


def tip_positions(joint_deg: np.ndarray) -> np.ndarray:
    """Forward map joint degrees -> tip XYZ mm. Accepts (5,) or (N,5)."""
    q = np.atleast_2d(np.asarray(joint_deg, dtype=float))
    batch = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
    for i, link in enumerate(_LINKS):
        batch = batch @ link
        x_axis = batch[:, :, 0].copy()
        y_axis = batch[:, :, 1].copy()
        ang = np.deg2rad(q[:, i : i + 1])
        batch[:, :, 0] = x_axis * np.cos(ang) + y_axis * np.sin(ang)
        batch[:, :, 1] = y_axis * np.cos(ang) - x_axis * np.sin(ang)
    tips = batch[:, :3, :3] @ TIP_IN_WRIST_MM + batch[:, :3, 3]
    return tips[0] if np.asarray(joint_deg).ndim == 1 else tips


def solve_tip(
    targets_mm: np.ndarray,
    seed_deg: np.ndarray,
    *,
    tol_mm: float = 0.05,
    max_iter: int = 40,
) -> np.ndarray:
    """IK for tip XYZ. Keeps seed wrist roll and lift+elbow+wrist sum fixed."""
    targets = np.atleast_2d(np.asarray(targets_mm, dtype=float))
    q = np.asarray(seed_deg, dtype=float).copy()
    if q.ndim == 1:
        q = np.tile(q, (len(targets), 1))
    if q.shape != (len(targets), 5) or not np.isfinite(q).all() or not np.isfinite(targets).all():
        raise ValueError("bad seed pose or target")

    hold_inclination = q[:, 1:4].sum(axis=1)
    for _ in range(max_iter):
        at = tip_positions(q)
        err = targets - at
        if float(np.max(np.linalg.norm(err, axis=1))) < tol_mm:
            break
        cols = []
        for j in range(3):
            trial = q.copy()
            trial[:, j] += 0.025
            if j in (1, 2):
                trial[:, 3] -= 0.025
            cols.append((tip_positions(trial) - at) / 0.025)
        jac = np.stack(cols, axis=2)
        try:
            delta = np.linalg.solve(jac, err[..., None])[..., 0]
        except np.linalg.LinAlgError as exc:
            raise ValueError("singular pose; shift the page closer to the arm") from exc
        # Cap the step so the iteration stays stable near reach limits.
        max_step = np.maximum(np.abs(delta).max(axis=1, keepdims=True), 1e-9)
        delta = delta * np.minimum(1.0, 6.0 / max_step)
        q[:, :3] += delta
        q[:, 3] = hold_inclination - q[:, 1] - q[:, 2]

    final_err = np.linalg.norm(tip_positions(q) - targets, axis=1)
    if np.any(final_err > 0.2):
        raise ValueError("target unreachable for this page placement")
    lo = JOINT_LIMITS_DEG[:, 0] + 0.5
    hi = JOINT_LIMITS_DEG[:, 1] - 0.5
    if np.any(q < lo) or np.any(q > hi):
        raise ValueError("solution hits a joint limit; shrink or move the page")
    return q
