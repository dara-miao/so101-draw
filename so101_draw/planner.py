"""Map page UV strokes into joint trajectories via a taught paper grid."""

from __future__ import annotations

from pathlib import Path

import json
import numpy as np

from .kinematics import JOINT_LIMITS_DEG, solve_tip, tip_positions
from .strokes import stroke_arrays

DEFAULT_PAGE_MM = np.array([140.0, 110.0], dtype=float)
DEFAULT_LIFT_MM = 8.0
PARK_UVH = np.array([0.0, 0.0, 1.0], dtype=float)


def synthetic_page_grid(page_mm=DEFAULT_PAGE_MM, lift_mm=DEFAULT_LIFT_MM) -> np.ndarray:
    """Synthetic taught grid used for preview / dry planning without hardware."""
    page_mm = np.asarray(page_mm, dtype=float)
    # Place the page in a reachable patch in front of the base.
    # Coordinates: x forward, y left, z up, millimetres, matching the URDF frame.
    samples = []
    seeds = []
    seed0 = np.array([0.0, -22.0, 45.0, 37.0, 0.0])
    for h in (0.0, 1.0):
        for v in (0.0, 0.5, 1.0):
            for u in (0.0, 0.5, 1.0):
                # u across page width (right), v down the page (away from base-ish).
                x = 285.0 + (0.5 - v) * page_mm[1]
                y = 50.0 - u * page_mm[0]
                z = -22.0 + h * lift_mm
                samples.append([x, y, z])
                seeds.append(seed0)
    q = solve_tip(np.asarray(samples), np.asarray(seeds))
    return q.reshape(2, 3, 3, 5)


def validate_grid(grid: np.ndarray, page_mm=DEFAULT_PAGE_MM) -> np.ndarray:
    grid = np.asarray(grid, dtype=float)
    if grid.shape != (2, 3, 3, 5) or not np.isfinite(grid).all():
        raise ValueError("page grid must be shape (2,3,3,5) with finite joint degrees")
    lo = JOINT_LIMITS_DEG[:, 0] + 0.5
    hi = JOINT_LIMITS_DEG[:, 1] - 0.5
    if np.any(grid < lo) or np.any(grid > hi):
        raise ValueError("a taught pose is outside joint limits")
    xyz = tip_positions(grid.reshape(-1, 5)).reshape(2, 3, 3, 3)
    lift = xyz[1] - xyz[0]
    # A taught hover only has to clear the page and stay near its cross.
    if np.any(lift[..., 2] < -25) or np.any(lift[..., 2] > 60):
        raise ValueError("hover height should be about 8 mm above contact")
    if np.max(np.linalg.norm(lift[..., :2], axis=-1)) > 60:
        raise ValueError("hover is not above the same page point; re-teach")
    page_mm = np.asarray(page_mm, dtype=float)
    # Spacing along u (columns) and v (rows), from the contact layer.
    # xyz[0] is (row, col, xyz); full-grid axis 2/1 becomes 1/0 here.
    for axis, expected in ((1, page_mm[0] / 2), (0, page_mm[1] / 2)):
        step = np.diff(xyz[0], axis=axis)
        span = np.linalg.norm(step, axis=-1)
        if np.any(np.abs(span - expected) > expected * 0.28):
            raise ValueError("taught spacing does not match the page size")
    return grid


def blend_grid(grid: np.ndarray, uvh: np.ndarray) -> np.ndarray:
    """Trilinear blend of the 2x3x3 taught poses at unit uvh samples."""
    u, v, h = np.asarray(uvh, dtype=float).T
    if np.any(uvh < -1e-6) or np.any(uvh > 1 + 1e-6):
        raise ValueError("path left the taught page volume")
    u = np.clip(u, 0, 1)
    v = np.clip(v, 0, 1)
    h = np.clip(h, 0, 1)
    su, sv = u * 2, v * 2
    iu = np.minimum(su.astype(int), 1)
    iv = np.minimum(sv.astype(int), 1)
    fu, fv = su - iu, sv - iv
    out = np.zeros((len(uvh), grid.shape[-1]))
    for zh, wh in ((0, 1 - h), (1, h)):
        for yv, wv in ((0, 1 - fv), (1, fv)):
            for xu, wu in ((0, 1 - fu), (1, fu)):
                out += grid[zh, iv + yv, iu + xu] * (wh * wv * wu)[:, None]
    return out


def build_trajectory(
    plan,
    grid: np.ndarray,
    *,
    air_only: bool = False,
    page_mm=DEFAULT_PAGE_MM,
    lift_mm: float = DEFAULT_LIFT_MM,
    step_mm: float = 2.5,
):
    """Return joint_deg, uvh, drawing_mask, stroke_index for the plan."""
    page_mm = np.asarray(page_mm, dtype=float)
    grid = validate_grid(grid, page_mm=page_mm)
    xyz_grid = tip_positions(grid.reshape(-1, 5)).reshape(2, 3, 3, 3)

    uvh_pts = [PARK_UVH.copy()]
    drawing = [False]
    stroke_id = [-1]

    def extend(target, is_draw, sid):
        start = uvh_pts[-1]
        delta = (target - start) * np.array([page_mm[0], page_mm[1], lift_mm])
        n = max(1, int(np.ceil(np.linalg.norm(delta) / step_mm)))
        for p in np.linspace(start, target, n + 1)[1:]:
            uvh_pts.append(p)
            drawing.append(is_draw)
            stroke_id.append(sid)

    contact_h = 0.55 if air_only else 0.0
    selected = stroke_arrays(plan)
    for sid, (_ink, _name, uv) in enumerate(selected):
        first = np.array([uv[0, 0], uv[0, 1], 1.0])
        extend(first, False, sid)
        down = np.array([uv[0, 0], uv[0, 1], contact_h])
        extend(down, False, sid)
        for point in uv[1:]:
            extend(np.array([point[0], point[1], contact_h]), not air_only, sid)
        up = np.array([uv[-1, 0], uv[-1, 1], 1.0])
        extend(up, False, sid)
    extend(PARK_UVH, False, -1)

    uvh = np.asarray(uvh_pts, dtype=float)
    seed = blend_grid(grid, uvh)
    targets = blend_grid(xyz_grid, uvh)
    joints = solve_tip(targets, seed)
    jump = np.max(np.abs(np.diff(joints, axis=0))) if len(joints) > 1 else 0.0
    if jump > 14:
        raise ValueError("joint path jumps; re-teach the page or shorten strokes")
    return joints, uvh, np.asarray(drawing, bool), np.asarray(stroke_id, int)


def save_grid(grid: np.ndarray, path: str | Path) -> Path:
    dest = Path(path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(np.asarray(grid, float).tolist()) + "\n")
    return dest


def load_grid(path: str | Path) -> np.ndarray:
    return validate_grid(np.asarray(json.loads(Path(path).read_text()), float))


def swatch_plan():
    from .strokes import empty_plan, add_polyline

    plan = empty_plan()
    add_polyline(plan, [[0.46, 0.50], [0.54, 0.50]], ink="black", name="swatch")
    return plan
