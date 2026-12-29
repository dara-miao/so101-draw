"""High-clearance rehearsal for the STS3215 follower. No contact or torque commands."""

from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

from .controller import TICK, check_health, check_start, read_joints
from .kinematics import JOINT_LIMITS_DEG, JOINT_NAMES, solve_tip, tip_positions
from .planner import DEFAULT_PAGE_MM, blend_grid, validate_grid
from .strokes import stroke_arrays

PERIOD = 1 / 50
LIFT_MM = 60.0
TIP_SPEED = 13.0  # mm/s
JOINT_SPEED = 6.5  # degrees/s


def _retime(q, uv, ids):
    """Bound both speeds, then ease velocity changes across a short time window."""
    tip_steps = np.linalg.norm(np.diff(tip_positions(q), axis=0), axis=1)
    joint_steps = np.max(np.abs(np.diff(q, axis=0)), axis=1)
    durations = np.maximum(tip_steps / TIP_SPEED, joint_steps / JOINT_SPEED)
    times = np.r_[0, np.cumsum(durations)]
    if times[-1] < PERIOD:
        raise ValueError("empty air path")

    # Filter the continuous path, not individual servo ticks. Constant padding
    # before and after the move gives a ramp from/to rest without cutting home.
    radius = 10
    weights = np.hanning(2 * radius + 1)
    weights /= weights.sum()
    frames = int(np.ceil(times[-1] / PERIOD))
    t = np.arange(-2 * radius, frames + 2 * radius + 1) * PERIOD
    samples = np.column_stack([
        np.convolve(np.interp(t, times, col), weights, mode="valid")
        for col in np.column_stack((q, uv)).T
    ])
    index = np.searchsorted(times, t[radius:-radius]).clip(0, len(ids) - 1)
    return samples[:, :5], samples[:, 5:], ids[index]


def build_smooth_air(plan, grid, setup):
    """Use the taught contact surface, never the low hover layer, as the reference."""
    grid = validate_grid(grid)
    home = np.asarray(setup["home_deg"], float)
    strokes = stroke_arrays(plan)
    if not strokes or home.shape != (5,) or not np.isfinite(home).all():
        raise ValueError("need a raised home and at least one stroke")

    points = [np.zeros(2)]
    ids = [-1]

    def extend(end, sid):
        if not np.isfinite(end).all() or np.any(end < 0) or np.any(end > 1):
            raise ValueError("stroke outside the taught page")
        distance = np.linalg.norm((end - points[-1]) * DEFAULT_PAGE_MM)
        n = int(np.ceil(distance / 0.5))
        points.extend(np.linspace(points[-1], end, n + 1)[1:])
        ids.extend([sid] * n)

    for sid, (_, _, stroke) in enumerate(strokes):
        # On adjacent outlines, avoid a long backtrack and two immediate
        # reversals of the loaded shoulder and elbow. Only air playback can
        # reverse the traversal; never edit the original drawing.
        if sid:
            distance = np.linalg.norm((stroke[[0, -1]] - points[-1]) * DEFAULT_PAGE_MM, axis=1)
            if distance[1] + 2 < distance[0]:
                stroke = stroke[::-1]
        extend(stroke[0], -1)
        if sid == 0:
            first = len(points) - 1
        for point in stroke[1:]:
            extend(point, sid)
    last = len(points) - 1
    extend(np.zeros(2), -1)
    uv = np.asarray(points)
    contact = np.column_stack((uv, np.zeros(len(uv))))
    xyz_grid = tip_positions(grid.reshape(-1, 5)).reshape(2, 3, 3, 3)
    targets = blend_grid(xyz_grid, contact)
    targets[:, 2] += LIFT_MM
    seed = blend_grid(grid, contact)
    seed[:, 4] = home[4]
    seed[:, 3] += setup["inclination_offset_deg"]

    # Enter and exit directly from the known raised hold, not via R1C1.
    if first == 0 or last == len(uv) - 1:
        raise ValueError("smooth air needs space between home and the stroke endpoints")
    for path, endpoint in ((targets, tip_positions(home)), (seed, home)):
        path[:first + 1] = np.linspace(endpoint, path[first], first + 1)
        path[last:] = np.linspace(path[last], endpoint, len(path) - last)
    joints = solve_tip(targets, seed)
    q, uv, ids = _retime(joints, uv, np.asarray(ids))
    q = home + np.rint((q - home) / TICK) * TICK
    uvh = np.column_stack((uv, np.ones(len(uv))))
    floor = blend_grid(xyz_grid, uvh * [1, 1, 0])[:, 2]
    clearance = tip_positions(q)[:, 2] - floor
    if (not np.isfinite(q).all() or not np.all(q[[0, -1]] == home)
            or np.max(np.abs(np.diff(q, axis=0))) > JOINT_SPEED * PERIOD + TICK
            or np.min(clearance) < 55 or np.max(clearance) > 80):
        raise ValueError("air path exceeds speed, clearance or home bounds")
    return q, uvh, ids, floor


def compensate_air(q, floor, source, profile):
    """One bounded feedforward correction from a completed, identical air pass."""
    source = Path(source)
    report = json.loads((source / "plan.json").read_text())
    if (not report.get("finished") or not report.get("smooth_air")
            or report.get("mode") != "air" or report.get("compensate_from")
            or report.get("profile") != str(profile) or report.get("period_s") != PERIOD):
        raise ValueError("need a completed, uncompensated air run on this profile")
    records = json.loads((source / "motor-log.json").read_text())
    if len(records) != len(q) or any(r["frame"] != i for i, r in enumerate(records)):
        raise ValueError("incomplete or different air path")
    goals = np.asarray([r["goal"] for r in records], float)
    measured = np.asarray([r["measured"] for r in records], float)
    if (goals.shape != q.shape or measured.shape != q.shape
            or not np.allclose(goals, q, rtol=0, atol=1e-6)
            or not np.isfinite(measured).all() or np.max(np.abs(q - measured)) >= 3):
        raise ValueError("unsafe feedback or mismatched reference trajectory")

    # Filter signed errors in traversal order: the same joint can need very
    # different offsets inbound and outbound. Lead the reversal by 120 ms.
    weights = np.hanning(41)
    weights /= weights.sum()
    lag = np.column_stack([
        np.convolve(np.pad(col, (14, 26), mode="edge"), weights, mode="valid")
        for col in (q - measured).T
    ])
    # Apply half the observed lag at most, taper to zero at both ends, and
    # retain the original two-tick step ceiling even at a sign change.
    frames = np.arange(len(q))
    fade = np.sin(np.minimum(1, np.minimum(frames, frames[::-1]) / 45) * np.pi / 2) ** 2
    caps = np.array([4, 13, 11, 5, 0])
    delta = np.rint(fade[:, None] * np.clip(0.5 * lag / TICK, -caps, caps))
    ticks = np.rint((q - q[0]) / TICK) + delta
    for i in range(1, len(ticks)):
        ticks[i] = np.clip(ticks[i], ticks[i - 1] - 2, ticks[i - 1] + 2)
    corrected = q[0] + ticks * TICK
    lift = tip_positions(corrected)[:, 2] - floor
    if (np.any(ticks[[0, -1]]) or np.any(np.abs(corrected - q) > caps * TICK + 1e-8)
            or np.any(corrected < JOINT_LIMITS_DEG[:, 0] + 0.5)
            or np.any(corrected > JOINT_LIMITS_DEG[:, 1] - 0.5)
            or not np.all((lift >= 55) & (lift <= 80))):
        raise ValueError("correction exceeds motion or clearance limits")
    return corrected


def follow_smooth_air(bus, q, floor, setup, log, reference=None):
    """Stream rounded absolute goals. Missed deadlines never trigger catch-up bursts."""
    def raw(name):
        return bus.sync_read(name, normalize=False, num_retry=1)

    def health():
        try:
            check_health(bus)
        except RuntimeError as exc:
            raise RuntimeError(f"{exc} at frame {len(log)}") from exc

    measured = check_start(bus, q)
    gains = raw("P_Coefficient")
    if [gains[n] for n in JOINT_NAMES] != setup["expected_p"]:
        raise RuntimeError("unexpected gains")
    base = raw("Goal_Position")
    home = np.asarray(setup["home_deg"])
    if (not np.allclose(read_joints(bus, "Goal_Position"), home, atol=0.01)
            or np.max(np.abs(measured - home)) >= 2
            or tip_positions(measured)[2] - floor[0] < 45):
        raise RuntimeError("not at the recorded raised start; no motion sent")
    offsets = np.rint((q - home) / TICK).astype(int)
    if np.any(offsets[:, 4]) or np.any(offsets[[0, -1]]):
        raise ValueError("unexpected roll or home change")
    commands = [
        {n: int(base[n] + step[j]) for j, n in enumerate(JOINT_NAMES[:4])}
        for step in offsets
    ]
    start = deadline = time.monotonic()
    previous = home
    for i, target in enumerate(q):
        nominal = target if reference is None else reference[i]
        # Never issue the next step if it could cross the tracking limit.
        if np.max(np.abs(np.stack([target, nominal]) - measured)) >= 2.96:
            raise RuntimeError(f"tracking guard at frame {i}; holding last goal")
        if i % 25 == 0:
            health()
        time.sleep(max(0.0, deadline - time.monotonic()))
        sent = time.monotonic()
        if sent - deadline > 0.08:
            raise RuntimeError("missed control deadline")
        if not np.array_equal(target, previous):
            bus.sync_write("Goal_Position", commands[i], normalize=False)
        previous = target
        time.sleep(max(0.0, sent + PERIOD * 0.7 - time.monotonic()))
        pos = read_joints(bus)
        lift = float(tip_positions(pos)[2] - floor[i])
        error = float(np.max(np.abs(pos - target)))
        path_error = float(np.max(np.abs(pos - nominal)))
        log.append(dict(frame=i, sent_s=sent - start, read_s=time.monotonic() - start,
                        goal=target.tolist(), measured=pos.tolist(),
                        estimated_lift_mm=lift, max_error_deg=error,
                        reference=nominal.tolist(), path_error_deg=path_error))
        if (not 30 < lift < 92 or not max(error, path_error) < 3
                or np.max(np.abs(pos - measured)) >= 2):
            raise RuntimeError(f"feedback stop at frame {i}: lift {lift:.1f}, error {error:.2f}")
        measured = pos
        # Lengthen the next interval as tracking margin shrinks, never skip a goal.
        slowdown = np.clip((max(error, path_error) - 2.4) / 0.5, 0, 1)
        deadline = max(deadline + PERIOD * (1 + slowdown), sent + PERIOD * 0.95)

    time.sleep(0.4)
    health()
    final = read_joints(bus)
    if (raw("Goal_Position") != base or any(raw("Moving").values())
            or np.max(np.abs(final - home)) >= 3
            or tip_positions(final)[2] - floor[-1] <= 30):
        raise RuntimeError("final raised hold not verified")
