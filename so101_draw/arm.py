"""Hardware helpers for an SO-101 follower. Motion requires an explicit --execute.

Teaching stores a 2x3x3 page grid (contact + hover at nine printed dots).
Playback plans the path first and, unless --execute is set, only writes a dry-run
log. This module never moves an arm by accident.
"""

from __future__ import annotations

import json
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np

from .controller import check_health, check_start, read_joints
from .kinematics import JOINT_NAMES, tip_positions
from .planner import (
    blend_grid,
    build_trajectory,
    synthetic_page_grid,
    load_grid,
    save_grid,
    swatch_plan,
    validate_grid,
)
from .strokes import load_plan, stroke_arrays
from .thermal import check_temperatures


def profile_path(robot_id: str, ink: str = "black") -> Path:
    return Path("profiles") / f"{robot_id}-{ink}.json"


@contextmanager
def _open_follower(port: str, robot_id: str):
    try:
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    except ImportError as exc:
        raise ImportError(
            "Install the arm extra to talk to hardware: pip install 'so101-draw[arm]'"
        ) from exc
    robot = SO101Follower(
        SO101FollowerConfig(port=port, id=robot_id, use_degrees=True, cameras={})
    )
    expected = set(JOINT_NAMES) | {"gripper"}
    if set(robot.calibration) != expected:
        raise ValueError("calibrate this follower in LeRobot and reuse the same --id")
    bus = robot.bus
    bus.connect()
    try:
        if not bus.is_calibrated:
            raise ValueError("stored motor calibration does not match the connected arm")
        yield bus
    finally:
        # LeRobot defaults to disabling torque on close, even after an exception.
        bus.disconnect(disable_torque=False)


def teach_page(port: str, robot_id: str, ink: str = "black") -> Path:
    """Interactively record contact then hover at the nine page dots."""
    labels = [f"R{r}C{c}" for r in range(1, 4) for c in range(1, 4)]
    print("Teaching page grid for", robot_id, ink)
    print("For each dot: move the marker to CONTACT, press Enter, then HOVER (~8mm), Enter.")
    grid = np.zeros((2, 3, 3, 5), dtype=float)
    with _open_follower(port, robot_id) as bus:
        if any(bus.sync_read("Torque_Enable", normalize=False).values()):
            raise RuntimeError("support the arm and release it before teaching")
        for height, height_name in ((0, "CONTACT"), (1, "HOVER")):
            for idx, label in enumerate(labels):
                r, c = divmod(idx, 3)
                input(f"[{height_name}] park on {label} then press Enter...")
                # Wait until the arm is roughly still.
                for _ in range(20):
                    a = read_joints(bus)
                    time.sleep(0.05)
                    b = read_joints(bus)
                    if np.max(np.abs(a - b)) < 0.4:
                        break
                grid[height, r, c] = read_joints(bus)
    print("Teaching complete; torque remains off. Keep the arm supported.")
    validate_grid(grid)
    dest = profile_path(robot_id, ink)
    save_grid(grid, dest)
    print("saved", dest)
    return dest


def _follow(bus, joints, drawing, uvh, grid, log):
    """Require an existing hold at the first pose. Never implicitly arm or seek."""
    measured = check_start(bus, joints)
    surface = tip_positions(grid[0].reshape(-1, 5)).reshape(3, 3, 3)
    floor = blend_grid(np.stack([surface, surface]), uvh)[:, 2]
    travel = (uvh[:, 2] == 1) if drawing.any() else np.ones(len(joints), bool)
    if np.any(tip_positions(joints)[travel, 2] - floor[travel] < 30):
        raise RuntimeError("insufficient travel clearance; low-hover plan is dry-run only")
    if tip_positions(measured)[2] - floor[0] < 30:
        raise RuntimeError("starting tip too low")

    for i in range(1, len(joints)):
        start = joints[i - 1]
        delta = joints[i] - start
        steps = max(1, int(np.ceil(np.max(np.abs(delta)) / 0.13)))
        for k in range(1, steps + 1):
            target = start + delta * (k / steps)
            if len(log) % 10 == 0:
                check_health(bus)
            if np.max(np.abs(target - measured)) >= 2.9:
                raise RuntimeError(f"tracking guard before waypoint {i}")
            goal = dict(zip(JOINT_NAMES, target.tolist()))
            bus.sync_write("Goal_Position", goal, normalize=True)
            time.sleep(0.02)
            measured = read_joints(bus)
            log.append(dict(i=i, draw=bool(drawing[i]), goal=target.tolist(),
                            measured=measured.tolist()))
            if np.max(np.abs(target - measured)) >= 3:
                raise RuntimeError(f"tracking error at waypoint {i}")
            if travel[i - 1] and travel[i] and tip_positions(measured)[2] - floor[i] < 30:
                raise RuntimeError(f"lost travel clearance at waypoint {i}")
    check_health(bus)


def run_arm(
    *,
    port: str,
    robot_id: str,
    strokes_path: str | Path | None,
    mode: str,
    ink: str = "black",
    start: int = 0,
    count: int = 1,
    execute: bool = False,
    smooth_air: bool = False,
    compensate_from: str | Path | None = None,
    out_dir: str | Path = "out/arm",
) -> dict:
    if mode not in {"air", "swatch", "draw"}:
        raise ValueError("mode must be air, swatch, or draw")
    if smooth_air and mode != "air":
        raise ValueError("--smooth-air is only for --mode air")
    if compensate_from is not None:
        if not smooth_air:
            raise ValueError("--compensate-from requires --smooth-air")
        if Path(compensate_from).resolve() == Path(out_dir).resolve():
            raise ValueError("choose a separate output directory to keep the reference run")
    if mode == "swatch":
        plan = swatch_plan()
    else:
        if not strokes_path:
            raise ValueError("--strokes is required for air/draw")
        plan = load_plan(strokes_path)
        arrays = stroke_arrays(plan)
        if start < 0 or count < 1 or start + count > len(arrays):
            raise ValueError(
                f"plan has {len(arrays)} strokes; start is zero-based and count must fit"
            )
        from .strokes import empty_plan, add_polyline

        subset = empty_plan(tuple(plan.get("page_mm") or [140.0, 110.0]))
        for ink_i, name, uv in arrays[start : start + count]:
            add_polyline(subset, uv, ink=ink_i, name=name)
        plan = subset

    profile = profile_path(robot_id, ink)
    if profile.exists():
        grid = load_grid(profile)
    else:
        if execute or smooth_air:
            raise FileNotFoundError(
                f"missing page profile {profile}; run: python -m so101_draw teach --port ... --id ..."
            )
        grid = synthetic_page_grid()

    reference = None
    if smooth_air:
        from .smooth_air import PERIOD, build_smooth_air, compensate_air, follow_smooth_air

        setup = json.loads(profile.with_name(profile.stem + "-air.json").read_text())
        joints, uvh, stroke_ids, floor = build_smooth_air(plan, grid, setup)
        if compensate_from is not None:
            reference = joints
            joints = compensate_air(reference, floor, compensate_from, profile)
        drawing = np.zeros(len(joints), dtype=bool)
    else:
        joints, uvh, drawing, stroke_ids = build_trajectory(
            plan, grid, air_only=(mode == "air")
        )
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    report = {
        "mode": mode,
        "execute": bool(execute),
        "samples": len(joints),
        "strokes": len(stroke_arrays(plan)),
        "profile": str(profile) if profile.exists() else "virtual-grid",
    }
    if smooth_air:
        report.update(smooth_air=True, period_s=PERIOD, planned_s=round((len(joints) - 1) * PERIOD, 3))
    extra = {}
    if reference is not None:
        report["compensate_from"] = str(compensate_from)
        extra["reference"] = reference
    np.savez(out / "trajectory.npz", joints=joints, uvh=uvh, drawing=drawing, stroke_ids=stroke_ids, **extra)
    (out / "plan.json").write_text(json.dumps(report, indent=2) + "\n")

    if not execute:
        print("dry-run only (pass --execute to move the arm)")
        print(json.dumps(report, indent=2))
        return report

    log = []
    try:
        with _open_follower(port, robot_id) as bus:
            check_temperatures(bus, samples=200)
            if smooth_air:
                follow_smooth_air(bus, joints, floor, setup, log, reference)
            else:
                _follow(bus, joints, drawing, uvh, grid, log)
    except BaseException as exc:
        report.update(finished=False, stop=str(exc) or type(exc).__name__)
        raise
    else:
        report["finished"] = True
    finally:
        report["log"] = str(out / "motor-log.json")
        if smooth_air and log:
            report.update(elapsed_s=log[-1]["read_s"],
                          min_estimated_lift_mm=min(s["estimated_lift_mm"] for s in log),
                          peak_path_error_deg=max(s["path_error_deg"] for s in log),
                          peak_tracking_deg=max(s["max_error_deg"] for s in log))
        (out / "motor-log.json").write_text(json.dumps(log) + "\n")
        (out / "plan.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return report


def release_arm(port: str, robot_id: str, *, supported: bool = False):
    if not supported:
        raise ValueError("refuse to drop torque unless the arm is supported (--supported)")
    with _open_follower(port, robot_id) as bus:
        bus.disable_torque()
    print("torque off")
