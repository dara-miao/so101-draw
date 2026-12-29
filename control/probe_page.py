"""Find the real paper height by touch: lower slowly, stop when the pen stops following.

Dry-run by default. --execute moves the arm. Never changes torque or gains, never
touches the gripper, and retraces its descent upward after each touch or on any stop.
Heights are model heights, only meaningful relative to other readings of this arm.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from control.port import PORT
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints
from so101_draw.kinematics import JOINT_NAMES, solve_tip, tip_positions
from so101_draw.planner import blend_grid, load_grid

PROFILE = "profiles/dara_follower-black.json"
HIGH_MM = 40.0      # start of each descent, above the taught surface
DEEPEST_MM = -15.0  # lowest command allowed, relative to the taught surface
STEP_MM = 0.5
DT = 0.08
TOUCH_MM = 2.5      # how far the pen must fall behind its free-air offset
MAX_ERR_DEG = 5.0
MAX_LOAD = 450
MAX_TEMP = 48


def descent(grid, u, v):
    """Joint path straight down at one page point, high to deepest."""
    surface = tip_positions(grid[0].reshape(-1, 5)).reshape(3, 3, 3)
    uvh = np.array([[u, v, 0.0]])
    base = blend_grid(np.stack([surface, surface]), uvh)[0]
    seed = blend_grid(grid, uvh)[0]
    heights = np.arange(HIGH_MM, DEEPEST_MM - 1e-9, -STEP_MM)
    targets = np.tile(base, (len(heights), 1))
    targets[:, 2] += heights
    return solve_tip(targets, seed), heights, base[2]


def guard(bus, goal, measured):
    err = float(np.max(np.abs(goal - measured)))
    if err >= MAX_ERR_DEG:
        raise RuntimeError(f"tracking error {err:.1f} deg")
    load = bus.sync_read("Present_Load", normalize=False, num_retry=1)
    if max(abs(x) for x in load.values()) >= MAX_LOAD:
        raise RuntimeError(f"load limit {load}")
    return load


def send(bus, q):
    bus.sync_write("Goal_Position", dict(zip(JOINT_NAMES, map(float, q))))


def move(bus, start, end, speed=8.0):
    """Joint-space move with speed in degrees per second."""
    n = max(2, int(np.ceil(np.max(np.abs(end - start)) / (speed * 0.04))))
    for q in np.linspace(start, end, n + 1)[1:]:
        send(bus, q)
        time.sleep(0.04)
        guard(bus, q, read_joints(bus))


def probe(bus, path, heights, base_z):
    rows, touch, i = [], None, 0
    try:
        for i, q in enumerate(path):
            send(bus, q)
            time.sleep(DT)
            m = read_joints(bus)
            load = guard(bus, q, m)
            z = float(tip_positions(m)[2] - base_z)
            rows.append(dict(cmd=float(heights[i]), z=z, goal=q.tolist(), measured=m.tolist(),
                             load=[int(load[n]) for n in JOINT_NAMES]))
            if i >= 30:
                lag = np.array([r["z"] - r["cmd"] for r in rows])
                free = float(np.median(lag[-22:-10]))  # recent free-air offset
                # A pen that skids gives way slowly, so also compare with the lowest offset so far.
                calm = min(np.median(lag[k:k + 5]) for k in range(10, len(lag) - 9))
                if np.all(lag[-2:] - free > TOUCH_MM) or np.all(lag[-3:] - calm > TOUCH_MM + 0.5):
                    recent = np.array([r["z"] for r in rows[-4:]])
                    touch = dict(cmd=float(heights[i]), z=float(recent.min()), free_offset=free,
                                 measured=m.tolist())
                    break
    finally:
        for q in path[i::-1]:
            send(bus, q)
            time.sleep(0.04)
    return touch, rows


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--uv", nargs="+", default=["0.5,0.8"], help="page points, e.g. 0.5,0.8")
    p.add_argument("--repeat", type=int, default=1)
    p.add_argument("--execute", action="store_true")
    p.add_argument("-o", "--out", default="out/probe")
    a = p.parse_args()
    points = [tuple(map(float, s.split(","))) for s in a.uv]
    grid = load_grid(PROFILE)
    page_z = tip_positions(grid[0].reshape(-1, 5))[:, 2].max()
    plans = [descent(grid, u, v) for u, v in points]
    for (u, v), (path, _, base) in zip(points, plans):
        print(f"u={u} v={v}: {len(path)} steps, taught z {base:.1f}, "
              f"max joint step {np.abs(np.diff(path, axis=0)).max():.2f} deg")
    if not a.execute:
        print("dry-run only")
        return

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    results = []
    with _open_follower(PORT, "dara_follower") as bus:
        if any(v != 1 for v in bus.sync_read("Torque_Enable", normalize=False).values()):
            raise SystemExit("torque is not on")
        temps = bus.sync_read("Present_Temperature", normalize=False)
        if max(temps.values()) >= MAX_TEMP:
            raise SystemExit(f"too warm: {temps}")
        here = read_joints(bus, "Goal_Position")
        if np.max(np.abs(here - read_joints(bus))) > 3:
            raise SystemExit("arm is not holding its goal")
        try:
            for (u, v), (path, heights, base) in zip(points, plans):
                line = np.linspace(here, path[0], 50)
                low = tip_positions(line)[:, 2].min() - page_z
                if low < 10:
                    raise SystemExit(f"approach too low: {low:.1f} mm")
                move(bus, here, path[0])
                here = path[0]
                time.sleep(0.4)
                for k in range(a.repeat):
                    touch, rows = probe(bus, path, heights, base)
                    time.sleep(0.4)
                    results.append(dict(u=u, v=v, repeat=k, touch=touch, rows=rows))
                    print(f"u={u} v={v} #{k}:", touch and {x: touch[x] for x in ("cmd", "z", "free_offset")},
                          flush=True)
        finally:
            (out / "probe.json").write_text(json.dumps(results) + "\n")
            print("holding; torque left on", flush=True)


if __name__ == "__main__":
    main()
