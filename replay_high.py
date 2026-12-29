"""Replay a saved drawing with the high travel that made the good short dash.

Dry-run by default. Pass --execute to move the arm.
Travel is rebuilt 45 mm above the taught presses. Drawing still uses the taught contact.
Does not enable torque unless it is already on, and does not drop torque on exit.
"""

from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

import numpy as np

from so101_draw.kinematics import JOINT_NAMES, tip_positions, solve_tip
from so101_draw.planner import build_trajectory, load_grid, validate_grid
from so101_draw.strokes import load_plan

# Your arm's port: set SO101_PORT, or put it in a file called .so101-port next to this one. Never guessed.
_PORT_FILE = Path(__file__).resolve().parent / ".so101-port"
PORT = os.environ.get("SO101_PORT") or (_PORT_FILE.read_text().strip() if _PORT_FILE.exists() else "/dev/SET-SO101_PORT")
LIFT_MM = 45.0
RATE_HZ = 20.0


def high_grid(grid: np.ndarray) -> np.ndarray:
    contact = grid[0]
    contact_xyz = tip_positions(contact.reshape(-1, 5))
    targets = contact_xyz.copy()
    targets[:, 2] += LIFT_MM
    hover = solve_tip(targets, contact.reshape(-1, 5)).reshape(3, 3, 5)
    return validate_grid(np.stack([contact, hover]))


def read_joints(bus) -> np.ndarray:
    present = bus.sync_read("Present_Position", JOINT_NAMES, normalize=True, num_retry=2)
    return np.array([present[name] for name in JOINT_NAMES], dtype=float)


def write_joints(bus, q: np.ndarray) -> None:
    bus.sync_write("Goal_Position", {name: float(q[i]) for i, name in enumerate(JOINT_NAMES)})


def play(bus, path: np.ndarray) -> None:
    dt = 1.0 / RATE_HZ
    for q in path:
        write_joints(bus, q)
        time.sleep(dt)
    time.sleep(0.2)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--strokes", required=True)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    grid = load_grid("profiles/dara_follower-black.json")
    contact_xyz = tip_positions(grid[0].reshape(-1, 5))
    page_z = float(contact_xyz[:, 2].min())
    high = high_grid(grid)
    joints, uvh, drawing, _ = build_trajectory(load_plan(args.strokes), high, lift_mm=LIFT_MM)
    path_xyz = tip_positions(joints)
    travel = uvh[:, 2] > 0.8
    clearance = float(path_xyz[travel, 2].min() - page_z)
    print(f"strokes file {args.strokes}")
    print(f"samples {len(joints)}  planned {len(joints) / RATE_HZ:.0f}s")
    print(f"travel clearance {clearance:.1f} mm")
    if clearance < 30.0:
        raise SystemExit("travel is still too low to run")
    if not args.execute:
        print("dry-run only (pass --execute to move the arm)")
        return

    from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

    robot = SO101Follower(
        SO101FollowerConfig(port=PORT, id="dara_follower", use_degrees=True, cameras={})
    )
    bus = robot.bus
    bus.connect()
    try:
        torque = bus.sync_read("Torque_Enable", normalize=False)
        if not all(int(v) == 1 for v in torque.values()):
            raise SystemExit(f"torque is not on, refusing to start: {torque}")
        raw = bus.sync_read("Present_Position", normalize=False)
        goals = bus.sync_read("Goal_Position", normalize=False)
        if any(int(v) == 0 for v in goals.values()):
            raise SystemExit(f"goal registers are reset, refusing to start: {goals}")
        bus.sync_write("Goal_Position", raw, normalize=False)
        here = read_joints(bus)
        here_z = float(tip_positions(here)[2])
        gap = float(np.max(np.abs(joints[0] - here)))
        steps = max(2, int(np.ceil(gap / 0.5)))
        approach = np.linspace(here, joints[0], steps, endpoint=False)
        low = float(tip_positions(approach)[:, 2].min() - page_z)
        print(
            f"approach from z {here_z - page_z:.1f} mm above page, lowest {low:.1f} mm, gap {gap:.1f} deg",
            flush=True,
        )
        if low < 20.0:
            raise SystemExit("approach would put the pen back on the paper")
        print("MOVING", flush=True)
        play(bus, approach)
        play(bus, joints)
        held = read_joints(bus)
        raw = bus.sync_read("Present_Position", normalize=False)
        bus.sync_write("Goal_Position", raw, normalize=False)
        held_z = float(tip_positions(held)[2])
        print(f"HOLD {held_z - page_z:.1f} mm above the lowest press", flush=True)
        print("TORQUE_ON", flush=True)
    finally:
        bus.disconnect(disable_torque=False)
        print("DISCONNECTED", flush=True)


if __name__ == "__main__":
    main()
