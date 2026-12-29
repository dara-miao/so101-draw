"""Pen up: try the --steady joint stiffness, nudge the arm, and look for shaking. Always puts the old values back.

  python tools/shake_test.py --execute
"""
import sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import draw
from control import write_page_steady as steady
from control.probe_page import guard, send
from control.port import PORT
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints

if "--execute" not in sys.argv: sys.exit("add --execute (moves the arm about 1 degree)")


def watch(bus, goal, seconds):
    """Joint positions while the goal stays still."""
    rows, t = [], time.time()
    while time.time() - t < seconds:
        m = read_joints(bus); guard(bus, goal, m); rows.append(m); time.sleep(0.01)
    return np.array(rows)


def swings(rows):
    """How many times each joint reverses by more than one encoder step."""
    out = []
    for q in rows.T:
        last, turn, n = q[0], 0, 0
        for v in q:
            if abs(v - last) > 0.13:
                s = np.sign(v - last); n += turn not in (0, s); turn, last = s, v
        out.append(n)
    return np.array(out)


with _open_follower(PORT, "dara_follower") as bus:
    here = draw.ready(bus); before = bus.sync_read("P_Coefficient", normalize=False); worst = 0
    try:
        for f in (0.5, 1.0):  # halfway first
            draw.set_gains(bus, {j: round(before[j] + f * (v - before[j])) for j, v in steady.GAINS.items()})
            r = watch(bus, here, 1.5); print(f"{f:.0%} stiffer, still: range {np.ptp(r[20:], 0).round(2)} swings {swings(r)}"); worst = max(worst, swings(r[20:]).max())
            for d in (1.0, -1.0, 0.0):
                goal = here + np.array([d, 0.3 * d, 0.3 * d, 0.5 * d, 0]); send(bus, goal)
                r = watch(bus, goal, 1.0); s = swings(r); worst = max(worst, s.max()); print(f"  nudge {d:+.0f}: swings {s}")
            if worst > 3: break
    finally:
        send(bus, here); draw.set_gains(bus, before)
    print("SHAKES, do not use --steady" if worst > 3 else "no shaking seen", "| hottest", max(draw.temps(bus).values()))
