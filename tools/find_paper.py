"""Find the paper: a person guides the pen to the two corners nearest the arm, then the drawing is centred on it.

  python tools/find_paper.py pearl-river-wide --supported
Start with the motors on and the pen at its drawing angle (after tools/show_place.py). The wrist stays powered and keeps
that angle, because a tilted pen shifts the reading by centimetres. Hold each corner until the sound.
Prints the --left, --up, --tilt and --size to use. Confirm with tools/show_place.py afterwards.
"""
import argparse, subprocess, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import draw


def place(name, near_left, near_right, size=None, depth=210.0):
    """left, up, tilt, size, smallest gap to a paper edge, paper width (mm). Shrinks the drawing until it is in reach."""
    a, b = np.asarray(near_left, float)[:2], np.asarray(near_right, float)[:2]
    wide = np.linalg.norm(b - a); right = (b - a) / wide; away = np.array([-right[1], right[0]])
    middle = (a + b) / 2 + away * depth / 2
    axes = draw.pen.Page(np.zeros(5)).turn                                   # rows: page right, page down
    tilt = round(float(np.degrees(np.arctan2(right @ axes[1], right @ axes[0]))), 1)
    full = size or draw.PLACES.get(name, {}).get("size", 1.0)
    for size in [full] if size else [round(full * k, 2) for k in (1, .94, .88, .82, .76, .7)]:
        job = draw.Job(name, None, 0, 0, size, None, True, tilt); page = job.page(np.zeros(5))
        xy = (np.vstack(job.strokes) * draw.DEFAULT_PAGE_MM - page.mid) @ page.turn + page.center - middle
        q = np.c_[xy @ right, xy @ away]; off = (q.min(0) + q.max(0)) / 2
        move = -(off[0] * right + off[1] * away)                             # robot mm the drawing must move
        # a shift s moves the ink by -(s / size) @ turn, and turn carries the size again
        left, up = (-move @ np.linalg.inv(page.turn / size)).round(1)
        q = q - off; gap = min(wide / 2 - abs(q[:, 0]).max(), depth / 2 - abs(q[:, 1]).max())
        job = draw.Job(name, None, left, up, size, None, True, tilt); pts = np.vstack([s[::10] for s in job.strokes])
        try:
            for h in (15.0, 41.0):
                p = job.page((h, 0, 0, 0, 0)); p.pose(pts, -8); p.pose(pts, 21)
        except ValueError:
            continue
        return float(left), float(up), tilt, size, round(float(gap)), round(float(wide))
    raise SystemExit("the arm cannot reach enough of the paper there; slide the paper toward the middle of its reach")


LOOSE = ["shoulder_pan", "shoulder_lift", "elbow_flex"]


def guide(bus, seconds=90.0, still=2.0, ding=True):
    """Base, shoulder and elbow go loose; the wrist keeps the pen at its drawing angle while a person guides the arm.
    Returns the tip at the near left and near right corners. Every joint holds again at the end, whatever happens."""
    from so101_draw.controller import read_joints
    from so101_draw.kinematics import tip_positions
    start = read_joints(bus); total, roll, wrist = start[1:4].sum(), start[4], start[3]
    found, last, since, t0 = [], start, time.time(), time.time()
    try:
        bus.disable_torque(LOOSE); print("loose: guide the pen to the near LEFT corner", flush=True)
        while len(found) < 2:
            if time.time() - t0 > seconds:
                raise SystemExit("ran out of time; the arm is holding again")
            q = read_joints(bus); tip = tip_positions(q)
            wrist += float(np.clip(total - q[1] - q[2] - wrist, -2.5, 2.5))
            bus.sync_write("Goal_Position", {"wrist_flex": float(np.clip(wrist, -100, 100)), "wrist_roll": float(roll)})
            if np.abs(q[:3] - last[:3]).max() > 0.5:
                last, since = q, time.time()
            on_side = tip[1] > 40 if not found else tip[1] < -40
            level = abs(q[1:4].sum() - total) < 4
            if on_side and level and time.time() - since > still:
                found.append(tip); print(["LEFT", "RIGHT"][len(found) - 1], tip.round(1), f"pen angle off by {q[1:4].sum() - total:.1f} deg", flush=True)
                if ding:
                    subprocess.run(["afplay", "/System/Library/Sounds/Glass.aiff"], check=False)
                since = time.time()
            time.sleep(0.03)
    finally:
        now = read_joints(bus)
        bus.sync_write("Goal_Position", dict(zip(LOOSE, map(float, now[:3])))); bus.enable_torque(LOOSE)
        print("holding again", flush=True)
    return found


if __name__ == "__main__":
    p = argparse.ArgumentParser(); p.add_argument("name"); p.add_argument("--size", type=float)
    p.add_argument("--supported", action="store_true", help="a person is holding the arm"); a = p.parse_args()
    if not a.supported:
        sys.exit("someone must hold the arm first; then add --supported")
    from control.port import PORT
    from so101_draw.arm import _open_follower
    with _open_follower(PORT, draw.ARM_ID) as bus:
        draw.ready(bus); one, two = guide(bus)
    wide = np.linalg.norm((one - two)[:2])
    print(f"near edge measures {wide:.0f} mm (A4 is 297, Letter 279, Legal 356)", flush=True)
    if not 260 < wide < 440:
        sys.exit("that is not a sheet of paper; readings rejected")
    left, up, tilt, size, gap, _ = place(a.name, one, two, a.size)
    print(f"--left {left} --up {up} --tilt {tilt} --size {size} | nearest edge {gap} mm")
