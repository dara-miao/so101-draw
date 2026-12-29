"""Point at the corners of the picture with the pen in the air, so the paper can be slid to match.

  python tools/show_place.py pearl-river-wide            prints the plan only
  python tools/show_place.py pearl-river-wide --execute  moves the arm (motors must already be on)
"""
import argparse, subprocess, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import draw

HOVER = 65.0  # mm above the taught page; the arm sags below this, so check the pen is clear


def spots(job):
    """Near left, near right, far right, far left of the picture's own box."""
    p = np.vstack(job.strokes) * draw.DEFAULT_PAGE_MM; t = np.radians(job.tilt); mid = draw.DEFAULT_PAGE_MM / 2
    turn = np.array([[np.cos(t), np.sin(t)], [-np.sin(t), np.cos(t)]])
    q = (p - mid) @ turn.T; (x0, y0), (x1, y1) = q.min(0), q.max(0)
    box = np.array([(x0, y1), (x1, y1), (x1, y0), (x0, y0)])
    return ("near left", "near right", "far right", "far left"), (box @ turn + mid) / draw.DEFAULT_PAGE_MM


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("name"); a.add_argument("--execute", action="store_true")
    a.add_argument("--wait", type=float, default=12.0); a.add_argument("--only", type=int, default=2, help="how many corners"); [a.add_argument("--" + k, type=float) for k in ("left", "up", "tilt", "size")]; a = a.parse_args()
    job = draw.Job(a.name, None, a.left, a.up, a.size, None, True, a.tilt); page = job.page(np.zeros(5)); names, uv = spots(job)
    goals = [page.pose(u, HOVER)[0][0] for u in uv]; xy = np.vstack([page.pose(u, HOVER)[1][0] for u in uv])
    w, d = np.linalg.norm(xy[1, :2] - xy[0, :2]), np.linalg.norm(xy[2, :2] - xy[1, :2])
    print(job.describe()); print(f"picture {w:.0f} x {d:.0f} mm; on A4 leave {(297 - w) / 2:.0f} mm left and right, {(210 - d) / 2:.0f} mm near and far")
    for n, q in zip(names, xy):
        print(n, q.round())
    if not a.execute:
        sys.exit()
    from control.probe_page import move
    from control.port import PORT
    from so101_draw.arm import _open_follower
    with _open_follower(PORT, draw.ARM_ID) as bus:
        here = draw.ready(bus)
        for n, g in list(zip(names, goals))[:a.only]:
            move(bus, here, g, 20); here = g; print("pointing at", n, flush=True)
            subprocess.run(["afplay", "/System/Library/Sounds/Glass.aiff"], check=False); time.sleep(a.wait)
        print("hottest", max(draw.temps(bus).values()))
