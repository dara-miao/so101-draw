"""Draw real pieces of the picture, each pressed a different depth past first contact, to choose the pen pressure.

  python tools/press_test.py             plan and dry run on a fake arm
  python tools/press_test.py --execute   draw them (motors on, --paper sheet in place, hands clear)
Uses the buildings left of the tower, lightest on the far left. TOUCH holds first-contact heights from
tools/contact_from_touches.py for the four touches around them.
"""
import json, sys, time
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import draw
from control import write_page_steady as writer

PUSH = (2.0, 3.0)                                # mm past first contact, one building each
TOUCH = {4: 21.0, 5: 20.5, 7: 24.0, 8: 25.5}     # touch number: commanded height at first contact


def pieces(job):
    """The four leftmost buildings, as stroke numbers from 0, left to right."""
    middle = {i: np.asarray(job.strokes[i])[:, 0].mean() for i, n in enumerate(job.names) if n == "city"}
    return sorted(sorted(middle, key=middle.get)[:4])


def contact(job):
    """Height of first contact at any page point, exact at the four touches (shift, slopes and twist)."""
    uv = np.array([job.touches()[n - 1][0] for n in TOUCH]); f = lambda q: np.c_[np.ones(len(q)), q, q[:, 0] * q[:, 1]]
    c = np.linalg.solve(f(uv), np.array(list(TOUCH.values())))
    return lambda q: f(np.atleast_2d(q)) @ c


def run(job, bus, here):
    high, logs = contact(job), []
    for push, i in zip(PUSH, pieces(job)):
        s = job.strokes[i]; h = high(s); fit = np.linalg.lstsq(np.c_[np.ones(len(s)), s], h, rcond=None)[0]
        page = job.page((*fit, 0, 0)); writer.PRESS_MM = push
        try:
            want, got, here = writer.draw_stroke(bus, page, s, here)
        except BaseException:
            draw.lift(bus); raise
        logs.append(dict(stroke=i, push=push, want=want.tolist(), got=got.tolist()))
        print(f"building {i + 1} ({len(s)} points): {push} mm past contact (contact {h.min():.1f} to {h.max():.1f}), "
              f"motors {writer.cross_track(want, got).mean():.1f} mm off line", flush=True)
    return logs, here


if __name__ == "__main__":
    job = draw.Job("pearl-river-wide", steady=True, paper=True)
    if "--execute" not in sys.argv:
        page = job.page((21.0, 0, 0, 0, 0)); now = [page.pose(job.strokes[pieces(job)[0]][0], 40)[0][0]]; low = [99.0]
        def send(bus, q):
            now[0] = np.array(q, float); low[0] = min(low[0], writer.tip_positions(now[0])[2])
        with patch.object(writer, "send", send), patch.object(writer, "read_joints", lambda b, *a: now[0]), \
             patch.object(writer, "guard", lambda *a: None), patch.object(writer.time, "sleep", lambda s: None), \
             patch("control.probe_page.send", send), patch("control.probe_page.read_joints", lambda b, *a: now[0]), \
             patch("control.probe_page.guard", lambda *a: None), patch("control.probe_page.time.sleep", lambda s: None):
            run(job, None, now[0])
        print("lowest command", round(low[0], 1), "| contact is near", round(job.paper["z0"] + 21)); sys.exit()
    from control.port import PORT
    from so101_draw.arm import _open_follower
    with _open_follower(PORT, draw.ARM_ID) as bus:
        before = bus.sync_read("P_Coefficient", normalize=False); here = draw.ready(bus)
        try:
            draw.set_gains(bus, writer.GAINS); time.sleep(0.5)
            logs, _ = run(job, bus, here)
            (job.out / "press_test.json").write_text(json.dumps(logs))
        finally:
            draw.set_gains(bus, before)
        print("done, pen up; hottest", max(draw.temps(bus).values()))
