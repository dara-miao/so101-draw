"""Trace part of a building 2 cm above the paper with several control settings and compare how wavy the motors are.

  python tools/air_tune.py             dry run on a fake arm
  python tools/air_tune.py --execute   move the arm (motors on, hands clear); never touches the paper
With light pressure the ink copies the motor log (photo 2026-12-28-two-buildings), so waves can be tuned without ink.
"""
import json, sys, time
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import draw
from control import write_page_steady as w

NOW = dict(KI=w.KI, KP=w.KP, STEP_MM=w.STEP_MM, LEAD_DEG=w.LEAD_DEG, WAIT_MM=w.WAIT_MM, dither=0.0)
TRY = {"as drawn": {}, "no correction": dict(KI=0.0, KP=0.0), "gentle correction": dict(KI=0.01, KP=0.0),
       "2x speed": dict(STEP_MM=0.4), "2x speed, no correction": dict(STEP_MM=0.4, KI=0.0, KP=0.0),
       "4x speed, no correction": dict(STEP_MM=0.8, KI=0.0, KP=0.0),
       "no correction, tiny shake": dict(KI=0.0, KP=0.0, dither=0.12), "as drawn again": {}}
ABOVE = 20.0   # mm above first contact


def score(want, got):
    """Mean miss, and waviness: sideways error left after removing the slow part, in mm. Corners are left out."""
    want, got = np.asarray(want)[:, :2], np.asarray(got)[:, :2]
    d = np.gradient(want, axis=0); d /= np.maximum(np.linalg.norm(d, axis=1), 1e-9)[:, None]
    turn = np.r_[0, np.linalg.norm(np.diff(d, axis=0), axis=1)] > 0.2
    along = np.r_[0, np.cumsum(np.linalg.norm(np.diff(want, axis=0), axis=1))]
    far = np.array([np.abs(along[turn] - s).min() if turn.any() else 99 for s in along]) > 2.0
    k = np.array([np.argmin(((want - p) ** 2).sum(1)) for p in got]); e = got - want[k]
    side = e[:, 0] * d[k, 1] - e[:, 1] * d[k, 0]; ok = far[k]; s, side = along[k][ok], side[ok]
    slow = np.array([side[np.abs(s - v) < 3.0].mean() for v in s])
    return np.abs(side).mean(), (side - slow).std()


def run(job, bus, here):
    from press_test import contact, pieces
    i = pieces(job)[1]; whole = job.strokes[i]; mm = np.r_[0, np.cumsum(np.linalg.norm(np.diff(whole * draw.DEFAULT_PAGE_MM * job.size, axis=0), axis=1))]
    s = whole[(mm > 20) & (mm < 85)]; high = contact(job)(s).mean(); page = job.page((high, 0, 0, 0, 0))
    out, send, count = [], w.send, [0]
    for name, change in TRY.items():
        set_ = {**NOW, **change}; shake = set_.pop("dither")

        def shaken(b, q):
            count[0] += 1; send(b, np.asarray(q) + shake * (-1) ** count[0] * np.array([1, 1, 1, 0, 0]))
        with patch.multiple(w, **set_, PRESS_MM=-ABOVE, TRAVEL_MM=ABOVE + 5), patch.object(w, "send", shaken):
            t = time.time()
            try:
                want, got, here = w.draw_stroke(bus, page, s, here)
            except BaseException:
                draw.lift(bus); raise
        miss, wave = score(want, got)
        out.append(dict(name=name, miss=miss, wave=wave, s=time.time() - t, want=want.tolist(), got=got.tolist()))
        print(f"{name:28} waves {wave:.2f} mm, off line {miss:.2f} mm, {out[-1]['s']:.0f} s, lowest {got[:, 2].min():.0f}", flush=True)
    return out


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    job = draw.Job("pearl-river-wide", steady=True, paper=True)
    if "--execute" not in sys.argv:
        from press_test import pieces
        now = [job.page((21.0, 0, 0, 0, 0)).pose(job.strokes[pieces(job)[1]][0], 40)[0][0]]
        def send(bus, q): now[0] = np.array(q, float)
        with patch.object(w, "send", send), patch.object(w, "read_joints", lambda b, *a: now[0]), patch.object(w, "guard", lambda *a: None), \
             patch.object(w.time, "sleep", lambda s: None), patch("control.probe_page.send", send), \
             patch("control.probe_page.read_joints", lambda b, *a: now[0]), patch("control.probe_page.guard", lambda *a: None):
            run(job, None, now[0])
        print("contact is near", round(job.paper["z0"] + 21)); sys.exit()
    from control.port import PORT
    from so101_draw.arm import _open_follower
    with _open_follower(PORT, draw.ARM_ID) as bus:
        before = bus.sync_read("P_Coefficient", normalize=False); here = draw.ready(bus)
        try:
            draw.set_gains(bus, w.GAINS); time.sleep(0.5)
            (job.out / "air_tune.json").write_text(json.dumps(run(job, bus, here)))
        finally:
            draw.set_gains(bus, before)
        print("done, pen up; hottest", max(draw.temps(bus).values()))
