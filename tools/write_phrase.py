"""Write a full phrase with write_page_v1, the version Dara picked.

  python tools/write_phrase.py --probe --execute            measure on the USED sheet
  python tools/write_phrase.py --draw --execute             then write on the clean sheet
  --start N resumes at stroke N. Default is a dry run.
"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
from control import write_page as new
from control import write_page_v1 as v1
from control.probe_page import MAX_TEMP, move, probe
from control.port import PORT
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints
from so101_draw.kinematics import solve_tip, tip_positions

STOP_TEMP = 55  # mid-run limit, checked between letters with the pen up
p = argparse.ArgumentParser()
p.add_argument("--strokes", default="strokes/dara_x_grok_build.json")
p.add_argument("--left", type=float, default=50.0); p.add_argument("--up", type=float, default=10.0)
p.add_argument("--probe", action="store_true"); p.add_argument("--draw", action="store_true")
p.add_argument("--start", type=int, default=0); p.add_argument("--execute", action="store_true")
p.add_argument("-o", "--out", default="out/phrase"); a = p.parse_args()
new.SHIFT_MM[:] = a.left, a.up
flat = np.array([15.0, 0, 0, 0, 0]); pg = new.Page(flat); pg1 = v1.Page(flat); pg1.mid = pg1.mid + new.SHIFT_MM
strokes = new.load_strokes(a.strokes, 1); points = new.probe_points(strokes)
for s in strokes:
    for h in (-8, 21): pg1.pose(v1.dense(s), h)
    assert np.abs(pg.pose(s, 0)[1] - pg1.pose(s, 0)[1]).max() < 1e-6
for q in points: pg.descent(q)
xy = np.vstack([pg1.pose(v1.dense(s), 0)[1][:, :2] for s in strokes])
print(f"{len(strokes)} strokes, {len(points)} touches, robot mm {xy.min(0).round()} to {xy.max(0).round()}")
if not a.execute: sys.exit(print("dry-run only"))
if a.probe == a.draw: sys.exit("choose --probe or --draw")
out = Path(a.out); out.mkdir(parents=True, exist_ok=True); setup = [a.strokes, a.left, a.up]
with _open_follower(PORT, "dara_follower") as bus:
    hot = lambda: max(bus.sync_read("Present_Temperature", normalize=False).values())
    if hot() >= MAX_TEMP: sys.exit(f"too warm: {hot()}")
    if any(x != 1 for x in bus.sync_read("Torque_Enable", normalize=False).values()): sys.exit("torque is not on")
    here = read_joints(bus, "Goal_Position")
    if np.max(np.abs(here - read_joints(bus))) > 3.5: sys.exit("arm is not holding its goal")
    if a.probe:
        found = []
        for q in points:
            path, heights, _ = pg.descent(q); move(bus, here, path[0], 20); here = path[0]; time.sleep(.3)
            t, _ = probe(bus, path, heights, 0.0)
            if t is None: sys.exit("no paper found")
            found.append(t["cmd"]); print("touch", np.round(q, 2), t["cmd"], flush=True)
        n = {3: 3, 6: 4}.get(len(points), 5); B = new.basis(np.array(points))[:, :n]
        fit = np.linalg.lstsq(B, np.array(found), rcond=None)[0]; miss = np.array(found) - B @ fit
        print("fit misses", miss.round(1), "hottest", hot())
        if np.abs(miss).max() > 2.5: sys.exit("height readings disagree; not saved")
        (out / "heights.json").write_text(json.dumps(dict(coef=np.r_[fit, np.zeros(5 - n)].tolist(), setup=setup, touch=found)))
        sys.exit()
    saved = json.loads((out / "heights.json").read_text())
    if saved["setup"] != setup: sys.exit("heights were measured for a different setup")
    pg1.coef = np.array(saved["coef"]); t0 = time.time()
    for i in range(a.start, len(strokes)):
        if hot() >= STOP_TEMP: sys.exit(f"too warm; pen is up. Rest, then resume with --start {i}")
        try:
            want, got, here = v1.draw_stroke(bus, pg1, strokes[i], here)
        except BaseException as e:
            print(f"STOP in stroke {i}: {e}; lifting"); m = read_joints(bus)
            up = solve_tip(tip_positions(m)[None] + [0, 0, 30], m[None])[0]
            for q in np.linspace(m, up, 30): new.send(bus, q); time.sleep(.04)
            raise
        (out / f"stroke-{i:03d}.json").write_text(json.dumps(dict(want=want.tolist(), got=got.tolist())))
        print(f"stroke {i} done, off line {new.cross_track(want, got).mean():.1f} mm, t={time.time() - t0:.0f}s, hottest {hot()}", flush=True)
print("holding, pen up, torque on")
