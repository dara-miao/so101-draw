"""Write one letter with write_page_v1 (left) and write_page (right) from the same heights.

  python -m experiments.ab_letter R -o out/ab_R [--execute]
"""
import argparse, glob, json, sys, time
from pathlib import Path
import numpy as np
from control import write_page as new
from control import write_page_v1 as v1
from drawings.block_text import FONT, width
from control.probe_page import MAX_TEMP, move, probe
from control.port import PORT
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints
from so101_draw.kinematics import solve_tip, tip_positions
from so101_draw.planner import DEFAULT_PAGE_MM, blend_grid

p = argparse.ArgumentParser(); p.add_argument("letter"); p.add_argument("-o", "--out", required=True)
p.add_argument("--execute", action="store_true"); a = p.parse_args()
Z, SPACE = 1.8, 12.0
SHIFT = np.array([50.0, 10.0]); new.SHIFT_MM[:] = SHIFT
w = width(a.letter) * Z
one = [np.array([(x * Z, 18 - y * Z) for x, y in s]) for s in FONT[a.letter]]
flat = np.array([15.0, 0, 0, 0, 0]); pg = new.Page(flat); pg1 = v1.Page(flat); pg1.mid = pg1.mid + SHIFT
old = np.vstack([v1.dense(s) for s in v1.load_strokes("strokes/made_by_grokbuild.json", 1.2)])
ink = [blend_grid(np.stack([pg.surface] * 2), np.c_[old, np.zeros(len(old))])[:, :2]]
ink += [np.array(json.load(open(f))["got"])[:, :2] for f in glob.glob("out/*/stroke-*.json")]
ink = np.vstack(ink)[::3]; best = None
for u in np.arange(2, 138 - 2 * w - SPACE, 3):
    for v in np.arange(8, 88, 3):
        both = [[(s + [u + k * (w + SPACE), v]) / DEFAULT_PAGE_MM for s in one] for k in (0, 1)]
        try:
            pts = np.vstack([pg.pose(new.dense(s), -8)[1] for L in both for s in L])
            [pg.pose(new.dense(s), 21) for L in both for s in L]
        except ValueError:
            continue
        gap = np.linalg.norm(pts[:, None, :2] - ink[None], axis=2).min()
        if best is None or (min(gap, 14), pts[:, 0].min()) > best[:2]:
            best = (min(gap, 14), pts[:, 0].min(), gap, u, v, both)
_, _, gap, u, v, both = best
print(f"gap to old ink {gap:.0f} mm at u {u:.0f} v {v:.0f}; left = v1 ('made' version), right = newest")
if gap < 7: sys.exit("no blank room")
points = new.probe_points([s for L in both for s in L])
same = np.abs(pg.pose(both[0][0], 0)[1] - pg1.pose(both[0][0], 0)[1]).max(); assert same < 1e-6
[pg.descent(q) for q in points]
if not a.execute: sys.exit(print("dry-run only"))
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
with _open_follower(PORT, "dara_follower") as bus:
    temps = bus.sync_read("Present_Temperature", normalize=False); print("temps", temps)
    if max(temps.values()) >= MAX_TEMP: sys.exit("too warm")
    if any(x != 1 for x in bus.sync_read("Torque_Enable", normalize=False).values()): sys.exit("torque is not on")
    here = read_joints(bus, "Goal_Position"); found = []
    if np.max(np.abs(here - read_joints(bus))) > 3.5: sys.exit("arm is not holding its goal")
    for q in points:
        path, heights, base = pg.descent(q); move(bus, here, path[0], 20); here = path[0]; time.sleep(.3)
        t, _ = probe(bus, path, heights, base)
        if t is None: sys.exit("no paper found")
        found.append(t["cmd"]); print("touch", np.round(q, 2), t["cmd"], flush=True)
    c = np.r_[np.linalg.lstsq(new.basis(np.array(points))[:, :3], np.array(found), rcond=None)[0], 0, 0]
    pg.coef = pg1.coef = c; (out / "heights.json").write_text(json.dumps(dict(coef=c.tolist(), touch=found)))
    gain = bus.sync_read("P_Coefficient", normalize=False)["shoulder_pan"]
    try:
        for name, mod, page, L in (("v1", v1, pg1, both[0]), ("new", new, pg, both[1])):
            new.set_pan_gain(bus, new.PAN_GAIN if name == "new" else 16)
            for i, s in enumerate(L):
                want, got, here = mod.draw_stroke(bus, page, s, here); ct = new.cross_track(want, got)
                print(f"{name} stroke {i}: off line {ct.mean():.1f} mm, still {100*(np.linalg.norm(np.diff(got[:,:2],axis=0),axis=1)<.05).mean():.0f}%", flush=True)
                (out / f"stroke-{name}-{i}.json").write_text(json.dumps(dict(want=want.tolist(), got=got.tolist())))
    except BaseException as e:
        print("STOP", e, "lifting"); m = read_joints(bus); up = solve_tip(tip_positions(m)[None] + [0, 0, 30], m[None])[0]
        for q in np.linspace(m, up, 30): new.send(bus, q); time.sleep(.04)
        raise
    finally:
        new.set_pan_gain(bus, gain)
print("holding, pen up, torque on")
