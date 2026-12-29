"""Practice a word in blank space with write_page_v1, the version Dara picked.

  python tools/practice_word.py GROK --left 50 --up -20 -o out/x [--execute]
"""
import argparse, glob, json, sys, time
from pathlib import Path
import numpy as np
from control import write_page as new
from control import write_page_v1 as v1
from drawings.block_text import FONT, GAP, width
from control.probe_page import MAX_TEMP, move, probe
from control.port import PORT
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints
from so101_draw.kinematics import solve_tip, tip_positions
from so101_draw.planner import DEFAULT_PAGE_MM, blend_grid

p = argparse.ArgumentParser(); p.add_argument("word"); p.add_argument("-o", "--out", required=True)
p.add_argument("--left", type=float, default=50.0); p.add_argument("--up", type=float, default=10.0)
p.add_argument("--execute", action="store_true"); a = p.parse_args()
Z = 1.8
SHIFT = np.array([a.left, a.up]); new.SHIFT_MM[:] = SHIFT
word, x = [], 0.0
for c in a.word.upper():
    word += [np.array([((x + px) * Z, 18 - py * Z) for px, py in s]) for s in FONT[c]]
    x += width(c) + GAP
w = (x - GAP) * Z
flat = np.array([15.0, 0, 0, 0, 0]); pg = new.Page(flat); pg1 = v1.Page(flat); pg1.mid = pg1.mid + SHIFT
old = np.vstack([v1.dense(s) for s in v1.load_strokes("strokes/made_by_grokbuild.json", 1.2)])
ink = [blend_grid(np.stack([pg.surface] * 2), np.c_[old, np.zeros(len(old))])[:, :2]]
ink += [np.array(json.load(open(f))["got"])[:, :2] for f in glob.glob("out/*/stroke-*.json")]
ink = np.vstack(ink)[::3]; best = None
spots = []
thin = np.vstack([new.dense(s / DEFAULT_PAGE_MM)[::6] for s in word]) * DEFAULT_PAGE_MM
for u in np.arange(2, 138 - w, 3):
    for v in np.arange(8, 91, 3):
        xy = (thin + [u, v] - SHIFT - pg.mid) @ pg.turn + pg.center
        gap = np.sqrt(((xy[:, None] - ink[None]) ** 2).sum(2)).min()
        spots.append((min(gap, 12), xy[:, 0].min(), gap, u, v))
for spot in sorted(spots, reverse=True):  # blankest first, then furthest from the base
    both = [[(s + spot[3:]) / DEFAULT_PAGE_MM for s in word]]
    try:
        for s in both[0]:
            pg.pose(new.dense(s), -8), pg.pose(new.dense(s), 21)
    except ValueError:
        continue
    best = (*spot, both)
    break
if best is None: sys.exit("cannot reach any spot")
_, _, gap, u, v, both = best
print('text corners, robot mm', np.vstack([pg.pose(new.dense(s), 0)[1][:, :2] for s in both[0]]).min(0).round(), np.vstack([pg.pose(new.dense(s), 0)[1][:, :2] for s in both[0]]).max(0).round())
print(f"gap to old ink {gap:.0f} mm at u {u:.0f} v {v:.0f}")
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
    n = 3 if len(points) == 3 else 4
    c = np.r_[np.linalg.lstsq(new.basis(np.array(points))[:, :n], np.array(found), rcond=None)[0], np.zeros(5 - n)]
    pg.coef = pg1.coef = c; (out / "heights.json").write_text(json.dumps(dict(coef=c.tolist(), touch=found)))
    gain = bus.sync_read("P_Coefficient", normalize=False)["shoulder_pan"]
    try:
        for name, mod, page, L in (("v1", v1, pg1, both[0]),):
            new.set_pan_gain(bus, 16)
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
