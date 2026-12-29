"""Point to a spot by hand (motors off) and get the --left / --up that centre a word there. Never moves the arm.

  python tools/aim.py GROK --size .5
"""
import argparse, glob, json, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import draw
from control.port import PORT
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints
from so101_draw.kinematics import tip_positions

p = argparse.ArgumentParser(); p.add_argument("words"); p.add_argument("--size", type=float, default=0.5)
p.add_argument("--rows", type=int, default=2); p.add_argument("--gap", type=float, default=36); a = p.parse_args()
with _open_follower(PORT, "dara_follower") as bus:
    one = read_joints(bus); time.sleep(0.5); two = read_joints(bus)
    print("motors on:", any(bus.sync_read("Torque_Enable", normalize=False).values()), "| hottest", max(draw.temps(bus).values()))
tip = tip_positions(two); print("tip", tip.round(), "| moved while reading", np.abs(one - two).max().round(1), "deg")
ink = np.vstack([np.array(json.load(open(f))["got"])[:, :2] for f in glob.glob("out/**/stroke-*.json", recursive=True)])


def box(left, up):
    j = draw.Job("text", a.words, left, up, a.size); q = j.page(np.zeros(5))
    return j, np.vstack([q.pose(draw.pen.dense(s), 0)[1][:, :2] for s in j.strokes])


j, xy = box(0, 0); turn = draw.pen.Page(np.zeros(5)).turn
left, up = (-(tip[:2] - (xy.min(0) + xy.max(0)) / 2) @ turn.T).round(1) * 1.0
for r in range(a.rows):
    u = up - r * a.gap
    try:
        j, xy = box(left, u); j.check(); reach = "in reach"
    except (SystemExit, ValueError) as e:
        print(f"row {r + 1}: --left {left:g} --up {u:g} OUT OF REACH ({e})"); continue
    print(f"row {r + 1}: --left {left:g} --up {u:g} {reach}, x {xy[:, 0].min():.0f}-{xy[:, 0].max():.0f} y {xy[:, 1].min():.0f}-{xy[:, 1].max():.0f}, "
          f"{np.sqrt(((xy[:, None] - ink[None]) ** 2).sum(2)).min():.0f} mm from old ink")
