"""Draw a stroke file with measured paper height and position feedback.

  python -m control.write_page --strokes FILE                      dry run
  python -m control.write_page --strokes FILE --probe --execute    touch the paper, save heights
  python -m control.write_page --strokes FILE --draw --execute     draw (--start / --count for part)

Probe touches land on the strokes themselves so the ink hides them. Re-probe whenever
the paper or marker moves. Never changes torque or gains. Lifts the pen on any stop.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from control.probe_page import DEEPEST_MM, HIGH_MM, MAX_TEMP, PROFILE, guard, move, probe, send
from control.port import PORT
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints
from so101_draw.kinematics import solve_tip, tip_positions
from so101_draw.planner import DEFAULT_PAGE_MM, blend_grid, load_grid
from so101_draw.strokes import load_plan, stroke_arrays

STEP_MM = 0.4
DT = 0.03
PRESS_MM = 2.0    # command this far below the detected touch
TRAVEL_MM = 16.0  # command this far above the detected touch between strokes
PUSH_MM = 4.0     # how far the paper holds the pen above where it would sag in free air
PUSH_RATE = 0.06  # how fast the height follows the push reading
DEEPEST = -8.0    # never command further than this past the detected touch
KI, KP = 0.08, 0.3
IGNORE_MM = 0.4   # one encoder step is about 0.6 mm at the pen; do not chase less
SLOW_MM = (0.8, 2.5)  # ease off from full speed to MIN_SPEED across this error
MIN_SPEED = 0.15
TOP_SPEED = 0.7   # points (0.4 mm) per control step
CORNER_WAIT = 15
# Extra push in the direction each joint is about to move, to get past sticking.
LEAD_DEG = np.array([0.5, 0.3, 0.3, 0.1, 0.0])
PAN_GAIN = 24     # base joint stiffness while drawing; the old value is put back after
SHIFT_MM = np.array([0.0, 0.0])  # whole drawing moved (left, up) on the paper
LEAN_DEG = 0.0   # turn the text clockwise by this much if it leans left of the paper edge


def load_strokes(path, scale):
    strokes = [np.asarray(uv, float) for _, _, uv in stroke_arrays(load_plan(path))]
    pts = np.vstack(strokes)
    mid = (pts.min(0) + pts.max(0)) / 2
    strokes = [(s - mid) * scale + (mid if scale == 1 else 0.5) for s in strokes]
    pts = np.vstack(strokes)
    if pts.min() < 0.005 or pts.max() > 0.995:
        raise SystemExit(f"scaled drawing leaves the page: {pts.min(0)} {pts.max(0)}")
    return strokes


def dense(stroke):
    out = [stroke[0]]
    for a, b in zip(stroke, stroke[1:]):
        n = max(1, int(np.ceil(np.linalg.norm((b - a) * DEFAULT_PAGE_MM) / STEP_MM)))
        out.extend(np.linspace(a, b, n + 1)[1:])
    return np.array(out)


def probe_points(strokes):
    """Stroke points nearest a 3x3 spread over the drawing."""
    pts = np.vstack([dense(s) for s in strokes])
    lo, hi = pts.min(0), pts.max(0)
    if np.max((hi - lo) * DEFAULT_PAGE_MM) < 40:  # one letter: three touches, flat fit
        want = [lo * [1, 0] + hi * [0, 1], hi, (lo + hi) / 2 * [1, 0] + lo * [0, 1]]
        return [pts[np.argmin(np.linalg.norm((pts - w) * DEFAULT_PAGE_MM, axis=1))] for w in want]
    short = (hi[1] - lo[1]) * DEFAULT_PAGE_MM[1] < 45  # one or two lines of text: two rows
    rows = (lo[1], hi[1]) if short else (lo[1], (lo[1] + hi[1]) / 2, hi[1])
    want = [(u, v) for v in rows for u in (lo[0], (lo[0] + hi[0]) / 2, hi[0])]
    return [pts[np.argmin(np.linalg.norm((pts - w) * DEFAULT_PAGE_MM, axis=1))] for w in want]


def basis(uv):
    u, v = np.atleast_2d(uv).T
    return np.c_[np.ones_like(u), u, v, u * u, v * v]


class Page:
    def __init__(self, coef=None):
        self.grid = load_grid(PROFILE)
        self.surface = tip_positions(self.grid[0].reshape(-1, 5)).reshape(3, 3, 3)
        self.coef = coef
        # The taught points are uneven, which slants letters. Use the best-fit true
        # rectangle for x/y; the taught grid only supplies height and wrist pose.
        g = np.linspace(0, 1, 3)
        page = np.array([(u, v) for v in g for u in g]) * DEFAULT_PAGE_MM
        xy = self.surface.reshape(-1, 3)[:, :2]
        self.mid, self.center = page.mean(0), xy.mean(0)
        a, _, b = np.linalg.svd((page - self.mid).T @ (xy - self.center))
        t = np.radians(-LEAN_DEG)
        turn = np.array([[np.cos(t), np.sin(t)], [-np.sin(t), np.cos(t)]])
        self.turn = a @ b @ turn

    def descent(self, uv, shift=(0.0, 0.0)):
        """Straight down at one point, in the same frame the drawing uses."""
        heights = np.arange(HIGH_MM, DEEPEST_MM - 1e-9, -0.5)
        flat = Page(np.zeros(5))
        poses = [flat.pose(uv, h, shift) for h in heights]
        return np.array([q[0] for q, _ in poses]), heights, poses[0][1][0, 2]

    def pose(self, uv, above_touch, shift=(0.0, 0.0)):
        uv = np.atleast_2d(uv)
        uvh = np.c_[uv, np.zeros(len(uv))]
        want = blend_grid(np.stack([self.surface, self.surface]), uvh)
        want[:, :2] = (uv * DEFAULT_PAGE_MM - SHIFT_MM - self.mid) @ self.turn + self.center
        cmd = want.copy()
        cmd[:, 2] += basis(uv) @ self.coef + above_touch
        cmd[:, :2] += shift
        return solve_tip(cmd, blend_grid(self.grid, uvh)), want


def set_pan_gain(bus, value):
    bus.write("P_Coefficient", "shoulder_pan", int(value), normalize=False)
    got = bus.sync_read("P_Coefficient", normalize=False)["shoulder_pan"]
    if got != value:
        raise RuntimeError(f"base joint gain is {got}, wanted {value}")
    print(f"base joint gain {got}", flush=True)


def cross_track(want, got):
    """Distance from each measured point to the wanted line, ignoring timing."""
    a, b = want[:-1, :2], want[1:, :2]
    d = b - a
    length = np.maximum((d * d).sum(1), 1e-9)
    out = []
    for p in got[:, :2]:
        t = np.clip(((p - a) * d).sum(1) / length, 0, 1)
        out.append(np.linalg.norm(a + t[:, None] * d - p, axis=1).min())
    return np.array(out)


def draw_stroke(bus, page, stroke, here):
    """Returns measured tip points and the last joint goal."""
    pts = dense(stroke)
    start, _ = page.pose(pts[0], TRAVEL_MM)
    move(bus, here, start[0], 20)
    here = start[0]
    drift = np.zeros(2)
    lead = np.zeros(5)
    sag = 0.0

    def step(uv, above, ahead=None):
        nonlocal here, drift, lead
        tip = tip_positions(read_joints(bus))
        _, want = page.pose(uv, above)
        err = want[0, :2] - tip[:2]
        size = np.linalg.norm(err)
        err = err * max(0.0, 1 - IGNORE_MM / max(size, 1e-9))
        drift = np.clip(drift + KI * err, -15, 15)
        push = np.zeros(5)
        if ahead is not None:
            now, soon = page.pose(np.array([uv, ahead]), above)[0]
            push = LEAD_DEG * np.tanh((soon - now) / 0.12)
        lead = lead + 0.25 * (push - lead)
        q, _ = page.pose(uv, above, drift + KP * err)
        q = here + np.clip(q[0] + lead - here, -0.6, 0.6)
        send(bus, q)
        here = q
        time.sleep(DT)
        measured = read_joints(bus)
        guard(bus, q, measured)
        tip = tip_positions(measured)
        cmd_z = want[0, 2] + (basis(uv) @ page.coef)[0] + above
        nonlocal sag
        sag = float(tip[2] - cmd_z)
        return float(np.linalg.norm(want[0, :2] - tip[:2])), tip, want[0]

    air = []
    for i in range(45):  # line up in the air first
        err = step(pts[0], TRAVEL_MM - 5)[0]
        air.append(sag)
        if err < 0.8 and i > 8:
            break
    free = float(np.median(air[-5:]))
    for above in np.linspace(TRAVEL_MM - 5, 1.0, 12):
        step(pts[0], above)
    depth = 1.0
    while depth > DEEPEST:  # feel for firm contact before drawing
        step(pts[0], depth)
        if sag - free >= PUSH_MM:
            break
        depth -= 0.35
    push = PUSH_MM

    def press():
        """Hold the pen against the paper with steady pressure."""
        nonlocal depth, push
        push += 0.3 * (sag - free - push)
        depth = float(np.clip(depth + PUSH_RATE * (push - PUSH_MM), DEEPEST, 4.0))
        return depth

    got, want = [], []
    where, last = 0.0, len(pts) - 1
    d = np.diff(pts * DEFAULT_PAGE_MM, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    corners = [i + 1 for i in range(len(d) - 1) if d[i] @ d[i + 1] < 0.85]
    while where < last:  # glide along the line, easing off instead of stopping
        i = int(where)
        uv = pts[i] + (where - i) * (pts[min(i + 1, last)] - pts[i])
        err, tip, target = step(uv, press(), pts[min(i + 3, last)])
        got.append(tip)
        want.append(target)
        pace = np.clip((SLOW_MM[1] - err) / (SLOW_MM[1] - SLOW_MM[0]), MIN_SPEED, 1.0) * TOP_SPEED
        nxt = where + pace
        corner = next((c for c in corners if where < c <= nxt), None)
        if corner is not None:  # let the pen reach a corner before turning
            for _ in range(CORNER_WAIT):
                err, tip, target = step(pts[corner], press())
                got.append(tip)
                want.append(target)
                if err < SLOW_MM[0]:
                    break
        where = nxt
    want.append(page.pose(pts[-1], 0)[1][0])
    for _ in range(8):
        got.append(step(pts[-1], press())[1])
    for above in np.linspace(depth, TRAVEL_MM, 12):
        q, _ = page.pose(pts[-1], above, drift)
        send(bus, q[0])
        here = q[0]
        time.sleep(DT)
    return np.array(want), np.array(got), here


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--strokes", required=True)
    p.add_argument("--scale", type=float, default=1.2)
    p.add_argument("--probe", action="store_true")
    p.add_argument("--draw", action="store_true")
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--count", type=int)
    p.add_argument("--execute", action="store_true")
    p.add_argument("-o", "--out", default="out/write")
    p.add_argument("--left", type=float, default=0.0, help="move the drawing left, mm")
    p.add_argument("--up", type=float, default=0.0, help="move the drawing up the page, mm")
    a = p.parse_args()
    SHIFT_MM[:] = a.left, a.up
    out = Path(a.out)
    strokes = load_strokes(a.strokes, a.scale)
    points = probe_points(strokes)
    page = Page(np.array([15.0, 0, 0, 0, 0]))
    for s in strokes:  # every pose must be reachable
        for above in (DEEPEST, TRAVEL_MM + 5):
            page.pose(dense(s), above)
    for uv in points:
        page.descent(uv)
    length = sum(np.linalg.norm(np.diff(s * DEFAULT_PAGE_MM, axis=0), axis=1).sum() for s in strokes)
    pts = np.vstack(strokes)
    print(f"{len(strokes)} strokes, {length:.0f} mm of ink, size "
          f"{np.round(np.ptp(pts * DEFAULT_PAGE_MM, axis=0))} mm, probes {np.round(points, 2).tolist()}")
    if not a.execute:
        print("dry-run only")
        return
    if a.probe == a.draw:
        raise SystemExit("choose --probe or --draw")
    out.mkdir(parents=True, exist_ok=True)

    with _open_follower(PORT, "dara_follower") as bus:
        if any(v != 1 for v in bus.sync_read("Torque_Enable", normalize=False).values()):
            raise SystemExit("torque is not on")
        temps = bus.sync_read("Present_Temperature", normalize=False)
        if max(temps.values()) >= MAX_TEMP:
            raise SystemExit(f"too warm: {temps}")
        here = read_joints(bus, "Goal_Position")
        if np.max(np.abs(here - read_joints(bus))) > 3.5:
            raise SystemExit("arm is not holding its goal")

        if a.probe:
            found = []
            for uv in points:
                path, heights, base = page.descent(uv)
                move(bus, here, path[0], 20)
                here = path[0]
                # Sag moves the nib sideways too; aim again so the dot lands on the stroke.
                shift, near = np.zeros(2), int(np.argmin(np.abs(heights - 34)))
                _, target = page.pose(uv, 0.0)
                for _ in range(3):
                    move(bus, here, path[near], 20)
                    here = path[near]
                    time.sleep(0.25)
                    miss_xy = target[0, :2] - tip_positions(read_joints(bus))[:2]
                    shift = np.clip(shift + miss_xy, -15, 15)
                    path, heights, base = page.descent(uv, shift)
                move(bus, here, path[0], 20)
                here = path[0]
                time.sleep(0.2)
                touch, _ = probe(bus, path, heights, base)
                if touch is None:
                    raise SystemExit(f"no paper found at {uv}")
                found.append(touch["cmd"])
                print(f"touch at {np.round(uv, 2)}: {touch['cmd']:.1f}", flush=True)
            terms = {3: 3, 6: 4}.get(len(points), 5)
            fit, *_ = np.linalg.lstsq(basis(np.array(points))[:, :terms], np.array(found), rcond=None)
            coef = np.r_[fit, np.zeros(5 - terms)]
            miss = np.array(found) - basis(np.array(points)) @ coef
            print("fit misses mm", miss.round(1))
            if np.abs(miss).max() > 2.5:
                raise SystemExit("paper height readings disagree; not saved")
            (out / "heights.json").write_text(json.dumps(dict(
                coef=coef.tolist(), points=np.array(points).tolist(), touch=found)) + "\n")
            return

        page.coef = np.array(json.loads((out / "heights.json").read_text())["coef"])
        end = len(strokes) if a.count is None else min(len(strokes), a.start + a.count)
        t0 = time.time()
        old_gain = bus.sync_read("P_Coefficient", normalize=False)["shoulder_pan"]
        set_pan_gain(bus, PAN_GAIN)
        for i in range(a.start, end):
            try:
                want, got, here = draw_stroke(bus, page, strokes[i], here)
            except BaseException as exc:
                print(f"STOP in stroke {i}: {exc}; lifting", flush=True)
                m = read_joints(bus)
                up = solve_tip(tip_positions(m)[None] + [0, 0, 30], m[None])[0]
                for q in np.linspace(m, up, 30):
                    send(bus, q)
                    time.sleep(0.04)
                set_pan_gain(bus, old_gain)
                raise
            ct = cross_track(want, got)
            print(f"stroke {i}: wanted {np.ptp(want[:, :2], axis=0).round(1)} "
                  f"got {np.ptp(got[:, :2], axis=0).round(1)} mm, off line mean {ct.mean():.1f} "
                  f"max {ct.max():.1f}, t={time.time() - t0:.0f}s", flush=True)
            (out / f"stroke-{i:03d}.json").write_text(json.dumps(
                dict(want=want.tolist(), got=got.tolist())) + "\n")
        set_pan_gain(bus, old_gain)
        print("holding, pen up, torque on")


if __name__ == "__main__":
    main()
