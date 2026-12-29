"""Draw with the SO-101 arm. The same command always gives the same pen path. No AI needed.

  python draw.py list                    what it can draw
  python draw.py simulate canton         picture of the plan and of the expected ink (no arm)
  python draw.py status                  temperatures, motors on or off (no motion)
  python draw.py hold                    motors on, in place, while you hold the arm
  python draw.py measure canton          touch the USED sheet to find the paper height
  python draw.py draw canton             draw it on the clean sheet
  python draw.py rest                    motors off, while you hold the arm

Any words work too:  python draw.py simulate text "DARA X/GROK BUILD"
Move a drawing:      --left MM --up MM   (use the same numbers for every step)
Resume after a stop: python draw.py draw canton --start N
Ctrl-C stops and lifts the pen.
"""
import argparse, hashlib, json, subprocess, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PAPER = HERE / "out" / "paper_fit.json"   # where the sheet and the real pen tip are, from a photo of touch marks
sys.path[:0] = [str(HERE), str(HERE / "tools")]
from drawings import pearl_river
from drawings import tower_and_text as art
from control import write_page as probing          # chooses the touch points
from control import write_page_v1 as pen           # the drawing controller that worked best on paper
from drawings.block_text import layout
from so101_draw import kinematics
from so101_draw.planner import DEFAULT_PAGE_MM

TAUGHT_TIP = kinematics.TIP_IN_WRIST_MM.copy()
ARM_ID = "dara_follower"
USE_BEND = True       # tools/check_marks.py turns this off to measure the stretch itself
PRESS_PAST_CONTACT = 3.0   # mm; on paper 2 left gaps, 3 was clean, 6 to 9 bent the pen and dragged it
STOP_TEMP = 55        # pause between strokes at this motor temperature (C)
START_MM = 75.0       # begin each touch this far above the taught page, so a longer pen still starts in the air
SETTLE = 30           # the probe needs this many half-millimetre steps of free air before it can feel paper
FIT_MM = 2.5          # height readings may disagree with the fitted surface by this much
STICK = 1.6           # simulated base-joint stick in degrees; matches the real thin-pen "GROK" --steady run (0.46 vs 0.48 mm)
MM_PER_S = 391 / 173  # measured on the "DARA X GROK" run, travel included

DRAWINGS = {          # name: (what it is, strokes in page mm)
    "canton": ("Canton Tower scene for the marker, DARA X GROK in the corner", lambda: art.scene() + art.side_mark()),
    "canton-fine": ("the detailed first scene with a bigger, cleaner tower, DARA X GROK in the corner; THIN PEN ONLY",
                    lambda: art.fine_scene() + art.side_mark(cap=8)),
    "canton-plain": ("canton-fine without any words; THIN PEN ONLY", art.fine_scene),
    "canton-tower": ("only the detailed tower, a quick test; THIN PEN ONLY", art.twisted_tower),
    "canton-sketch": ("tower with a hatched sun and ripples; draw it sideways with --tilt 95; THIN PEN ONLY", art.sketch),
    "pearl-river": ("the tower at sunset over the Pearl River, a full picture, drawn sideways; THIN PEN ONLY", pearl_river.scene),
    "pearl-river-wide": ("the same view as a wide picture for a horizontal page; THIN PEN ONLY", pearl_river.wide_scene),
    "pearl-river-color": ("pearl-river-wide without the sun and clouds, to colour in by hand; THIN PEN ONLY",
                          lambda: [p for p in pearl_river.wide_scene() if p[0] not in ("sun", "cloud")]),
    "canton-original": ("the first 158-stroke scene, unchanged; THIN PEN ONLY", art.original),
    "tower": ("the marker scene without words", art.scene),
    "dara-x-grok": ("DARA X / GROK only", lambda: layout("DARA X/GROK", max_cap=18)[0]),
    "dara-x-grok-build": ("DARA X / GROK BUILD only", lambda: layout("DARA X/GROK BUILD")[0]),
}


BIG = dict(size=1.4, left=40.0, up=10.0)   # about 20 x 15 cm, the most that is comfortably in reach
PLACES = {"canton": BIG, "canton-fine": {**BIG, "pen": 0.6}, "tower": BIG,
          "pearl-river-wide": dict(size=1.75, left=-24.0, up=-30.0, pen=0.6, tilt=5.0),
          "pearl-river-color": dict(size=1.75, left=-24.0, up=-30.0, pen=0.6, tilt=5.0),
          "pearl-river": dict(size=1.8, left=-22.0, up=-30.0, pen=0.6, tilt=95.0),
          "canton-sketch": dict(size=1.4, left=20.0, up=0.0, pen=0.6, tilt=95.0),
          "canton-plain": {**BIG, "pen": 0.6}, "canton-original": {**BIG, "pen": 0.6}}


class Job:
    """One drawing at one place on the page. Built the same way every time."""

    def __init__(self, name, words=None, left=None, up=None, size=None, pen_mm=None, steady=False, tilt=None, paper=False):
        if name == "text":
            if not words:
                sys.exit('give the words, for example: text "HELLO/WORLD"')
            parts, name = layout(words)[0], "text-" + "".join(c if c.isalnum() else "-" for c in words.lower())
        elif name in DRAWINGS:
            parts = DRAWINGS[name][1]()
        else:
            sys.exit(f"unknown drawing {name!r}; try: python draw.py list")
        place = {"left": 0.0, "up": 0.0, "size": 1.0, "pen": 2.0, **PLACES.get(name, {})}
        self.paper = json.loads(PAPER.read_text()) if paper else None
        if paper:  # centred and level on the measured sheet unless told otherwise
            place.update(left=0.0, up=0.0, tilt=0.0, size=1.6)
        left, up = (place[k] if v is None else v for k, v in (("left", left), ("up", up)))
        self.size, self.pen_mm = size or place["size"], pen_mm or place["pen"]
        self.name, self.shift, self.steady = name, np.array([left, up], float), steady
        self.names = [n for n, _ in parts]
        self.strokes = [np.asarray(s, float) / DEFAULT_PAGE_MM for _, s in parts]
        pts = np.vstack(self.strokes)
        if pts.min() < 0.005 or pts.max() > 0.995:
            sys.exit("drawing does not fit the page")
        tilt = place.get("tilt", 0.0) if tilt is None else tilt
        if tilt:  # clockwise on the paper, about the page middle
            c, s = np.cos(np.radians(tilt)), np.sin(np.radians(tilt)); mid = DEFAULT_PAGE_MM / 2
            self.strokes = [((q * DEFAULT_PAGE_MM - mid) @ [[c, s], [-s, c]] + mid) / DEFAULT_PAGE_MM for q in self.strokes]
        self.tilt = tilt
        self.mm = sum(np.linalg.norm(np.diff(s * DEFAULT_PAGE_MM, axis=0), axis=1).sum() for s in self.strokes) * self.size
        # Heights belong to one exact drawing in one exact place.
        # Stiffer joints sag less, so steady and standard heights must not be mixed.
        blob = b"".join(s.round(6).tobytes() for s in self.strokes) + np.r_[self.shift, self.size, steady].tobytes()
        if steady:
            from control import write_page_steady
            blob += np.array(list(write_page_steady.GAINS.values()), float).tobytes()
        if self.paper:
            pts = np.vstack(self.strokes) * DEFAULT_PAGE_MM
            self.paper["mid"] = ((pts.min(0) + pts.max(0)) / 2).tolist()
            if USE_BEND and "bend" in self.paper:
                self.strokes = [unbend(pen.dense(s), self.paper, self.shift, self.size) for s in self.strokes]
            blob = b"".join(s.round(6).tobytes() for s in self.strokes) + blob + json.dumps(self.paper, sort_keys=True).encode()
        self.key = hashlib.sha256(blob).hexdigest()[:16]
        self.out = HERE / "out" / "draw" / name
        self.out.mkdir(parents=True, exist_ok=True)

    def page(self, coef):
        taught_tip()
        return place_page(pen.Page(np.asarray(coef, float)), self.shift, self.size, self.paper)

    def touches(self):
        """Touch points on the strokes, each with its straight-down path."""
        from control.probe_page import DEEPEST_MM
        heights, p = np.arange(START_MM, DEEPEST_MM - 1e-9, -0.5), self.page(np.zeros(5))
        return [(uv, np.vstack([p.pose(uv, h)[0] for h in heights]), heights) for uv in probing.probe_points(self.strokes)]

    def check(self, coef=(15.0, 0, 0, 0, 0)):
        """Every point must be reachable, both pressed down and lifted."""
        p = self.page(coef)
        try:
            for s in self.strokes:
                p.pose(pen.dense(s), -8), p.pose(pen.dense(s), 21)
            self.touches()
        except ValueError:
            sys.exit("the arm cannot reach all of it there; try smaller --left / --up values")

    def describe(self):
        return (f"{self.name}: {len(self.strokes)} strokes, {self.mm:.0f} mm, about {self.mm / MM_PER_S / 60:.0f} min, "
                f"left {self.shift[0]:g} up {self.shift[1]:g} size {self.size:g} tilt {self.tilt:g}, "
                f"{'steady' if self.steady else 'standard'}, id {self.key}")


def window_middle(paper):
    """Middle of the paper left visible by the tape, in mm right of and away from the sheet's near-left corner."""
    w = np.array(paper["window"])
    return np.array([(w[[0, 3], 0].max() + w[[1, 2], 0].min()) / 2, (w[2:, 1].max() + w[:2, 1].min()) / 2])


def bend_terms(at):
    """Shift, stretch and twist, for sheet points in mm."""
    x, y = ((np.atleast_2d(at) - [155, 100]) / 100).T
    return np.c_[np.ones_like(x), x, y, x * y]


def unbend(uv, paper, shift, size):
    """Aim slightly off on purpose, so the pen lands where the drawing wants it. paper["bend"] is the measured miss."""
    flip, mid, middle = np.array([1, -1]), np.array(paper["mid"]) + shift / size, window_middle(paper)
    want = (uv * DEFAULT_PAGE_MM - mid) * size * flip + middle
    aim = want
    for _ in range(20):
        aim = want - bend_terms(aim) @ np.array(paper["bend"])
    return ((aim - middle) * flip / size + mid) / DEFAULT_PAGE_MM


def taught_tip():
    """The taught page can only be read with the pen position it was taught with."""
    kinematics.TIP_IN_WRIST_MM = TAUGHT_TIP.copy()


def place_page(p, shift, size, paper=None):
    """Move the page (left, up in real mm) and stretch it evenly about its middle.
    `paper` (out/paper_fit.json) replaces the taught page: real pen tip, flat table, one fixed wrist pose."""
    if paper:
        kinematics.TIP_IN_WRIST_MM = np.array(paper["tip"])
        p.grid = np.broadcast_to(np.array(paper["pose"]), p.grid.shape).copy()
        p.surface = np.zeros((3, 3, 3)); p.surface[..., 2] = paper["z0"]
        t = np.radians(paper["angle"])
        right, away = np.array([np.sin(t), -np.cos(t)]), np.array([np.cos(t), np.sin(t)])
        x, y = window_middle(paper)
        p.center = np.array(paper["corner"]) + right * x + away * y
        p.mid, p.turn = np.array(paper["mid"]), np.array([right, -away])
    p.mid = p.mid + np.asarray(shift) / size
    p.turn = p.turn * size
    return p


# ---------- simulation (never opens the arm) ----------

def _simulate_stroke(task):
    stroke, shift, size, steady, paper, seed, stick = task
    import simulate_contact as sim
    mod = sim.load(str(HERE / "control" / ("write_page_steady.py" if steady else "write_page_v1.py"))); base = mod.Page

    class Shifted(base):
        def __init__(self, coef=None):
            taught_tip(); super().__init__(coef); place_page(self, shift, size, paper)
    mod.Page = Shifted
    sim.INK.clear()
    stats = sim.run(mod, [stroke], stick, list(mod.GAINS.values()) if steady else 16, seed, measured=True)[0]
    want, ink = sim.INK[0]
    p = mod.Page(np.zeros(5))
    return stats, (ink - p.center) @ p.turn.T / size ** 2 + p.mid  # ink in page mm


def simulate(job, seed=0, stick=STICK):
    tasks = [(s, job.shift, job.size, job.steady, job.paper, seed * 1000 + i, stick) for i, s in enumerate(job.strokes)]
    with ProcessPoolExecutor(max_workers=4) as pool:
        done = list(pool.map(_simulate_stroke, tasks))
    return np.array([d[0] for d in done]), [d[1] for d in done]


def picture(job, inks, path, scale=8):
    from PIL import Image, ImageDraw
    w, h = (DEFAULT_PAGE_MM * scale).astype(int)
    im = Image.new("RGB", (w, 2 * h + 20), "white"); d = ImageDraw.Draw(im); r = max(1.0, job.pen_mm / job.size * scale / 2)

    def ink(line, dy):
        pts = [(x * scale, y * scale + dy) for x, y in line]
        for a, b in zip(pts, pts[1:]):
            if np.hypot(a[0] - b[0], a[1] - b[1]) < 5 * scale:
                d.line([a, b], fill="black", width=max(1, int(2 * r)))
        for x, y in pts:
            d.ellipse((x - r, y - r, x + r, y + r), fill="black")
    for s in job.strokes:
        ink(pen.dense(s) * DEFAULT_PAGE_MM, 0)
    d.rectangle((0, h, w, h + 20), fill="orange")
    for k in inks:
        ink(k, h + 20)
    im.save(path)


# ---------- arm ----------

def confirm(question, word, yes):
    if yes:
        return
    if input(f"{question}\nType {word!r} to go on: ").strip().lower() != word:
        sys.exit("stopped, nothing moved")


def temps(bus):
    return bus.sync_read("Present_Temperature", normalize=False)


def ready(bus):
    """Refuse to start unless the arm is cool, powered and holding still. Returns its joint goal."""
    from control.probe_page import MAX_TEMP
    from so101_draw.controller import read_joints
    t = temps(bus)
    if max(t.values()) >= MAX_TEMP:
        sys.exit(f"too warm ({max(t.values())} C, limit {MAX_TEMP}). Rest the arm: python draw.py rest")
    if any(v != 1 for v in bus.sync_read("Torque_Enable", normalize=False).values()):
        sys.exit("motors are off. Lift the arm over the paper, then: python draw.py hold")
    goal = read_joints(bus, "Goal_Position")
    if np.abs(goal - read_joints(bus)).max() > 3.5:
        sys.exit("the arm is not where it should be holding")
    return goal


def lift(bus):
    from control.probe_page import send
    from so101_draw.controller import read_joints
    from so101_draw.kinematics import solve_tip, tip_positions
    m = read_joints(bus)
    for q in np.linspace(m, solve_tip(tip_positions(m)[None] + [0, 0, 30], m[None])[0], 30):
        send(bus, q); time.sleep(0.04)


def set_gains(bus, gains):
    for joint, value in gains.items():
        bus.write("P_Coefficient", joint, int(value), normalize=False)
    got = bus.sync_read("P_Coefficient", normalize=False)
    if any(got[j] != v for j, v in gains.items()):
        raise RuntimeError(f"joint stiffness is {got}, wanted {gains}")


def first_contact(rows, give=0.6):
    """Commanded height where the pen first felt paper. The detector itself only fires 1 to 8 mm later.
    `give` is how much of the push the arm yields; fixed, because fitting it per touch locks onto noise.
    0.6 agrees with the paper: buildings and ripples drawn 3 mm below this were solid and undistorted."""
    c = np.array([r["cmd"] for r in rows])[-60:]; lag = np.array([r["z"] for r in rows])[-60:] - c
    best = (np.inf, c[-1])
    for k in range(5, len(c) - 1):   # steady sag in the air, then a bend where the paper pushes back
        y = lag - give * np.maximum(0, c[k] - c); A = np.c_[np.ones(len(c)), c]
        best = min(best, (((y - A @ np.linalg.lstsq(A, y, rcond=None)[0]) ** 2).sum(), c[k]))
    return float(best[1])


def height_map(uvs, heights):
    """Smooth surface near every touch: a plane that may curve away from the arm. One bad touch cannot bend it much."""
    def terms(q):
        q = np.atleast_2d(q); return np.c_[np.ones(len(q)), q, q[:, 1] ** 2]
    w = np.linalg.lstsq(terms(uvs), np.array(heights, float), rcond=None)[0]
    return lambda q: terms(q) @ w


def drawing_page(job, saved):
    """The page with the measured paper height under every point."""
    if not job.paper:
        return job.page(saved["coef"])
    page, high = job.page(np.zeros(5)), height_map(saved["at"], saved["contact"])
    flat = page.pose
    page.pose = lambda uv, above, shift=(0.0, 0.0): flat(uv, above + high(uv), shift)
    return page


def measure(job, bus):
    from control.probe_page import move, probe
    here, found, uvs = ready(bus), [], []
    logs = []; joints = []  # kept so the pen tip can be refitted from a photo of the marks
    for uv, path, heights in job.touches():
        move(bus, here, path[0], 20); here = path[0]; time.sleep(0.3)
        touch, rows = probe(bus, path, heights, 0.0); logs.append(rows)
        (job.out / f"touch-{len(found) + 1}.json").write_text(json.dumps(rows))
        if touch is None:
            sys.exit("no paper found; nothing saved")
        if touch["cmd"] >= heights[SETTLE] - 1.0:
            sys.exit("the pen touched before it had any free air, so it sticks out too far. "
                     "Pen is up, nothing saved. Push the pen up in the gripper and measure again")
        joints.append(touch.get("measured")); found.append(touch["cmd"]); uvs.append(uv); print(f"touch {len(found)}: {touch['cmd']:.1f} mm, pen stopped at height {touch.get('z', 0):.0f}", flush=True)
        subprocess.Popen(["afplay", "/System/Library/Sounds/Glass.aiff"])
    terms = {3: 3, 6: 4}.get(len(uvs), 5)
    basis = pen.basis(np.array(uvs))[:, :terms]
    fit = np.linalg.lstsq(basis, np.array(found), rcond=None)[0]
    miss = np.abs(np.array(found) - basis @ fit).max()
    if miss > FIT_MM:
        sys.exit(f"height readings disagree by {miss:.1f} mm; nothing saved. Flatten the paper and repeat")
    (job.out / "heights.json").write_text(json.dumps(dict(
        key=job.key, coef=np.r_[fit, np.zeros(5 - terms)].tolist(), touch=found, joints=joints, at=np.array(uvs).tolist(), contact=[first_contact(r) for r in logs], time=time.time())))
    print(f"saved; readings agree within {miss:.1f} mm")


def saved_heights(job):
    f = job.out / "heights.json"
    saved = json.loads(f.read_text()) if f.exists() else {}
    if saved.get("key") != job.key:
        sys.exit("no height readings for this exact drawing and place; run measure first")
    return saved


def pick(total, start=0, count=None, only=None):
    """Which strokes to draw, counted from 0. `only` uses the numbers printed while drawing (from 1)."""
    if only:
        try:
            todo = [int(n) - 1 for n in only.split(",")]
        except ValueError:
            sys.exit("--only wants numbers, for example 3,7,8")
    else:
        todo = list(range(start, total if count is None else min(total, start + count)))
    if not todo or min(todo) < 0 or max(todo) >= total:
        sys.exit(f"no such stroke; this drawing has {total}")
    return todo


def draw(job, bus, todo):
    here, saved, t0 = ready(bus), saved_heights(job), time.time()
    if job.paper and "contact" not in saved:
        sys.exit("these heights are from before first contact was recorded; run measure again")
    page, writer = drawing_page(job, saved), pen
    if job.steady:
        from control import write_page_steady as writer
    if job.paper:
        writer.PRESS_MM = PRESS_PAST_CONTACT
    for i in todo:
        if max(temps(bus).values()) >= STOP_TEMP:
            sys.exit(f"too warm; pen is up. Rest the arm, leave the paper, then resume with --start {i}")
        try:
            want, got, here = writer.draw_stroke(bus, page, job.strokes[i], here)
        except BaseException:
            print(f"stopped in stroke {i}; lifting the pen", flush=True)
            lift(bus)
            raise
        (job.out / f"stroke-{i:03d}.json").write_text(json.dumps(dict(want=want.tolist(), got=got.tolist())))
        print(f"{i + 1}/{len(job.strokes)} {job.names[i]}: {pen.cross_track(want, got).mean():.1f} mm off line, "
              f"{time.time() - t0:.0f} s", flush=True)
    if len(todo) < len(job.strokes):
        print("batch done, pen is up. Look at the paper; redraw misses with --only, go on with --start")
    print("done; pen is up and the arm is holding itself. Rest it soon: python draw.py rest")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("cmd", choices=["list", "simulate", "check-sim", "status", "hold", "measure", "draw", "rest"])
    p.add_argument("name", nargs="?", default="canton"); p.add_argument("words", nargs="?")
    p.add_argument("--left", type=float); p.add_argument("--up", type=float)
    p.add_argument("--size", type=float, help="1 is 14 x 11 cm; 1.4 is about the largest in reach")
    p.add_argument("--paper", action="store_true", help="centre it on the sheet measured in out/paper_fit.json")
    p.add_argument("--tilt", type=float, help="turn the drawing clockwise, in degrees")
    p.add_argument("--pen", type=float, help="line width in mm, for the picture only")
    p.add_argument("--steady", action="store_true", help="less wobble in simulation; not proven on paper yet")
    p.add_argument("--start", type=int, default=0, help="first stroke, counted from 0")
    p.add_argument("--count", type=int, help="draw this many strokes, then stop so you can look")
    p.add_argument("--only", help="redraw just these, by the numbers printed while drawing, e.g. 3,7,8")
    p.add_argument("--seed", type=int, default=0, help="simulate a different run of bad luck")
    p.add_argument("--yes", action="store_true", help="skip the typed safety check")
    a = p.parse_args(argv)

    if a.cmd == "list":
        for n, (what, _) in DRAWINGS.items():
            print(f"{n:18} {what}")
        return print(f'{"text WORDS":18} any capital letters it knows; "/" starts a new line')
    if a.cmd == "check-sim":
        return check_sim()
    if a.cmd in ("simulate", "measure", "draw"):
        job = Job(a.name, a.words, a.left, a.up, a.size, a.pen, a.steady, a.tilt, a.paper); job.check(); print(job.describe())
        if a.cmd == "simulate":
            stats, inks = simulate(job, a.seed); f = job.out / ("simulated-steady.png" if job.steady else "simulated.png"); picture(job, inks, f)
            print(f"pen off line {stats[:, 0].mean():.1f} mm on average, ink covers {100 * stats[:, 6].mean():.0f}% of the lines")
            return print(f"top: plan, bottom: expected ink -> {f.relative_to(HERE)}")
        if a.cmd == "draw":
            age = (time.time() - saved_heights(job)["time"]) / 60
            todo = pick(len(job.strokes), a.start, a.count, a.only)
            confirm(f"Heights are {age:.0f} min old. Paper flat, marker and base not moved since, hands clear?", "clear", a.yes)
        else:
            confirm("Used sheet down, marker uncapped, hands clear? It leaves a few dots.", "clear", a.yes)

    from control.port import PORT
    from so101_draw.arm import _open_follower, release_arm
    if a.cmd == "hold":
        confirm("Hold the arm still with the pen about 5 cm above the paper.", "holding", a.yes)
        import runpy
        sys.argv = ["hold_here.py", "--supported"]
        runpy.run_path(str(HERE / "tools" / "hold_here.py"), run_name="__main__")
        return print("let go slowly")
    if a.cmd == "rest":
        confirm("Hold the arm up. It goes limp when the motors turn off.", "holding", a.yes)
        return release_arm(PORT, ARM_ID, supported=True)
    with _open_follower(PORT, ARM_ID) as bus:
        if a.cmd == "status":
            on = all(v == 1 for v in bus.sync_read("Torque_Enable", normalize=False).values())
            return print("motors", "on" if on else "off", "| temperatures C", temps(bus))
        before = bus.sync_read("P_Coefficient", normalize=False)
        try:
            if job.steady:
                from control import write_page_steady
                ready(bus); set_gains(bus, write_page_steady.GAINS); time.sleep(0.5)
            measure(job, bus) if a.cmd == "measure" else draw(job, bus, todo)
        finally:
            if job.steady:
                set_gains(bus, before)


def check_sim():
    """Compare the simulator with the logged "DARA X GROK" run on the real arm."""
    logs = [json.loads(f.read_text()) for f in sorted((HERE / "out/dara_x_grok_line25").glob("stroke-*.json"))]
    real = [pen.cross_track(np.array(d["want"]), np.array(d["got"])).mean() for d in logs]
    job = Job("text", "DARA X GROK", -25, 34)
    print(f"real arm: {np.mean(real):.2f} mm off line (worst stroke {max(real):.2f})")
    for stick in (0.8, 1.2, 1.8, 2.4):
        s, _ = simulate(job, 0, stick)
        print(f"simulated, stick {stick}: {s[:, 0].mean():.2f} (worst {s[:, 0].max():.2f}), ink covers {100 * s[:, 6].mean():.0f}%", flush=True)


if __name__ == "__main__":
    main()
