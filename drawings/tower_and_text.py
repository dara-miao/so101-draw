"""Canton Tower + "DARA X / GROK" in few long strokes, spaced for a ~2 mm marker.

  python -m drawings.tower_and_text -o strokes/canton_dara_x_grok.json [--only tower|text]
"""
import argparse
import numpy as np
from drawings.block_text import FONT, GAP, width
from so101_draw.planner import DEFAULT_PAGE_MM
from so101_draw.strokes import add_polyline, empty_plan, save_plan

CX, BASE, TOP = 22.0, 102.0, 25.0  # tower centre line, foot, roof (page mm, y down)


def half(t):
    """Half width at height t: 0 foot, 1 roof. The waist sits about two thirds up, like the real one."""
    return np.interp(t, np.linspace(0, 1, 9), [13.5, 10.8, 8.6, 6.8, 5.5, 4.9, 5.2, 6.4, 8.0])


def at(t, side):
    """Point on the tower; side runs -1 (left edge) to 1 (right edge). The roof slopes up to the right."""
    return np.array([CX + side * half(t), BASE + (TOP - BASE) * t - 2.5 * side * max(0, t - .8) / .2])


def tower():
    up = np.linspace(0, 1, 30)
    # Closed outline. It starts on the left side and overlaps there, so the landing hides in the line.
    shell = ([at(t, -1) for t in up[up > .25]] + [at(t, 1) for t in up[::-1]]
             + [at(t, -1) for t in up[up < .30]])
    # Lattice: one line bounces edge to edge up the tower, then back down, which leaves open diamonds.
    levels = [0, .37, .70, 1]  # few and wide: more would fill in at the waist
    sides = [-1, 1, -1, 1]
    climb = [at(t, s) for t, s in zip(levels, sides)]
    back = [at(t, -s) for t, s in zip(levels, sides)][::-1]
    lattice = climb + back
    mast = [at(1, 0) + [0, 1], np.array([CX, 5.0])]
    return [("shell", shell), ("lattice", lattice), ("mast", mast)]


def text(lines=("DARA X", "GROK"), x0=52.0, x1=134.0, first=33.0, lead=27.0):
    widths = [sum(map(width, ln)) + GAP * (len(ln) - 1) for ln in lines]
    z = min(1.9, (x1 - x0) / max(widths)); out = []
    for i, (ln, w) in enumerate(zip(lines, widths)):
        x = x0 + ((x1 - x0) - w * z) / 2
        for c in ln:
            out += [(c, np.array([(x + a * z, first + i * lead - b * z) for a, b in s])) for s in FONT[c]]
            x += (width(c) + GAP) * z
    return out


def skyline():
    """One unbroken roofline from the tower's foot to the right edge."""
    p = [(42, 102), (44, 102), (44, 86), (55, 86), (55, 93), (66, 93), (66, 76), (78, 71), (78, 90), (90, 90),
         (90, 82), (102, 82), (102, 94), (113, 94), (113, 80), (124, 80), (124, 102), (134, 102)]
    return [("skyline", np.array(p, float))]


# ---------- the bigger scene, modelled on the first 158-stroke drawing ----------

def side_mark(words="DARA X GROK", right=136.0, base=107.0, cap=8.0):
    """Small words in the lower right corner, like a watermark."""
    z = cap / 10; x = right - (sum(map(width, words)) + GAP * (len(words) - 1)) * z; out = []
    for c in words:
        out += [(c, np.array([(x + a * z, base - b * z) for a, b in s])) for s in FONT[c]]
        x += (width(c) + GAP) * z
    return out


def scene(cx=48.0, foot=93.0, roof=20.0, tip=3.0):
    """Tower, skyline, river and clouds. Lines stay about 4 mm apart at size 1.4 for a 2 mm marker."""
    def h(t):
        return np.interp(t, np.linspace(0, 1, 9), [13.0, 10.6, 8.7, 7.3, 6.4, 6.0, 6.3, 7.3, 8.8])

    def p(t, side):
        return (cx + side * h(t), foot + (roof - foot) * t - 2.0 * side * max(0, t - .85) / .15)
    up = np.linspace(0, 1, 30)
    shell = ([p(t, -1) for t in up[up > .25]] + [p(t, 1) for t in up[::-1]] + [p(t, -1) for t in up[up < .30]])
    levels = [0, .27, .50, .70, .86, 1]
    zig = [p(t, (-1) ** (i + 1)) for i, t in enumerate(levels)]
    zag = [p(t, (-1) ** i) for i, t in enumerate(levels)][::-1]
    left = [(4, 78), (4, 60), (12, 60), (12, 66), (19, 66), (19, 50), (28, 46), (28, 78)]
    right = [(66, 78), (66, 56), (74, 56), (74, 64), (80, 64), (80, 40), (92, 40), (92, 60), (99, 60), (99, 68),
             (106, 68), (106, 52), (117, 46), (117, 64), (125, 64), (125, 56), (134, 56), (134, 78)]
    windows = [("window", [(83.5, y), (88.5, y)]) for y in (47, 54, 61, 68)]
    windows += [("window", [(109.5, y), (113.5, y)]) for y in (57, 64, 71)]
    windows += [("window", [(22, y), (25, y)]) for y in (56, 63, 70)]

    def cloud(x, y, w):
        top = [(x + w * (c + r * np.cos(a)), y - w * k * r * np.sin(a)) for c, r, k in ((.17, .17, 1.0), (.5, .22, 1.7), (.83, .17, 1.0))
               for a in np.linspace(np.pi, 0, 9)]
        return [(x + .5 * w, y), (x, y), *top, (x + w, y), (x + .45 * w, y)]

    def wave(x0, x1, y):
        x = np.linspace(x0, x1, 40)
        return np.c_[x, y + .8 * np.sin(x / 7)]
    parts = [("shell", shell), ("lattice", zig + zag), ("mast", [(cx, roof + 1), (cx, tip)]),
             ("skyline left", left), ("skyline right", right), *windows,
             ("bank", wave(3, 30, 82)), ("bank", wave(65, 137, 82)), ("river", wave(3, 29, 89)), ("river", wave(68, 137, 89)),
             ("cloud", cloud(6, 28, 24)), ("cloud", cloud(100, 24, 28))]
    return [(n, np.array(s, float)) for n, s in parts]


def original():
    """The first drawing, all 158 strokes. Needs a thin pen (about 0.6 mm)."""
    from pathlib import Path
    from so101_draw.strokes import load_plan, stroke_arrays
    f = Path(__file__).resolve().parents[1] / "strokes" / "canton_tower.json"
    return [("original", np.asarray(uv, float) * DEFAULT_PAGE_MM) for _, _, uv in stroke_arrays(load_plan(f))]


def twisted_tower(cx=69.4, foot=76.0, roof=17.0, tip=4.0, columns=5, twist=330.0):
    """The real tower's look: smooth lines wrapping both ways round a waisted tube.

    A strong twist keeps the lines slanted. Near-vertical lines barely turn the base joint, so it sticks.
    """
    def h(t):
        return np.interp(t, np.linspace(0, 1, 9), [10.5, 8.6, 7.0, 5.8, 5.0, 4.7, 4.9, 5.6, 6.8])

    def p(t, angle):
        s = np.sin(np.radians(angle))
        depth = np.cos(np.radians(angle)) * h(t) * .12
        return (cx + h(t) * s, foot + (roof - foot) * t + depth - 1.6 * s * max(0, t - .85) / .15)
    up = np.linspace(0, 1, 120)
    # Edges and roof in one stroke; it starts on the left edge and overlaps there.
    ring = lambda t, a: [p(t, x) for x in a]
    shell = ([p(t, -90) for t in up[up > .25]] + ring(1, np.linspace(-90, 90, 15)) + [p(t, 90) for t in up[::-1]]
             + ring(0, np.linspace(90, -90, 15)) + [p(t, -90) for t in up[up < .28]])
    out = [("shell", shell), ("roof", [p(1, x) for x in np.linspace(-90, -270, 15)])]
    for way in (1, -1):  # front lines only, each one unbroken stroke
        for start in np.arange(-90 - twist, 90, 360 / columns) + 15:
            line = [p(t, way * (start + twist * t)) for t in up if abs(start + twist * t) <= 80]
            if len(line) > 6:
                out.append(("wrap", line if way > 0 else line[::-1]))
    out += [("ring", ring(t, np.linspace(-90, 90, 13))) for t in (.5,)]
    out.append(("mast", [(cx, roof), (cx, tip)]))
    return [(n, np.array(s, float)) for n, s in out]


def split(line, keep):
    """The parts of a line where keep(points) is true."""
    line = np.vstack([np.linspace(a, b, 60) for a, b in zip(line, line[1:])])
    ok = np.r_[False, keep(line), False].astype(int)
    runs = zip(np.flatnonzero(np.diff(ok) == 1), np.flatnonzero(np.diff(ok) == -1))
    return [line[a:b] for a, b in runs if b - a > 1 and np.ptp(line[a:b, 0]) > 2.5]


def behind(line, buildings, gap=0.8):
    """Hide the parts of a line that pass behind buildings, leaving a small gap above each roof."""
    def visible(p):
        ok = np.ones(len(p), bool)
        for b in buildings:
            b = np.vstack([np.linspace(u, v, 60) for u, v in zip(b, b[1:])])
            for k in np.flatnonzero((p[:, 0] > b[:, 0].min() - gap) & (p[:, 0] < b[:, 0].max() + gap)):
                roof = b[np.abs(b[:, 0] - p[k, 0]) < gap + .3, 1].min()
                ok[k] &= p[k, 1] < roof - gap
        return ok
    return split(line, visible)


def panes(house, rows=3, columns=2):
    """A light window grid that stays under the lower edge of the roof."""
    x0, x1 = house[:, 0].min(), house[:, 0].max()
    top, bottom = max(house[1, 1], house[-2, 1]), house[:, 1].max()
    y = np.linspace(top, bottom, rows + 2)[1:-1]
    x = np.linspace(x0, x1, columns + 2)[1:-1]
    return ([("window", np.array([(x0 + .7, v), (x1 - .7, v)])) for v in y]
            + [("window", np.array([(u, top + 1.2), (u, bottom - .5)])) for u in x])


def sketch(cx=69.4, sun=(69.4, 36.0), radius=25.0, gap=2.0):
    """The tower in front of a hatched sun, with ripples below. Hatching hides small wobbles,
    an idea from Long's portrait (github.com/vlongle/claude-paints-jensen)."""
    tower = twisted_tower(cx)
    pts = np.vstack([np.vstack([np.linspace(a, b, 20) for a, b in zip(s, s[1:])]) for _, s in tower])

    def outside(p):
        ok = np.hypot(p[:, 0] - sun[0], p[:, 1] - sun[1]) < radius
        for k in np.flatnonzero(ok):
            row = pts[np.abs(pts[:, 1] - p[k, 1]) < 0.6, 0]
            ok[k] = not len(row) or not row.min() - 1.2 < p[k, 0] < row.max() + 1.2
        return ok
    along, across = np.array([0.5, 0.866]), np.array([0.866, -0.5])  # 60 degrees: steep, so the base keeps turning
    lines = []
    for n, d in enumerate(np.arange(-radius + gap / 2, radius, gap)):
        mid = np.array(sun) + d * across
        parts = split(np.array([mid - radius * along, mid + radius * along]), outside)
        lines += [("sun", p[[0, -1]] if n % 2 == 0 else p[[-1, 0]]) for p in parts]
    ripples = [("water", np.array([(cx + a, y), (cx + b, y)])) for y, a, b in
               ((79, -24, -6), (79, 2, 20), (82, -15, 11), (85, -20, -9), (85, -1, 16))]
    return tower + lines + ripples


def fine_scene(cx=69.4):
    """The first drawing with a bigger, cleaner tower, hidden hill lines and fewer windows."""
    old = [s for _, s in original()]
    box = [(*s.min(0), *s.max(0)) for s in old]
    houses = [s for s, (x0, y0, x1, y1) in zip(old, box) if y0 > 72 and y1 > 87.9 and x1 - x0 > 8]
    blocks = [s for s, (x0, y0, x1, y1) in zip(old, box) if 45 < y0 < 58 and 67 < y1 < 69 and 4 < x1 - x0 < 12]
    keep = []
    for s, (x0, y0, x1, y1) in zip(old, box):
        if x0 > cx - 14 and x1 < cx + 14:
            continue  # the old tower, and whatever the wider one would cover
        if len(s) == 2 and any(h[:, 0].min() < x0 and x1 < h[:, 0].max() and y0 > 73 for h in houses):
            continue  # old window grids
        if y0 > 72 and y1 < 75.5 and x1 - x0 < 4:
            continue  # trees, too small for this arm
        if x1 - x0 > 30 and y1 < 58:  # hills
            parts = behind(s, blocks)
        elif x1 - x0 > 60:  # river lines pass behind the tower
            parts = split(s, lambda p: abs(p[:, 0] - cx) > 12.5)
        elif x1 - x0 > 12 and y0 > 55 and cx - 12 < x1 < cx:  # the bridge stops short of the tower
            parts = split(s, lambda p: p[:, 0] < cx - 12.5)
        else:
            parts = [s]
        keep += [("scene", p) for p in parts]
    return twisted_tower(cx) + keep + [w for h in houses for w in panes(h)]


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("-o", "--out", required=True); p.add_argument("--only", choices=["tower", "text"])
    a = p.parse_args()
    parts = {"tower": tower() + skyline(), "text": text()}
    S = parts[a.only] if a.only else parts["tower"] + parts["text"]
    plan = empty_plan()
    for n, s in S:
        add_polyline(plan, np.array(s) / DEFAULT_PAGE_MM, ink="black", name=n)
    mm = sum(np.linalg.norm(np.diff(np.array(s), axis=0), axis=1).sum() for _, s in S)
    print(f"{save_plan(plan, a.out)}: {len(S)} strokes, {mm:.0f} mm")
