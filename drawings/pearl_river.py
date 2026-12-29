# The code is MIT. The picture it draws is (c) 2026 Dara Miao, all rights reserved: see ART-LICENSE.md.
"""The Canton Tower at sunset over the Pearl River, as pen strokes in page mm (x right, y down).

Made for this arm: the picture is drawn sideways, so upright and slanted lines come out smooth.
Shading uses those. Flat lines wobble a little, so they are kept for water and clouds.
Things in front hide things behind: add() clips each line against everything added before it.
"""
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from drawings.tower_and_text import twisted_tower

CX, HORIZON = 69.4, 80.0
PX = 10  # mask pixels per mm


def smooth(points, n=12):
    """A soft curve through the points."""
    p = np.asarray(points, float); q = np.vstack([2 * p[0] - p[1], p, 2 * p[-1] - p[-2]]); t = np.linspace(0, 1, n, endpoint=False)[:, None]
    out = [0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t**2 + (3 * b - a - 3 * c + d) * t**3)
           for a, b, c, d in zip(q, q[1:], q[2:], q[3:])]
    return np.vstack(out + [p[-1:]])


class Picture:
    def __init__(self):
        self.mask, self.strokes = Image.new("L", (140 * PX, 110 * PX), 0), []

    def add(self, name, lines, solid=(), gap=0.7, shortest=1.8):
        """Draw lines where nothing is in front yet, then let `solid` shapes hide what comes later."""
        hidden = np.asarray(self.mask)
        for line in lines:
            line = np.asarray(line, float)
            p = np.vstack([np.linspace(a, b, max(2, int(np.linalg.norm(b - a) * 6))) for a, b in zip(line, line[1:])])
            i = np.clip((p * PX).astype(int), 0, [140 * PX - 1, 110 * PX - 1])
            ok = np.r_[False, hidden[i[:, 1], i[:, 0]] == 0, False].astype(int)
            for a, b in zip(np.flatnonzero(np.diff(ok) == 1), np.flatnonzero(np.diff(ok) == -1)):
                s = p[a:b]
                if b - a > 2 and np.linalg.norm(np.diff(s, axis=0), axis=1).sum() > shortest:
                    self.strokes.append((name, line if b - a == len(p) else s))
        new = Image.new("L", self.mask.size, 0)
        for shape in solid:
            ImageDraw.Draw(new).polygon([tuple(q) for q in np.asarray(shape) * PX], fill=255)
        new = new.filter(ImageFilter.MaxFilter(2 * int(gap * PX) + 1))
        self.mask = Image.fromarray(np.maximum(np.asarray(self.mask), np.asarray(new)))


def hatch(inside, box, degrees, gap):
    """Slanted lines through a box, kept where inside(points) is true. Every other line runs backwards."""
    (x0, y0), (x1, y1) = box; mid = np.array([(x0 + x1) / 2, (y0 + y1) / 2]); r = np.hypot(x1 - x0, y1 - y0) / 2
    a = np.radians(degrees); along, across = np.array([np.cos(a), np.sin(a)]), np.array([np.sin(a), -np.cos(a)]); out = []
    for n, d in enumerate(np.arange(-r + gap / 2, r, gap)):
        p = mid + d * across + np.linspace(-r, r, 400)[:, None] * along
        ok = np.r_[False, inside(p), False].astype(int)
        for i, j in zip(np.flatnonzero(np.diff(ok) == 1), np.flatnonzero(np.diff(ok) == -1)):
            if j - i > 3:
                out.append(p[[i, j - 1]] if n % 2 else p[[j - 1, i]])
    return out


def cloud(x, y, w, h):
    """Flat below, three soft bumps above."""
    top = smooth([(x, y), (x + .06 * w, y - .42 * h), (x + .24 * w, y - .5 * h), (x + .34 * w, y - .92 * h), (x + .54 * w, y - h),
                  (x + .68 * w, y - .6 * h), (x + .86 * w, y - .52 * h), (x + w, y)])
    return np.vstack([top, top[:1]])


def building(x, w, top, kind):
    """Outline and shading. kind: lines, side, plain, slant, spire."""
    b = HORIZON; roof = [(x, top), (x + w, top)]
    if kind == "slant":
        roof = [(x, top + 3), (x + w, top)]
    if kind == "spire":
        roof = [(x, top + 5), (x + w * .28, top + 1.5), (x + w * .5, top - 5), (x + w * .72, top + 1.5), (x + w, top + 5)]
    wall = np.array([(x, b), *roof, (x + w, b)], float)
    rows = {"lines": np.arange(x + 1.5, x + w - .8, 1.5), "side": np.arange(x + w * .55, x + w - .8, 1.3),
            "slant": np.arange(x + w * .5, x + w - .8, 1.4), "spire": [x + w * .36, x + w * .64], "plain": []}[kind]
    y = lambda u: np.interp(u, wall[1:-1, 0], wall[1:-1, 1]) + (4.5 if kind == "spire" else 1.6)
    return wall, [np.array([(u, y(u)), (u, b - 1)][::1 if n % 2 else -1]) for n, u in enumerate(rows)]


def boat(x, y, s=1.0):
    """A sailing junk. (x, y) is the middle of the waterline."""
    at = lambda pts: np.array(pts, float) * s + (x, y)
    hull = at([(-9, -3.2), (-6.5, 0), (6, 0), (9.5, -4.2), (5, -2.6), (-9, -3.2)])
    main = np.vstack([at([(0, -3.6), (0, -17)]), at(smooth([(0, -17), (5.5, -13), (7.5, -5)])), at([(0, -3.6)])])
    fore = np.vstack([at([(-1.6, -4), (-1.6, -13.5)]), at(smooth([(-1.6, -13.5), (-5, -9.5), (-6.8, -4.8)])), at([(-1.6, -4)])])
    battens = [at([(0, -13), (5, -12.8)]), at([(6.6, -8.6), (0, -8.8)])]
    return [hull, main, fore, *battens], [hull, main, fore]


def ripple(x0, x1, y, high=0.7):  # 0.35 was too small for the motors to follow; it came out flat
    x = np.linspace(x0, x1, max(6, int((x1 - x0) * 1.5)))
    return np.c_[x, y + high * np.sin((x - x0) * 1.15)]


def scene():
    p = Picture()
    lines, solid = boat(43, 97, 0.95)
    p.add("boat", lines, solid)

    tower = twisted_tower(CX, foot=81.5, roof=19, tip=5)
    pts = np.vstack([np.vstack([np.linspace(a, b, 20) for a, b in zip(s, s[1:])]) for _, s in tower])
    rows = np.arange(19.5, 81.5, 1.0)
    left = [(pts[abs(pts[:, 1] - y) < .7, 0].min(), y) for y in rows]; right = [(pts[abs(pts[:, 1] - y) < .7, 0].max(), y) for y in rows]
    p.add("tower", [s for _, s in tower], [left + right[::-1]], gap=1.0)

    for x, w, top, kind in ((48, 7.5, 62, "lines"), (36, 6.5, 59, "side"), (84, 7, 60, "side"), (97, 7.5, 63, "lines"),
                            (30, 6, 66, "lines"), (42.5, 5.5, 52, "spire"), (55.5, 5, 67, "plain"), (91, 6, 50, "slant"),
                            (79, 5, 68, "lines"), (104.5, 5.5, 67, "side")):
        wall, shade = building(x, w, top, kind)
        p.add("city", [wall, *shade], [wall], gap=0.55)

    for c in (cloud(80, 48, 24, 7.5), cloud(33, 40, 25, 8.5), cloud(44, 22, 16, 5.5)):
        p.add("cloud", [c], [c], gap=0.9)

    sun, r = np.array([80.0, 35.0]), 21.0
    ring = np.linspace(-np.pi, np.pi, 73)
    p.add("sun", [sun + r * np.c_[np.cos(ring), np.sin(ring)]])
    p.add("sun", hatch(lambda q: np.hypot(*(q - sun).T) < r - 1.1, (sun - r, sun + r), 62, 1.9))

    hills = smooth([(29, 66), (36, 57), (41, 59), (48, 54), (58, 62), (66, 58), (80, 63), (88, 56), (97, 59), (104, 55), (111, 64)])
    p.add("hills", [hills])

    p.add("bank", [np.array([(29, HORIZON + 1), (111, HORIZON + 1)])])
    # the tower and sun mirrored in the river: ripples that get wider apart toward the viewer
    for y, half in ((85.6, 9), (87.9, 6.5), (90.4, 8), (92.8, 5), (96, 6.5), (99.5, 3.5)):
        p.add("water", [ripple(CX + 2 - half, CX + 2 + half, y)])
    for y, a, b in ((84.5, 31, 50), (84.5, 88, 108), (88.3, 52, 59), (88.3, 84, 99), (92, 90, 109), (95.5, 82, 95),
                    (98.8, 29, 58), (99.5, 97, 110), (102.5, 38, 66), (103.5, 78, 101)):
        p.add("water", [ripple(a, b, y)])

    for x, y, s in ((104, 14, 1.0), (95, 9, .85), (34, 23, .95)):
        p.add("bird", [np.array([(-4, -3), (-1.6, -2.4), (0, 0.6), (1.6, -2.4), (4, -3)]) * s + (x, y)])
    return p.strokes


def floors(x, w, top, step=1.7, roof="flat", base=HORIZON):
    """A building as one zigzag of floor lines, so it needs almost no upright lines."""
    y = np.arange(top, base - 0.8, step); out = []
    if roof == "spire":
        out += [(x + w / 2, top - 7), (x + w / 2, top)]
    for n, v in enumerate(y):
        inset = max(0.0, (3 - n) * w * 0.13) if roof in ("step", "spire") else 0.0
        lift = (1.8 if n == 0 else 0.0) if roof == "slant" else 0.0
        ends = [(x + inset, v + lift), (x + w - inset, v - 0.0)]
        out += ends if n % 2 == 0 else ends[::-1]
    return np.array(out, float), np.array([(x, top - .5), (x + w, top - .5), (x + w, base), (x, base)], float)


def wide_scene(cx=50.0):
    """The same view for a horizontal page. Side-to-side lines are the steady ones here, so the sun,
    the buildings and the river are made of those; only the tower stands upright."""
    p = Picture()
    for x, y, s in ((106, 93, 1.0), (19, 89, 0.62)):
        lines, solid = boat(x, y, s)
        p.add("boat", lines, solid)

    tower = twisted_tower(cx, foot=81.5, roof=19, tip=5)
    pts = np.vstack([np.vstack([np.linspace(a, b, 20) for a, b in zip(s, s[1:])]) for _, s in tower])
    rows = np.arange(19.5, 81.5, 1.0)
    left = [(pts[abs(pts[:, 1] - y) < .7, 0].min(), y) for y in rows]; right = [(pts[abs(pts[:, 1] - y) < .7, 0].max(), y) for y in rows]
    p.add("tower", [s for _, s in tower], [left + right[::-1]], gap=1.1)

    for x, w, top, roof in ((4, 8, 66, "flat"), (13.2, 7, 58, "slant"), (21.4, 7.5, 63, "flat"), (30, 7, 53, "step"),
                            (62, 7, 65, "flat"), (70.2, 8, 60, "slant"), (79.5, 7.5, 51, "spire"), (88.2, 8.5, 62, "flat"),
                            (98, 7, 56, "step"), (106.2, 8.5, 64, "flat"), (116, 7.5, 58, "slant"), (124.8, 9, 67, "flat")):
        line, solid = floors(x, w, top, roof=roof)
        p.add("city", [line], [solid], gap=0.6)

    for c in (cloud(82, 40, 27, 8), cloud(8, 34, 27, 8.5), cloud(108, 22, 21, 6.5)):
        p.add("cloud", [c], [c], gap=0.9)

    ridge = smooth([(3, 62), (14, 52), (22, 55), (32, 49), (44, 57), (58, 54), (72, 61), (88, 50), (96, 53), (110, 47), (122, 55), (136, 60)])
    p.add("hills", [ridge], [np.vstack([ridge, [(136, HORIZON), (3, HORIZON)]])], gap=0.8, shortest=5)

    sun, r = np.array([71.0, 36.0]), 22.0
    for n, y in enumerate(np.arange(sun[1] - r + 0.8, sun[1] + r, 1.9)):
        half = np.sqrt(max(0, r * r - (y - sun[1]) ** 2))
        p.add("sun", [np.array([(sun[0] - half, y), (sun[0] + half, y)])[::1 if n % 2 else -1]], shortest=2.5)

    p.add("bank", [np.array([(3, HORIZON + 1), (137, HORIZON + 1)])])
    for y, half in ((85.6, 9), (88.2, 6.5), (91, 8), (94, 5), (97, 6.5), (100.5, 3.5)):
        p.add("water", [ripple(cx + 2 - half, cx + 2 + half, y)])
    for y, a, b in ((85, 66, 92), (85.4, 116, 135), (89, 74, 88), (89.6, 122, 136), (93.5, 5, 32), (92.6, 66, 90), (97, 12, 38),
                    (96.6, 72, 94), (97, 119, 134), (100.8, 24, 44), (100.6, 62, 86), (101, 95, 126)):
        p.add("water", [ripple(a, b, y)])
    for x, y, s in ((104, 11, 1.0), (115, 7.5, .85), (22, 14, 1.0)):
        p.add("bird", [np.array([(-4, -3), (-1.6, -2.4), (0, 0.6), (1.6, -2.4), (4, -3)]) * s + (x, y)])
    return p.strokes


if __name__ == "__main__":
    s = scene(); print(len(s), "strokes")
