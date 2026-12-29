"""Write strokes/made_by_grokbuild_single.json: single-line letters sized for the arm."""

import numpy as np

from so101_draw.planner import DEFAULT_PAGE_MM
from so101_draw.strokes import add_polyline, empty_plan, save_plan


def arc(cx, cy, rx, ry, a, b):
    t = np.radians(np.linspace(a, b, max(4, int(abs(b - a) / 12))))
    return [(cx + rx * np.cos(x), cy + ry * np.sin(x)) for x in t]


BOWL = arc(4.5, 6.5, 4.5, 6.5, 30, 330)
# millimetres, y up from the baseline
FONT = {
    "m": [[(0, 13), (0, 0), (0, 9)] + arc(2.75, 9, 2.75, 4, 180, 0) + [(5.5, 0), (5.5, 9)]
          + arc(8.25, 9, 2.75, 4, 180, 0) + [(11, 0)]],
    "a": [BOWL, [(9, 13), (9, 0)]],
    "d": [BOWL, [(9, 21), (9, 0)]],
    "e": [[(0, 6.5), (9, 6.5)] + arc(4.5, 6.5, 4.5, 6.5, 0, 315)],
    "b": [[(0, 21), (0, 0)], arc(4.5, 6.5, 4.5, 6.5, 150, -150)],
    "y": [[(0, 13), (4.5, 1)], [(9, 13), (1.5, -7)]],
    "G": [arc(5, 10.5, 5, 10.5, 50, 360) + [(5.5, 10.5)]],
    "r": [[(0, 13), (0, 0), (0, 8)] + arc(5, 8, 5, 5, 180, 60)],
    "o": [arc(4.5, 6.5, 4.5, 6.5, 90, 450)],
    "k": [[(0, 21), (0, 0)], [(8, 13), (0, 5.5), (8, 0)]],
    "B": [[(0, 0), (0, 21), (4, 21)] + arc(4, 16, 4.5, 5, 90, -90) + [(0, 11), (4, 11)]
          + arc(4, 5.5, 5.5, 5.5, 90, -90) + [(0, 0)]],
    "u": [[(0, 13), (0, 5)] + arc(4.5, 5, 4.5, 5, 180, 360) + [(9, 13), (9, 0)]],
    "i": [[(0, 13), (0, 0)], [(0, 17.5), (0, 19.5)]],
    "l": [[(0, 21), (0, 0)]],
}
WIDTH = {"m": 11, "i": 0, "l": 0, "r": 7.5, "G": 10, "k": 8, "B": 9.5, " ": 5}

SIZE = 1.3
plan = empty_plan()
for text, baseline in (("made by", 38.0), ("GrokBuild", 82.0)):
    widths = [WIDTH.get(c, 9) * SIZE for c in text]
    gap = 5.5
    x = (DEFAULT_PAGE_MM[0] - sum(widths) - gap * (len(text) - 1)) / 2
    for c, w in zip(text, widths):
        for s in FONT.get(c, []):
            pts = np.array([(x + a * SIZE, baseline - b * SIZE) for a, b in s]) / DEFAULT_PAGE_MM
            add_polyline(plan, pts, ink="black", name=c)
        x += w + gap
print(save_plan(plan, "strokes/made_by_grokbuild_single.json"))
