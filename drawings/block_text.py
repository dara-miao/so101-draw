"""Block capitals made only of straight lines, fitted to the page.

  python -m drawings.block_text "DRAWN BY/GROK BUILD" -o strokes/phrase.json     ("/" starts a new line)
"""

import argparse

import numpy as np

from so101_draw.planner import DEFAULT_PAGE_MM
from so101_draw.strokes import add_polyline, empty_plan, save_plan

# 6 wide, 10 tall, y up. Corners are cut at 45 degrees instead of curved.
# The pen lands a few mm low, so closed letters start partway down a straight upright and
# overlap themselves there. The landing error then hides under the line.
RING = [(0, 5), (0, 7.6), (2.2, 10), (4.8, 10), (7, 7.6), (7, 2.4), (4.8, 0), (2.2, 0), (0, 2.4), (0, 6.5)]
# Every letter is one continuous stroke: a pen lift lands a few mm off, so parts drift apart.
# Some lines are retraced to get back to a junction without lifting.
# A, K and X are the exceptions: each line is drawn once. On paper a second pass landed 1-2 mm away, so K looked doubled.
FONT = {
    "A": [[(0, 0), (3, 10), (6, 0)], [(1, 3.3), (5, 3.3)]],
    "B": [[(0, 5.3), (0, 10), (4, 10), (5.5, 8.7), (5.5, 6.6), (4, 5.3), (0, 5.3), (4, 5.3),
           (6, 3.8), (6, 1.5), (4, 0), (0, 0), (0, 5.3)]],
    "D": [[(0, 5), (0, 10), (3.5, 10), (6, 7.5), (6, 2.5), (3.5, 0), (0, 0), (0, 4.8)]],
    "E": [[(5.5, 10), (0, 10), (0, 5.3), (4.5, 5.3), (0, 5.3), (0, 0), (5.5, 0)]],
    # G is two strokes, Dara's pick: the second one comes out neat. Both start on the left upright.
    # Keep the overlap short, since landings can be ~1 mm to the side. The lower right is a square
    # corner: short diagonals made the arm stick and bulge.
    "G": [[(0, 4), (0, 7.8), (2.2, 10), (6.2, 10)],
          [(0, 5), (0, 2.2), (2.2, 0), (6.5, 0), (6.5, 4.6), (3.4, 4.6)]],
    "H": [[(0, 10), (0, 0), (0, 5.3), (6, 5.3), (6, 10), (6, 0)]],
    "I": [[(0, 10), (0, 0)]],
    "K": [[(0, 10), (0, 0)], [(6, 10), (0, 4.8), (6, 0)]],
    "L": [[(0, 10), (0, 0), (5.5, 0)]],
    "M": [[(0, 0), (0, 10), (3.5, 3.5), (7, 10), (7, 0)]],
    "N": [[(0, 0), (0, 10), (6, 0), (6, 10)]],
    "O": [RING],
    "R": [[(0, 0), (0, 10), (4, 10), (5.5, 8.7), (5.5, 6.6), (4, 5.3), (0, 5.3), (2, 5.3), (6, 0)]],
    "T": [[(3, 0), (3, 10), (0, 10), (6, 10)]],
    "U": [[(0, 10), (0, 2), (2, 0), (4, 0), (6, 2), (6, 10)]],
    "V": [[(0, 10), (3, 0), (6, 10)]],
    "W": [[(0, 10), (1.8, 0), (4, 7), (6.2, 0), (8, 10)]],
    "X": [[(0, 10), (6, 0)], [(6, 10), (0, 0)]],
    "Y": [[(0, 10), (3, 5), (6, 10), (3, 5), (3, 0)]],
    " ": [],
}
GAP, LEAD = 3.2, 4.0


def width(c):
    return max((x for s in FONT[c] for x, _ in s), default=2.0)


def layout(text, max_w=126.0, max_h=74.0, max_cap=24.0, top=8.0):
    lines = text.upper().split("/")
    missing = set("".join(lines)) - set(FONT)
    if missing:
        raise SystemExit(f"no letter shapes for {sorted(missing)}")
    widths = [max(1.0, sum(map(width, ln)) + GAP * (len(ln) - 1)) for ln in lines]
    scale = min(max_w / max(widths), max_h / (10 * len(lines) + LEAD * (len(lines) - 1)), max_cap / 10)
    out = []
    for i, (ln, w) in enumerate(zip(lines, widths)):
        x, base = (DEFAULT_PAGE_MM[0] - w * scale) / 2, top + (10 + i * (10 + LEAD)) * scale
        for c in ln:
            out += [(c, np.array([(x + a * scale, base - b * scale) for a, b in s])) for s in FONT[c]]
            x += (width(c) + GAP) * scale
    return out, 10 * scale


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("text")
    p.add_argument("-o", "--out", required=True)
    a = p.parse_args()
    strokes, cap = layout(a.text)
    plan = empty_plan()
    for c, s in strokes:
        add_polyline(plan, s / DEFAULT_PAGE_MM, ink="black", name=c)
    ink = sum(np.linalg.norm(np.diff(s, axis=0), axis=1).sum() for _, s in strokes)
    print(f"{save_plan(plan, a.out)}: {len(strokes)} strokes, {ink:.0f} mm, letters {cap:.0f} mm tall")
