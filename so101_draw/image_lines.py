"""Convert a photo or a line drawing into one-marker strokes.

Photo path: smooth, find edges, keep the strong continuous contours,
drop speckles, then walk those contours into long polylines.

Line-art path: if the input is already a clean black-on-white drawing,
trace those lines directly so the strokes stay continuous.

Both paths simplify the polylines and pack them onto the page.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter, ImageOps

from .strokes import pack_to_page


def _load_rgb(path: str | Path, max_side: int) -> np.ndarray:
    img = Image.open(path).convert("RGB")
    img = ImageOps.exif_transpose(img)
    w, h = img.size
    scale = max_side / max(w, h)
    if scale < 1.0:
        img = img.resize(
            (max(1, int(round(w * scale))), max(1, int(round(h * scale)))),
            Image.Resampling.LANCZOS,
        )
    return np.asarray(img, dtype=np.float32)


def _gray(rgb: np.ndarray) -> np.ndarray:
    return rgb[..., 0] * 0.299 + rgb[..., 1] * 0.587 + rgb[..., 2] * 0.114


def _looks_like_lineart(gray: np.ndarray) -> bool:
    white = float((gray > 235).mean())
    mid = float(((gray >= 90) & (gray <= 235)).mean())
    dark = float((gray < 90).mean())
    return white > 0.80 and mid < 0.08 and 0.001 < dark < 0.18


def _blur(gray: np.ndarray, radius: float) -> np.ndarray:
    img = Image.fromarray(np.clip(gray, 0, 255).astype(np.uint8), mode="L")
    img = img.filter(ImageFilter.GaussianBlur(radius=radius))
    return np.asarray(img, dtype=np.float32)


def _median(gray: np.ndarray, size: int = 3) -> np.ndarray:
    img = Image.fromarray(np.clip(gray, 0, 255).astype(np.uint8), mode="L")
    img = img.filter(ImageFilter.MedianFilter(size=size))
    return np.asarray(img, dtype=np.float32)


def _sobel(gray: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    g = np.pad(gray, 1, mode="reflect")
    gx = (
        -g[:-2, :-2] + g[:-2, 2:]
        - 2 * g[1:-1, :-2] + 2 * g[1:-1, 2:]
        - g[2:, :-2] + g[2:, 2:]
    )
    gy = (
        -g[:-2, :-2] - 2 * g[:-2, 1:-1] - g[:-2, 2:]
        + g[2:, :-2] + 2 * g[2:, 1:-1] + g[2:, 2:]
    )
    return gx, gy, np.hypot(gx, gy)


def _nms(mag: np.ndarray, gx: np.ndarray, gy: np.ndarray) -> np.ndarray:
    """Keep gradient peaks along the gradient direction."""
    angle = (np.rad2deg(np.arctan2(gy, gx)) + 180.0) % 180.0
    out = np.zeros_like(mag)
    h, w = mag.shape
    # Compare each pixel with neighbors in one of four directions.
    dirs = [
        ((angle < 22.5) | (angle >= 157.5), (0, 1), (0, -1)),
        ((angle >= 22.5) & (angle < 67.5), (1, 1), (-1, -1)),
        ((angle >= 67.5) & (angle < 112.5), (-1, 0), (1, 0)),
        ((angle >= 112.5) & (angle < 157.5), (1, -1), (-1, 1)),
    ]
    padded = np.pad(mag, 1, mode="constant")
    for mask, (dy1, dx1), (dy2, dx2) in dirs:
        n1 = padded[1 + dy1 : 1 + dy1 + h, 1 + dx1 : 1 + dx1 + w]
        n2 = padded[1 + dy2 : 1 + dy2 + h, 1 + dx2 : 1 + dx2 + w]
        keep = mask & (mag >= n1) & (mag >= n2)
        out[keep] = mag[keep]
    return out


def _hysteresis(nms: np.ndarray, low: float, high: float) -> np.ndarray:
    strong = nms >= high
    weak = (nms >= low) & ~strong
    keep = strong.copy()
    # Grow strong edges through connected weak edges.
    for _ in range(32):
        grown = keep.copy()
        padded = np.pad(keep, 1, mode="constant")
        neigh = np.zeros_like(keep)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy == 0 and dx == 0:
                    continue
                neigh |= padded[1 + dy : 1 + dy + keep.shape[0], 1 + dx : 1 + dx + keep.shape[1]]
        grown |= weak & neigh
        if np.array_equal(grown, keep):
            break
        keep = grown
    return keep


def _components(binary: np.ndarray) -> tuple[np.ndarray, list[int]]:
    h, w = binary.shape
    labels = np.zeros((h, w), dtype=np.int32)
    sizes = [0]
    current = 0
    ys, xs = np.where(binary)
    for y0, x0 in zip(ys.tolist(), xs.tolist()):
        if labels[y0, x0]:
            continue
        current += 1
        stack = [(y0, x0)]
        labels[y0, x0] = current
        size = 0
        while stack:
            y, x = stack.pop()
            size += 1
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < h and 0 <= xx < w and binary[yy, xx] and labels[yy, xx] == 0:
                        labels[yy, xx] = current
                        stack.append((yy, xx))
        sizes.append(size)
    return labels, sizes


def _thin(binary):
    return _zhang_suen(binary)


def _drop_small(binary: np.ndarray, min_size: int) -> np.ndarray:
    if min_size <= 1 or not binary.any():
        return binary
    labels, sizes = _components(binary)
    keep = np.zeros_like(binary)
    for i, size in enumerate(sizes):
        if i and size >= min_size:
            keep |= labels == i
    return keep


def _zhang_suen(binary: np.ndarray) -> np.ndarray:
    img = binary.astype(np.uint8).copy()
    for _ in range(60):
        changed = False
        for step in (0, 1):
            p = np.pad(img, 1)
            p2 = p[:-2, 1:-1]
            p3 = p[:-2, 2:]
            p4 = p[1:-1, 2:]
            p5 = p[2:, 2:]
            p6 = p[2:, 1:-1]
            p7 = p[2:, :-2]
            p8 = p[1:-1, :-2]
            p9 = p[:-2, :-2]
            neigh = (p2, p3, p4, p5, p6, p7, p8, p9)
            bcount = sum(neigh)
            seq = neigh + (p2,)
            trans = sum(((seq[i] == 0) & (seq[i + 1] == 1)).astype(np.uint8) for i in range(8))
            if step == 0:
                mark = (img == 1) & (bcount >= 2) & (bcount <= 6) & (trans == 1) & ((p2 * p4 * p6) == 0) & ((p4 * p6 * p8) == 0)
            else:
                mark = (img == 1) & (bcount >= 2) & (bcount <= 6) & (trans == 1) & ((p2 * p4 * p8) == 0) & ((p2 * p6 * p8) == 0)
            if mark.any():
                img[mark] = 0
                changed = True
        if not changed:
            break
    return img.astype(bool)


_ORTH = ((-1, 0), (1, 0), (0, -1), (0, 1))
_DIAG = ((-1, -1), (-1, 1), (1, -1), (1, 1))


def _neighbors(p: tuple[int, int], pool: set[tuple[int, int]]) -> list[tuple[int, int]]:
    y, x = p
    out: list[tuple[int, int]] = []
    for dy, dx in _ORTH:
        q = (y + dy, x + dx)
        if q in pool:
            out.append(q)
    for dy, dx in _DIAG:
        q = (y + dy, x + dx)
        if q not in pool:
            continue
        # A diagonal step is redundant when an orthogonal pixel already connects them.
        if (y + dy, x) in pool or (y, x + dx) in pool:
            continue
        out.append(q)
    return out


def _walk_polylines(skel: np.ndarray, min_len: int = 8) -> list[np.ndarray]:
    ys, xs = np.where(skel)
    pixels = set(zip(ys.tolist(), xs.tolist()))
    remaining = set(pixels)
    paths: list[list[tuple[int, int]]] = []

    def walk(start: tuple[int, int]) -> list[tuple[int, int]]:
        path = [start]
        remaining.discard(start)
        while True:
            cur = path[-1]
            opts = _neighbors(cur, remaining)
            if not opts:
                break
            if len(path) >= 2:
                vy = cur[0] - path[-2][0]
                vx = cur[1] - path[-2][1]
                opts.sort(key=lambda q: -((q[0] - cur[0]) * vy + (q[1] - cur[1]) * vx))
            nxt = opts[0]
            remaining.discard(nxt)
            path.append(nxt)
        return path

    ends = [p for p in pixels if len(_neighbors(p, pixels)) <= 1]
    for start in ends:
        if start in remaining:
            paths.append(walk(start))
    while remaining:
        paths.append(walk(next(iter(remaining))))

    polylines = []
    for path in paths:
        if len(path) < 2:
            continue
        poly = np.array([[x, y] for y, x in path], dtype=float)
        if path_len(poly) >= min_len:
            polylines.append(poly)
    return polylines


def _rdp(points: np.ndarray, epsilon: float) -> np.ndarray:
    pts = np.asarray(points, dtype=float)
    if len(pts) < 3:
        return pts
    start, end = pts[0], pts[-1]
    rel = pts - start
    seg = end - start
    denom = float(np.dot(seg, seg)) + 1e-12
    t = np.clip((rel @ seg) / denom, 0.0, 1.0)
    proj = start + t[:, None] * seg
    dist = np.linalg.norm(pts - proj, axis=1)
    i = int(np.argmax(dist))
    if dist[i] <= epsilon:
        return np.vstack([start, end])
    left = _rdp(pts[: i + 1], epsilon)
    right = _rdp(pts[i :], epsilon)
    return np.vstack([left[:-1], right])


def path_len(p: np.ndarray) -> float:
    if len(p) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))


def _endpoint_dir(poly: np.ndarray, at_start: bool) -> np.ndarray:
    if at_start:
        a, b = poly[0], poly[min(3, len(poly) - 1)]
        v = a - b
    else:
        a, b = poly[-1], poly[max(0, len(poly) - 4)]
        v = a - b
    n = float(np.linalg.norm(v)) + 1e-9
    return v / n


def _join_strokes(polylines: list[np.ndarray], gap: float = 6.0, align: float = 0.35) -> list[np.ndarray]:
    """Join stroke ends that nearly meet and continue in the same direction.

    Endpoint buckets keep this practical when a photo produces many fragments.
    """
    strokes = [np.asarray(p, dtype=float) for p in polylines if len(p) >= 2]
    if len(strokes) < 2:
        return strokes
    cell = max(gap, 1.0)

    def key_of(pt):
        return (int(np.floor(pt[0] / cell)), int(np.floor(pt[1] / cell)))

    changed = True
    guard = 0
    while changed and len(strokes) > 1 and guard < 8:
        guard += 1
        changed = False
        buckets: dict[tuple[int, int], list[tuple[int, bool]]] = {}
        for i, stroke in enumerate(strokes):
            for at_start in (True, False):
                pt = stroke[0] if at_start else stroke[-1]
                buckets.setdefault(key_of(pt), []).append((i, at_start))
        used = [False] * len(strokes)
        merged_any = False
        order = sorted(range(len(strokes)), key=lambda i: -path_len(strokes[i]))
        new_strokes = []
        for i in order:
            if used[i]:
                continue
            cur = strokes[i]
            used[i] = True
            grew = True
            while grew:
                grew = False
                best = None
                for at_start in (True, False):
                    pi = cur[0] if at_start else cur[-1]
                    di = _endpoint_dir(cur, at_start)
                    cx, cy = key_of(pi)
                    for ox in (-1, 0, 1):
                        for oy in (-1, 0, 1):
                            for j, j_start in buckets.get((cx + ox, cy + oy), []):
                                if used[j]:
                                    continue
                                pj = strokes[j][0] if j_start else strokes[j][-1]
                                dist = float(np.linalg.norm(pi - pj))
                                if dist > gap:
                                    continue
                                toward = pj - pi
                                tn = float(np.linalg.norm(toward)) + 1e-9
                                toward = toward / tn
                                if float(np.dot(di, toward)) < align:
                                    continue
                                dj = _endpoint_dir(strokes[j], j_start)
                                if float(np.dot(dj, -toward)) < align:
                                    continue
                                if best is None or dist < best[0]:
                                    best = (dist, j, at_start, j_start)
                if best is None:
                    break
                _, j, at_start, j_start = best
                a = cur[::-1] if at_start else cur
                b = strokes[j] if j_start else strokes[j][::-1]
                cur = np.vstack([a, b])
                used[j] = True
                grew = True
                merged_any = True
            new_strokes.append(cur)
        strokes = new_strokes
        changed = merged_any
    return strokes


def _smooth(poly: np.ndarray, window: int = 3) -> np.ndarray:
    if len(poly) < window + 2 or window < 2:
        return poly
    kernel = np.ones(window) / window
    x = np.convolve(poly[:, 0], kernel, mode="valid")
    y = np.convolve(poly[:, 1], kernel, mode="valid")
    mid = np.stack([x, y], axis=1)
    return np.vstack([poly[0], mid, poly[-1]])


def _photo_edges(gray: np.ndarray, keep_frac: float) -> np.ndarray:
    smooth = _median(gray, 3)
    smooth = _blur(smooth, radius=1.4)
    gx, gy, mag = _sobel(smooth)
    nms = _nms(mag, gx, gy)
    if not np.any(nms > 0):
        return np.zeros_like(gray, dtype=bool)
    # Scale the strong-edge cutoff from the strongest contour, and let
    # keep_frac nudge it. Hysteresis then keeps weaker pixels only when
    # they continue a strong contour.
    frac = 0.055 + 0.35 * max(0.0, keep_frac - 0.075)
    high = max(10.0, frac * float(nms.max()))
    low = high * 0.40
    edges = _hysteresis(nms, low=low, high=high)
    min_size = max(18, int(0.012 * max(gray.shape)))
    edges = _drop_small(edges, min_size=min_size)
    return edges


def _lineart_ink(gray: np.ndarray) -> np.ndarray:
    ink = gray < 170
    ink = _drop_small(ink, min_size=6)
    return ink


def image_to_plan(
    path: str | Path,
    *,
    max_side: int = 900,
    keep_frac: float = 0.075,
    simplify: float = 1.4,
    min_len: int = 14,
    max_strokes: int = 220,
    margin: float = 0.07,
    style: str = "auto",
):
    rgb = _load_rgb(path, max_side=max_side)
    gray = _gray(rgb)
    chosen = style
    if chosen == "auto":
        chosen = "lineart" if _looks_like_lineart(gray) else "photo"

    if chosen == "lineart":
        ink = _lineart_ink(gray)
        skel = _zhang_suen(ink)
        raw = _walk_polylines(skel, min_len=max(6, min_len // 2))
        raw = _join_strokes(raw, gap=4.0, align=0.15)
        simplify_eps = max(0.8, simplify * 0.7)
    else:
        edges = _photo_edges(gray, keep_frac=keep_frac)
        skel = _zhang_suen(edges)
        if skel.sum() < max(40, edges.sum() // 8):
            skel = edges
        raw = _walk_polylines(skel, min_len=min_len)
        raw = _join_strokes(raw, gap=7.0, align=0.25)
        simplify_eps = simplify

    simplified = []
    for poly in raw:
        poly = _smooth(poly, window=3)
        poly = _rdp(poly, simplify_eps)
        if len(poly) >= 2 and path_len(poly) >= (min_len * 0.6 if chosen == "lineart" else min_len):
            simplified.append(poly)
    simplified.sort(key=lambda p: -path_len(p))
    simplified = simplified[:max_strokes]
    return pack_to_page(simplified, margin=margin, name_prefix="img")
