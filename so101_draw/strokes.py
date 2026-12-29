"""Stroke plan load/save and page packing.

A plan is a JSON object with format so101-draw/v1, page_mm, and strokes.
Each stroke has ink, name, and uv points in the unit square (u right, v down).
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

FORMAT = "so101-draw/v1"
DEFAULT_PAGE_MM = (140.0, 110.0)


def empty_plan(page_mm: tuple[float, float] = DEFAULT_PAGE_MM) -> dict[str, Any]:
    return {
        "format": FORMAT,
        "page_mm": [float(page_mm[0]), float(page_mm[1])],
        "strokes": [],
    }


def add_polyline(
    plan: dict[str, Any],
    points_uv: np.ndarray | list,
    *,
    ink: str = "black",
    name: str | None = None,
) -> None:
    pts = np.asarray(points_uv, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 2:
        return
    keep = [0]
    for i in range(1, len(pts)):
        if np.linalg.norm(pts[i] - pts[keep[-1]]) > 1e-4:
            keep.append(i)
    pts = pts[keep]
    if len(pts) < 2:
        return
    idx = len(plan["strokes"])
    plan["strokes"].append(
        {
            "ink": ink,
            "name": name or f"stroke-{idx}",
            "uv": [[float(u), float(v)] for u, v in pts],
        }
    )


def save_plan(plan: dict[str, Any], path: str | Path) -> Path:
    dest = Path(path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    payload = dict(plan)
    payload["format"] = FORMAT
    dest.write_text(json.dumps(payload, indent=2) + "\n")
    return dest


def load_plan(path: str | Path) -> dict[str, Any]:
    raw = json.loads(Path(path).read_text())
    if isinstance(raw, list):
        plan = empty_plan()
        for i, s in enumerate(raw):
            pts = s.get("uv") or s.get("points")
            add_polyline(
                plan,
                pts,
                ink=s.get("ink") or s.get("color") or "black",
                name=s.get("name") or s.get("label") or f"stroke-{i}",
            )
        return plan
    if "strokes" not in raw:
        raise ValueError(f"{path} is not a stroke plan")
    raw.setdefault("format", FORMAT)
    raw.setdefault("page_mm", list(DEFAULT_PAGE_MM))
    return raw


def stroke_arrays(plan: dict[str, Any]) -> list[tuple[str, str, np.ndarray]]:
    out: list[tuple[str, str, np.ndarray]] = []
    for s in plan["strokes"]:
        pts = np.asarray(s.get("uv") or s.get("points"), dtype=float)
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 2:
            continue
        ink = s.get("ink") or s.get("color") or "black"
        name = s.get("name") or s.get("label") or "stroke"
        out.append((ink, name, pts))
    return out


def pack_to_page(
    polylines: list[np.ndarray],
    page_mm: tuple[float, float] = DEFAULT_PAGE_MM,
    *,
    margin: float = 0.06,
    ink: str = "black",
    name_prefix: str = "line",
) -> dict[str, Any]:
    """Fit polylines (any units) into the page unit square, letterboxed."""
    plan = empty_plan(page_mm)
    usable = [np.asarray(p, float) for p in polylines if len(p) >= 2]
    if not usable:
        return plan
    all_xy = np.concatenate(usable, axis=0)
    lo = all_xy.min(axis=0)
    hi = all_xy.max(axis=0)
    span = np.maximum(hi - lo, 1e-9)
    inner = 1.0 - 2.0 * margin
    scale = inner / float(span.max())
    center = (lo + hi) / 2.0
    page_center = np.array([0.5, 0.5])
    for i, poly in enumerate(usable):
        uv = (poly - center) * scale + page_center
        uv = np.clip(uv, 0.0, 1.0)
        add_polyline(plan, uv, ink=ink, name=f"{name_prefix}-{i:03d}")
    return plan


def count_strokes(plan: dict[str, Any]) -> int:
    return len(stroke_arrays(plan))
