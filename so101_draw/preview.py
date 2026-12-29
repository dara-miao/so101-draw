"""Simulate the drawing on paper without moving any hardware."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from .strokes import load_plan, stroke_arrays

INK = {
    "black": (36, 36, 35),
    "green": (69, 163, 90),
    "gray": (136, 136, 133),
    "grey": (136, 136, 133),
    "orange": (222, 117, 42),
}


def render_plan(
    plan,
    *,
    width_px: int = 900,
    margin_px: int = 40,
    line_width: int = 3,
) -> Image.Image:
    page = plan.get("page_mm") or [140.0, 110.0]
    aspect = float(page[0]) / float(page[1])
    w = width_px
    h = max(1, int(round(w / aspect)))
    img = Image.new("RGB", (w + 2 * margin_px, h + 2 * margin_px), (248, 246, 240))
    draw = ImageDraw.Draw(img)
    # Paper rectangle
    draw.rectangle(
        [margin_px - 1, margin_px - 1, margin_px + w, margin_px + h],
        outline=(200, 196, 188),
        width=2,
    )
    draw.rectangle(
        [margin_px, margin_px, margin_px + w - 1, margin_px + h - 1],
        fill=(255, 255, 255),
    )

    strokes = stroke_arrays(plan)
    for ink, _name, uv in strokes:
        color = INK.get(ink, INK["black"])
        pts = []
        for u, v in uv:
            x = margin_px + float(u) * (w - 1)
            y = margin_px + float(v) * (h - 1)
            pts.append((x, y))
        if len(pts) >= 2:
            draw.line(pts, fill=color, width=line_width, joint="curve")
    return img


def preview_file(strokes_path: str | Path, out_dir: str | Path) -> dict:
    plan = load_plan(strokes_path)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    img = render_plan(plan)
    png = out / "preview.png"
    img.save(png)
    strokes = stroke_arrays(plan)
    report = {
        "strokes": len(strokes),
        "points": int(sum(len(p) for _, _, p in strokes)),
        "inks": sorted({ink for ink, _, _ in strokes}),
        "page_mm": plan.get("page_mm"),
        "preview": str(png),
    }
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    return report
