"""Turn a short phrase into marker strokes by rendering a font and tracing it."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .image_lines import _rdp, _thin, _walk_polylines
from .strokes import pack_to_page


def _find_font(size: int) -> ImageFont.ImageFont | ImageFont.FreeTypeFont:
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
        "/System/Library/Fonts/Supplemental/Arial.ttf",
        "/Library/Fonts/Arial.ttf",
    ]
    for path in candidates:
        if Path(path).exists():
            return ImageFont.truetype(path, size=size)
    return ImageFont.load_default()


def text_to_plan(
    text: str,
    *,
    font_size: int = 180,
    simplify: float = 1.4,
    min_len: int = 6,
    margin: float = 0.10,
    two_lines: bool | None = None,
):
    """Render ``text`` and extract outer/inner contours as polylines."""
    text = text.strip()
    if not text:
        raise ValueError("text is empty")

    # Auto-split common credit phrase onto two lines for readability on paper.
    if two_lines is None:
        two_lines = " " in text and len(text) >= 12
    if two_lines and " " in text:
        parts = text.split()
        mid = max(1, len(parts) // 2)
        render = " ".join(parts[:mid]) + "\n" + " ".join(parts[mid:])
    else:
        render = text

    font = _find_font(font_size)
    # Measure with a scratch image.
    scratch = Image.new("L", (8, 8), 0)
    draw = ImageDraw.Draw(scratch)
    bbox = draw.multiline_textbbox((0, 0), render, font=font, spacing=16, align="center")
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    pad = 24
    canvas = Image.new("L", (int(tw + 2 * pad), int(th + 2 * pad)), 0)
    draw = ImageDraw.Draw(canvas)
    draw.multiline_text(
        (int(pad - bbox[0]), int(pad - bbox[1])),
        render,
        font=font,
        fill=255,
        spacing=16,
        align="center",
    )

    arr = np.asarray(canvas, dtype=np.uint8) > 128
    # Outline: pixels that are ink and touch background.
    padded = np.pad(arr.astype(np.uint8), 1, mode="constant")
    n = (
        padded[:-2, :-2] + padded[:-2, 1:-1] + padded[:-2, 2:]
        + padded[1:-1, :-2] + padded[1:-1, 2:]
        + padded[2:, :-2] + padded[2:, 1:-1] + padded[2:, 2:]
    )
    outline = arr & (n < 8)
    skel = _thin(outline)
    # If thinning ate too much, fall back to the raw outline.
    if skel.sum() < max(30, outline.sum() // 10):
        skel = outline
    raw = _walk_polylines(skel, min_len=min_len)
    simplified = [_rdp(p, simplify) for p in raw]
    simplified = [p for p in simplified if len(p) >= 2]
    simplified.sort(key=lambda p: -len(p))
    return pack_to_page(simplified, margin=margin, name_prefix="text")
