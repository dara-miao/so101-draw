"""Command line for so101-draw."""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        prog="python -m so101_draw",
        description="Draw pictures and text with an SO-101 follower",
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("from-image", help="turn a photo into stroke JSON")
    p.add_argument("image")
    p.add_argument("-o", "--out", default="strokes/from-image.json")
    p.add_argument("--max-strokes", type=int, default=220)
    p.add_argument("--keep-frac", type=float, default=0.075)
    p.add_argument(
        "--style",
        choices=["auto", "photo", "lineart"],
        default="auto",
        help="auto traces a clean line drawing directly, otherwise extracts photo edges",
    )

    p = sub.add_parser("from-text", help="turn a phrase into stroke JSON")
    p.add_argument("text")
    p.add_argument("-o", "--out", default="strokes/from-text.json")
    p.add_argument("--one-line", action="store_true")

    p = sub.add_parser("preview", help="render strokes to a PNG without the arm")
    p.add_argument("strokes")
    p.add_argument("-o", "--out", default="out/preview")

    p = sub.add_parser("practice", help="plan air / swatch / draw path (dry-run by default)")
    p.add_argument("--strokes", help="stroke JSON (required for air/draw)")
    p.add_argument("--mode", required=True, choices=["air", "swatch", "draw"])
    p.add_argument("--id", default="follower")
    p.add_argument("--port", default="")
    p.add_argument("--color", default="black")
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--count", type=int, default=1)
    p.add_argument("--smooth-air", action="store_true",
                   help="paced high hover from a recorded raised home (air only)")
    p.add_argument("--compensate-from", metavar="RUN_DIR",
                   help="use tracking errors from an identical completed --smooth-air run")
    p.add_argument("--execute", action="store_true", help="actually move the arm")
    p.add_argument("-o", "--out", default="out/practice")

    p = sub.add_parser("center-check", help="simulate a local dash; optional read-only motor checks")
    p.add_argument("--folder", default="out/scrap_center_check")
    p.add_argument("--port", help="also check live temperatures and the raised pose without moving")

    p = sub.add_parser("teach", help="teach the page grid on the real arm")
    p.add_argument("--port", required=True)
    p.add_argument("--id", required=True)
    p.add_argument("--color", default="black")

    p = sub.add_parser("release", help="drop torque after supporting the arm")
    p.add_argument("--port", required=True)
    p.add_argument("--id", required=True)
    p.add_argument("--supported", action="store_true")

    args = parser.parse_args(argv)

    if args.cmd == "from-image":
        from .image_lines import image_to_plan
        from .strokes import save_plan, count_strokes

        plan = image_to_plan(
            args.image,
            max_strokes=args.max_strokes,
            keep_frac=args.keep_frac,
            style=args.style,
        )
        dest = save_plan(plan, args.out)
        print(json.dumps({"out": str(dest), "strokes": count_strokes(plan)}, indent=2))
        return

    if args.cmd == "from-text":
        from .text_lines import text_to_plan
        from .strokes import save_plan, count_strokes

        plan = text_to_plan(args.text, two_lines=(False if args.one_line else None))
        dest = save_plan(plan, args.out)
        print(json.dumps({"out": str(dest), "strokes": count_strokes(plan)}, indent=2))
        return

    if args.cmd == "preview":
        from .preview import preview_file

        report = preview_file(args.strokes, args.out)
        print(json.dumps(report, indent=2))
        return

    if args.cmd == "practice":
        from .arm import run_arm

        if args.execute and not args.port:
            raise SystemExit("--port is required with --execute")
        run_arm(
            port=args.port or "/dev/null",
            robot_id=args.id,
            strokes_path=args.strokes,
            mode=args.mode,
            ink=args.color,
            start=args.start,
            count=args.count,
            execute=args.execute,
            smooth_air=args.smooth_air,
            compensate_from=args.compensate_from,
            out_dir=args.out,
        )
        return

    if args.cmd == "center-check":
        from .center_check import check_center

        try:
            print(json.dumps(check_center(args.folder, args.port), indent=2))
        except (RuntimeError, ValueError, OSError) as exc:
            raise SystemExit(f"Center check stopped: {exc}") from exc
        return

    if args.cmd == "teach":
        from .arm import teach_page

        teach_page(args.port, args.id, ink=args.color)
        return

    if args.cmd == "release":
        from .arm import release_arm

        release_arm(args.port, args.id, supported=args.supported)
        return


if __name__ == "__main__":
    main()
