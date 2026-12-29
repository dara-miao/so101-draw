# so101-draw

An SO-101 robot arm that draws pictures on paper with a pen.

![The finished picture: Canton Tower over the Pearl River, inked by the arm and coloured by hand](docs/photos/06-coloured.jpg)

**Canton Tower over the Pearl River.** The arm drew all 68 black lines on A4 in one 19-minute run. The colour, and the
`DARA x GROK` signature added later, are by hand.

## How it got there

| | |
|---|---|
| ![](docs/photos/01-broken-letters.jpg) | **First try.** The arm moved too fast and barely touched the paper, so letters came out as dots. |
| ![](docs/photos/02-single-line-letters.jpg) | **Slower, with letters made of single lines.** Readable. |
| ![](docs/photos/03-practice-sheet.jpg) | **A lot of practice**, first with a marker, then a thin pen. |
| ![](docs/photos/04-first-tower.jpg) | **First tower**, after finding the real pen position and the right pressure. |
| ![](docs/photos/05-robot-ink.jpg) | **The finished ink**, straight from the arm. |
| ![](docs/photos/07-final-with-arm.jpg) | **Signed**, with the arm that drew it. |

## What made it work

The motor readings said the arm was within 0.4 mm of the plan. Photos of the paper showed ink 2 to 4 mm away.

1. **The pen tip was in the wrong place in the code.** Touching the paper at nine spots and photographing the marks showed
   they were 8 to 38 mm off. Working out the real tip position, plus a small stretch correction, brought that to about 1 mm.
2. **The pen was pressed too hard.** It bent and dragged. Now the arm finds where the pen first touches and presses 3 mm
   past that, following a smooth map of the paper height.
3. **Line ends had small ticks.** Pressing slides the tip about 1.8 mm, so the arm now lands and lifts with that offset.

Small waves remain in the lines. They are about the size of one motor step, so more tuning is unlikely to remove them.
The [work log](WORK_LOG.md) has every measurement, including what did not work.

## Try it without an arm

```sh
git clone https://github.com/dara-miao/so101-draw
cd so101-draw
python3 -m venv .venv && source .venv/bin/activate
pip install -e .
python draw.py list
python draw.py simulate pearl-river-color --steady
```

`simulate` saves a picture of the plan and of the expected ink. It never touches the arm.

## Draw on paper

You need an SO-101 follower calibrated with LeRobot, a pen taped to the gripper, and paper taped down on all four sides.

```sh
pip install -e '.[arm]'
export SO101_PORT=/dev/cu.usbmodemXXXX     # your arm's port
```

**The saved settings only fit the original desk, arm and pen.** For your own setup, change `ARM_ID` in `draw.py` and
`"dara_follower"` in the other scripts, teach the page ([docs/cli.md](docs/cli.md)), and fit the pen tip with
`tools/fit_paper.py`. That fit is still manual: you type in where the marks are in your photo.

```sh
python draw.py hold                                         # hold the arm; motors turn on
python draw.py measure pearl-river-color --paper --steady   # on a scrap sheet: touches it to find its height
python draw.py draw pearl-river-color --paper --steady      # on the clean sheet
python draw.py rest                                         # hold the arm; motors turn off
```

- `--only 3,7` redraws lines 3 and 7. `--count 8` stops after 8 lines. `--start 8` carries on.
- Measure again whenever the paper, pen or arm base moves.
- The page fit and paper heights from the finished picture are in [calibration/2026-12-28](calibration/2026-12-28).
  `--paper` reads them from `out/paper_fit.json` and `out/draw/pearl-river-color/heights.json`.

### Safety

- Keep clear while it moves. Ctrl-C stops it and lifts the pen.
- Hold the arm before turning the motors off or unplugging it, or it will drop.
- It will not start with a motor at 48 C or hotter, and pauses at 55 C.

## What's inside

| | |
|---|---|
| `draw.py` | The main program: list, simulate, measure, draw |
| `pearl_river.py`, `tower_and_text.py`, `block_text.py` | The drawings and letters |
| `write_page_steady.py`, `write_page_v1.py` | Move the pen along each line |
| `probe_page.py` | Finds the paper by touch, with safety limits |
| `so101_draw/` | Arm model, planning, previews |
| `tools/` | Calibration and test scripts, many tied to one photo or test |
| `tests/` | `PYTHONPATH=.:tests python -m unittest discover -s tests` |

Built by Dara Miao with help from AI coding assistants. Inspired by Long Le's
[claude-paints-jensen](https://github.com/vlongle/claude-paints-jensen). See [CREDITS.md](CREDITS.md).
