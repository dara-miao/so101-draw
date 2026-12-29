# so101-draw

An SO-101 robot arm that draws pictures on paper with a pen.

![The finished picture: Canton Tower over the Pearl River, inked by the arm and coloured by hand](docs/photos/cover.jpg)

**Canton Tower over the Pearl River.** The arm drew all 68 black lines on A4 in one 19-minute run. The colour and the
`DARA x GROK` signature are by hand.

*I'm a tech content creator, and I made this for a collab post with Grok.*

## How it got there

| Photo | What happened |
|---|---|
| <img src="docs/photos/00-dots.jpg" width="240" alt="First try: words as two rows of dots, marker taped in the gripper"> | **First try.** The arm moved too fast and barely touched the paper, so the words came out as dots. |
| <img src="docs/photos/01-broken-letters.jpg" width="320" alt="Broken letters, still hard to read"> | **Broken letters.** Slowing the arm helped, but the strokes were still uneven. |
| <img src="docs/photos/02-single-line-letters.jpg" width="240" alt="The word made, readable"> | **Slower, with letters made of single lines.** Readable. |
| <img src="docs/photos/03-practice-sheet.jpg" width="320" alt="Practice sheet full of letters"> | **A lot of practice**, first with a marker, then a thin pen. |
| <img src="docs/photos/04-first-tower.jpg" width="240" alt="First tower drawn by the arm"> | **First tower**, after finding the real pen position and the right pressure. |
| <img src="docs/photos/05-robot-ink.jpg" width="320" alt="The finished black ink drawing"> | **The finished ink**, straight from the arm. |
| <img src="docs/photos/06-final-with-arm.jpg" width="240" alt="The coloured, signed picture with the arm"> | **Coloured and signed**, with the arm that drew it. |

## What made it work

The motor readings said the arm was within 0.4 mm of the plan. Photos of the paper showed ink 2 to 4 mm away.

1. **The pen tip was in the wrong place in the code.** Marks landed 8 to 38 mm off. Photographing nine touch marks gave the
   real position, and brought that to about 1 mm.
2. **The pen was pressed too hard**, so it bent and dragged. Now the arm feels for the paper and presses 3 mm past first touch.
3. **Line ends had small ticks.** Pressing slides the tip about 1.8 mm, so the arm now lands and lifts to cancel that.

The [work log](WORK_LOG.md) has every measurement, including what did not work.

## Try it without an arm

```sh
git clone https://github.com/dara-miao/so101-draw
cd so101-draw
python3 -m venv .venv && source .venv/bin/activate
pip install -e .
python draw.py simulate pearl-river-color --steady
```

This saves a picture of the expected ink and never touches the arm. `python draw.py list` shows the other drawings.

## Draw with a real arm

See the [setup guide](docs/setup.md). **Read its safety notes first:** the arm drops if the motors turn off while nobody is
holding it. The saved settings only fit the original desk, arm and pen.

## What's inside

| Folder or file | What it does |
|---|---|
| `draw.py` | The main program: list, simulate, measure, draw |
| `drawings/` | Canton Tower, the Pearl River and the letters |
| `control/` | Moves the pen and finds the paper by touch |
| `so101_draw/` | Arm model, planning, previews |
| `tools/` | Calibration and checks |
| `experiments/` | Older scripts the final drawing does not use |
| `strokes/`, `profiles/`, `calibration/` | Saved drawings and settings |
| `tests/` | Run with `PYTHONPATH=.:tests python -m unittest discover -s tests` |

## License

The code is under the [MIT license](LICENSE). The artwork and photos are © 2026 Dara Miao, all rights reserved.
See [ART-LICENSE.md](ART-LICENSE.md).

Built by Dara Miao. Credits are in [CREDITS.md](CREDITS.md).
