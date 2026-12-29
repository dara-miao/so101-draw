# Drawing with a real arm

## Safety

- Keep clear while it moves. Ctrl-C stops it and lifts the pen.
- Hold the arm before turning the motors off or unplugging it, or it will drop.
- It will not start with a motor at 48 C or hotter, and pauses at 55 C.

## Set up

You need an SO-101 follower calibrated with LeRobot, a pen taped to the gripper, and paper taped down on all four sides.

```sh
pip install -e '.[arm]'
export SO101_PORT=/dev/cu.usbmodemXXXX     # your arm's port
```

You can also save the port in a file called `.so101-port` in the repo folder.

**The saved settings only fit the original desk, arm and pen.** For your own setup:

1. Change `ARM_ID` in `draw.py` and `"dara_follower"` in the other scripts.
2. Teach the page. See [cli.md](cli.md).
3. Fit the pen tip with `tools/fit_paper.py`. This is still manual: you type in where the marks are in your photo.

## Draw

```sh
python draw.py hold                                         # hold the arm; motors turn on
python draw.py measure pearl-river-color --paper --steady   # on a scrap sheet: touches it to find its height
python draw.py draw pearl-river-color --paper --steady      # on the clean sheet
python draw.py rest                                         # hold the arm; motors turn off
```

- `--only 3,7` redraws lines 3 and 7. `--count 8` stops after 8 lines. `--start 8` carries on.
- Measure again whenever the paper, pen or arm base moves.
- The page fit and paper heights from the finished picture are in [calibration/2026-12-28](../calibration/2026-12-28).
  `--paper` reads them from `out/paper_fit.json` and `out/draw/pearl-river-color/heights.json`.

## Running the scripts in `tools/`

Run them from the repo folder with `PYTHONPATH=.`, for example `PYTHONPATH=. python tools/raise_arm.py`. Many are tied to one
photo or test, so read the top of the file first.
