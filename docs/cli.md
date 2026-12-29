# The older `so101_draw` command line

Turns photos and text into stroke files, previews them, and teaches the page. For drawing on paper, use `draw.py`
(see the [README](../README.md)); it gave the good results.

## Install

```sh
cd so101-draw
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
```

Hardware control needs LeRobot as well:

```sh
python -m pip install -e '.[arm]'
```

## Draw from a picture

```sh
python -m so101_draw from-image path/to/photo.jpg -o strokes/view.json
python -m so101_draw preview strokes/view.json -o out/view
```

Open `out/view/preview.png`. Adjust `--keep-frac` (more edges) or
`--max-strokes` if the line drawing is too sparse or too busy.

## Draw text

```sh
python -m so101_draw from-text 'made by GrokBuild' -o strokes/credit.json
python -m so101_draw preview strokes/credit.json -o out/credit
```

## Preview only

```sh
python -m so101_draw preview strokes/something.json -o out/preview
```

This never talks to the arm. It writes `preview.png` and `report.json`.

## Practice before the real drawing

1. Preview until the PNG looks right.
2. Teach the page once per desk setup:

```sh
python -m so101_draw teach --port /dev/tty.usbmodemXXXX --id my-follower
```

3. Air rehearsal (tip stays raised):

```sh
python -m so101_draw practice --mode air --strokes strokes/credit.json --port PORT --id ID --count N
```

Add `--execute` only when you want the arm to move. Without it, the command
only plans the path.

### Paced air practice for `dara_follower`

This setup dragged the pen at low hover. Use `--smooth-air` for rehearsal
on this follower. The legacy playback and ink commands below are **not**
validated for this setup or its installed LeRobot version.

```sh
python -m so101_draw practice --mode air --smooth-air --id dara_follower \
  --strokes strokes/canton_tower.json --count 2 -o out/tower_dry_run
```

This dry run uses the taught contact grid and the separate raised hold in
`profiles/dara_follower-black-air.json`. It targets 60 mm of modeled lift
over the strokes. The 50 Hz controller eases speed changes, holds wrist roll
fixed and may traverse an outline backwards to shorten the crossing. It does
not edit the drawing, change gains or issue torque commands.

Live playback additionally requires `--port PORT --execute`, the recorded
raised home, matching gains, torque already on and a clear work area. Verify
the tip is raised visually; estimated clearance is not a physical sensor.
On a guard stop the last goal stays active. Inspect `plan.json` and
`motor-log.json` in the output folder before attempting another run.
Use a fresh output folder for each run. Never bypass a failed start check.

For a repeat of the exact same air route, add `--compensate-from out/air_tower_smooth_v2`
and choose a separate `-o` folder. The source must be a completed, uncompensated
smooth-air run. The controller filters signed position errors from that pass,
limits the correction to half the measured lag before rounding and tapers it
out at home. The nominal and corrected goals are both monitored. Do not apply
air corrections to contact strokes.

### Center swatch preflight (no motion)

`python -m so101_draw center-check` simulates a single dash from the local
observations in `out/scrap_center_check/observations.json`. Add `--port PORT`
to verify the recorded raised pose and compare 200 pairs of group and individual
temperature readings. The check never moves the arm. It fails at 48°C or a
spread over 3°C on any one motor. A pass does not establish paper contact or
resolve an intermittent fault. Never use the legacy path to bypass a stop.

### Legacy contact practice

4. One short dash on scrap:

```sh
python -m so101_draw practice --mode swatch --port PORT --id ID --execute
```

5. Draw a few strokes at a time on scrap, then the full page:

```sh
python -m so101_draw practice --mode draw --strokes strokes/credit.json --port PORT --id ID --start 0 --count 6 --execute
```

## Portrait and landmark drawings

Jensen and Canton Tower are saved stroke plans, drawn as clean line art.
Preview those files directly. Do not regenerate them from a photo, and do
not overwrite them from the older simplified line drawings.

```sh
python -m so101_draw preview strokes/jensen.json -o out/jensen
python -m so101_draw preview strokes/canton_tower.json -o out/canton_tower
python -m so101_draw preview strokes/made_by_grokbuild.json -o out/made_by_grokbuild
```

`from-image` is still the general path for a normal photo or a clean line drawing.
A busy photo goes through edge detection, which can look scribbly.
Force the mode with `--style lineart` or `--style photo`.
