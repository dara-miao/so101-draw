# Work log

Newest session first. "Measured" means seen on the real arm or paper. "Simulated" and "guess" are labelled.
Commands run from the repo folder, with a Python that has LeRobot installed.
Files under `out/` are run logs and photos kept on the original machine; they are not in the repo.

## 2026-12-28: horizontal Pearl River picture, thin pen

### Status: finished
- **The official picture is done.** Clean A4, landscape, thin pen, 68 lines,
  no stops, 1126 s (19 min; the program had guessed 30). Motor log: 0.6 mm off line at worst, usually 0.2 to 0.4.
  Hottest motor afterwards 38 C. Photos of the finished sheet (20 to 28 below): everything is there and
  recognisable, the tower's lower left edge is solid, birds are V's and ripples are wavy. Still visible: fine waves in the
  lines, and small ticks or specks at the ends of a few ripples. Judged by eye, not measured.
- Command: `draw.py draw pearl-river-color --paper --steady --yes`. It is `pearl-river-wide` (94 lines) without the sun and
  clouds, which Dara wanted to colour in by hand. Line numbers: boats 1-10, tower 11-26, city 27-39, hills 40-43,
  bank 44-47, water 48-65, birds 66-68.
- Afterwards Dara coloured it by hand, left the sky white with no sun or clouds, and wrote `DARA x GROK`. Motors are off.
- The exact page fit and paper heights used are in `calibration/2026-12-28/`.

### How to draw it again
1. Pen, table and arm base unchanged: tape an A4 in the same place (mark the old corners on the table first), landscape,
   tape on all four sides. A few mm off only shifts the picture. This worked: heights from the old sheet were reused and
   the clean sheet got no touch dots.
2. Pen, table or base changed: on a scrap sheet run `draw.py measure pearl-river-color --paper --steady`, photograph the
   marks, run `tools/check_marks.py` (or `tools/fit_paper.py` after a pen change), then draw a few pieces with `--only`.
3. Judge by photo. Then draw the lot. Redo one line with `--only N` while the sheet is still taped.
4. `tools/raise_arm.py` lifts the arm clear for changing paper; `--aside` also swings it right, off the page, for a photo.

### Progress photos
A selection is in `docs/photos/`, in order. The first dotted attempt is `00-dots.jpg`.

### Colour plan given to Dara
- Sun yellow to orange, about 7 cm across, just right of the tower, bottom edge behind the hills. Sky yellow-orange, pink,
  then light purple at the top. Clouds pink with purple under. Tower magenta to blue. City blue-purple with yellow windows.
  Hills dusty purple. River teal or blue with orange and pink streaks. Boats red-orange sails, brown hulls. Birds black.
- Light colours first, pink between yellow and purple. Test markers for smearing on the old sheet first.

### Open ideas, none needed for this picture
- The smallest waves (about 0.25 mm) are close to one motor step and will not tune away.
- Ink still sits 1 to 3 mm further from the arm than planned, evenly, so shapes are fine.
- `tools/show_place.py` does not know `--paper`. The time estimate is about 1.6x too long.
- Letters (`DARA X / GROK BUILD`) have not been retried since the pen tip fix. Worth trying with `--paper --steady`.

### Main finding: the code had the wrong pen tip position
- Measured, from a photo of nine touch marks on an A4 sheet: marks landed 8 to 38 mm from the plan (after the best
  shift and turn). The row nearest the arm was about 25% too narrow, so a drawing would have come out warped.
- Cause: `TIP_IN_WRIST_MM` in `so101_draw/kinematics.py` was (-10, -107.5, -137). The fit gives (27.4, 0.8, -98.8).
  Fitted marks miss by 0.5 to 5.0 mm. Fitted table height is about 25 mm in the arm's frame; the old tip put it near 105.
- Probably also part of why words slanted and letters were uneven. Not proven.
- Not settled: two corners Dara touched by hand were left out of the fit, and it misses them by 13 and 18 mm. Either the
  far left and right are less accurate, or guiding by hand bends the arm. Adding them, or joint-offset terms, made
  marks fit worse, so they were not used. The second set of touches (below) settled it for drawing: 0.1 to 1.0 mm.

### Second set of touches: the fix holds, and what was left is now cancelled
- Measured (photo `out/calibration/2026-12-28-touch-marks-2.jpg`): marks 1.2 to 9.0 mm from the plan, against 8 to 38
  before. The miss was smooth: far marks too near the arm, near marks too far away and to the right.
- A shift + stretch + twist correction ("bend" in `out/paper_fit.json`) leaves 0.1 to 1.0 mm on the marks used, and 0.4 to
  1.9 mm on marks left out of the fit. Reading the photo is itself only good to about 1 mm. Not yet confirmed by new marks.
- Touch 9 (near right) dragged a 9.7 mm streak and read 20 mm too low. Dara checked: the pen is not loose. The arm gave
  way so gradually that `probe` took it for sag. `control/probe_page.py` now also compares with the lowest offset so far.
- `draw.py measure` refused to save those heights (9.8 mm disagreement, limit 2.5). Keep that check.
- `tools/check_marks.py --save` compares a photo with the plan and stores the correction. Every touch is now logged in
  `out/draw/NAME/touch-N.json`.

### First boat: motors right, ink wrong, because the pen is pressed too hard
- The motor log said 0.2 to 0.4 mm off line. The ink was 2 to 4 mm away from it, mostly away from the arm, with corners
  cut and lines ending early. **The motor log cannot see the pen bending or dragging. Only a photo can.**
- Placement is good: the boat is within a few mm of where it belongs. Overlay: `tools/overlay_photo.py`.
- Measured from `touch-N.json` with `tools/contact_from_touches.py`: the pen first touches 0.5 to 8 mm before the detector
  fires, so drawing at "touch minus 2 mm" really pushed 1 to 9 mm past contact, 6 to 9 at seven of nine places.
- Confirmed on paper: at 2 and 3 mm past contact the ink copies the motor log almost wave for wave, with a steady offset
  of 1 to 1.5 mm away from the arm. 2 mm leaves gaps, 3 mm does not. Overlays: `out/calibration/*-overlay.png`.
- So with light pressure the motor log CAN be trusted again, and the waves left (about 2 mm apart) are motor motion.
- First-contact heights are not a clean plane (1 to 3 mm off a smooth fit), so light pressure needs a better height map.

### The leftover waves (0.23 mm) are close to what these motors can do
- Measured in the air with `tools/air_tune.py`, no paper used. Waves in the air match the waves on paper (0.23 mm).

| Setting | Waves, mm |
|---|---|
| As it draws now, first and last run | 0.23, 0.30 |
| Position correction almost off | 0.25 |
| Double speed | 0.27 |
| Correction off, normal / 2x / 4x speed | 1.06 / 0.97 / 1.01 |
| Correction off, plus a tiny vibration | 0.82 |

- I expected my correction loop to be causing the waves. Wrong: without it they are about four times worse. Kept as is.
- Calculated: one motor step (360/4096 degree) moves the pen 0.48 mm for the base and 0.27 mm for the elbow at that spot.
  Waves of this size are what that step size would give, so more tuning is unlikely to help much.
- `draw.py` with `--paper` now finds first contact in each touch, fits a smooth height map, and presses 3 mm past it.
  2 mm and 3 mm were compared by drawing two real buildings; 3 mm won.
- The steady 1 to 1.5 mm ink offset is not corrected. It moves the whole picture together, so it does not matter.

### Tower: good, with two flaws found and fixed
- Measured: the tower is clearly recognisable and the ink follows the plan its whole height. Motor waves average about
  0.3 mm, a little more than the boat. Overlay: `out/calibration/2026-12-28-tower-overlay.png`.
- Flaw 1: the lower left edge was dotted. That line used one flat plane for the paper height, and it was 1.2 mm too high at
  exactly that spot. `draw.py` now follows the height map at every point (`drawing_page`).
- Flaw 2: tails of 3 to 4 mm where lines end, for example on the antenna. The old lift dropped the sideways correction as soon
  as it started. `control/write_page_steady.py` now keeps correcting until the pen is off the paper (`CLEAR_MM`).
- Later: line ends needed one more fix (see "Six more pieces"). The dotted edge is solid on the official sheet.

### Five small pieces: tails better, but the far end was still pressed too hard
- Cloud, bank and ripples are good. The bird's V came out about half as deep as planned while the motors drew it right.
- Cause: `first_contact` only searched the last 22 samples and fitted the give freely, so on the far-left touches it locked
  onto noise (10 and 10.5). The recordings show push-back from about 17 to 19, so the pen went roughly 9 mm too deep there.
- Now: whole last 30 mm of each touch, fixed give of 0.6, and a smooth surface over all nine touches. It gives 14 to 17 far
  away and keeps the heights the paper already proved (buildings 19.3, ripples about 20). Single touches are still noisy by
  a few mm, so trust the surface and the paper, not one reading.
- Ripples were 0.56 mm high and the motors flattened them. They are now 1.1 mm high.
- The far-end change was then confirmed on paper (next section).

### Six more pieces: shapes right, ticks left at line ends
- Birds on the right are clear V's, cloud and sun lines are solid: the far-end pressure fix is confirmed on paper.
- Every line still had a tick of about 2 mm, pointing at the arm, at its start and end. Same size as the steady ink offset:
  pressing slides the tip away from the arm, lifting lets it back. Overlay: `2026-12-28-six-pieces-overlay.png`.
- `control/write_page_steady.py` now lands 1.8 mm further out and draws back as the push comes on, and the reverse when lifting
  (`SLIDE_MM`). Checked on paper with three lines: clean ends.

### What changed in the code
- `draw.py --paper`: uses `out/paper_fit.json` (pen tip, sheet position, fixed wrist pose, visible area inside the tape).
  Centres the picture on the visible paper, level, size 1.6 (213 x 154 mm). Without `--paper` nothing changes.
- With `--paper` the wrist keeps one angle and roll for the whole picture; before, it followed the uneven taught points.
- `tools/fit_paper.py`: photo marks to `out/paper_fit.json`. Its docstring says what to edit for a new photo.
- `draw.py measure` plays a sound at each touch and saves joint angles in `heights.json`, for refitting.
- A turned drawing may now go past the taught page (`control/write_page_v1.py`, `control/write_page_steady.py`).
- `tools/show_place.py`: points at the picture's corners in the air. It does not know `--paper` yet.
- Checked: all 30 tests pass on the final code. Simulated: 0.2 mm off line, all lines inked.

### Tried, and what happened
| Tried | Result (measured) |
|---|---|
| Reading sheet corners with the arm limp | A 297 mm edge read as 343 mm. Hand tilt moves the reading by centimetres. |
| Same, with the wrist powered (`tools/find_paper.py`) | Read 356 mm. I wrongly took this for Legal paper; the sheet is A4. The wrong pen tip explains part of it. |
| Pointing at corners from the air | Too high above the paper for Dara to judge. A photo of touch marks works much better. |
| Joint stiffness 48 (`--steady`) shake check, pen up | No shaking. Used for all later drawing, including the official one. |
| First full nine-touch measurement | Completed, heights agreed within 1.9 mm. Now void: the placement changed. |

### Working with the arm
- Limits: start below 48 C, pause at 55 C. Do not raise them. Motors only go off while someone holds the arm.
- Warn before motion and wait for a clear "go". People lean in for photos.
- The sheet is taped on all sides and must not move. After any pen change, measure again and refit the tip.
- Touch marks are 3 to 4 mm skids, not dots. They follow the drawing's lines, so they do not form straight rows.
- SciPy is not needed; NumPy is enough.

## 2026-12-27: first attempts with a marker

### What went wrong, and how sure we are
1. Confirmed: the first replay program streamed at about 50 mm/s and never waited. The pen moved 16 to 23 mm of each 50 mm
   stroke, so letters became dots. Photo: `docs/photos/00-dots.jpg` (marker taped in the gripper; two rows of dots).
2. Confirmed: the paper was met 9 to 25 mm above the taught height, varying over the page. Heights must be measured by touch.
3. Confirmed: outline letters with lines 3 mm apart merge with a 2 mm marker. Single-line letters fixed that.
4. Confirmed: the joints stick, then jump, by up to 2 mm at the pen.
5. Confirmed: the arm's page map was 11.6 mm off on average. The cause was found the next day: the wrong pen tip position.

### What was tried
| Change | Result on paper |
|---|---|
| Slow motion, position feedback, measured heights | Big improvement, dots became lines |
| Single-line letters | Big improvement |
| Lighter press, gliding motion, stiffer base joint | Motor readings better, paper worse (gaps) |
| Pressure control: feel for 4 mm of push, then hold it | Worse in a side-by-side test |
| Starting O partway down its left side, with an overlap | Much better O |
| G as two strokes | Better shape, but the second stroke landed beside the first |

### Lessons
- Judge by a photo of the paper, not by the logged numbers.
- Near-vertical lines wobble most, because the base joint barely turns and sticks. Slanted and sideways lines come out straighter.
- Small letters (12 mm) make a 1.5 mm jump look huge. Bigger shapes hide it.
- If every touch reads the same height, the pen was already on the paper. Do not trust it.
