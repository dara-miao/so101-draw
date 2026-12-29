"""Raise the pen well clear of the table and hold there, for changing the paper. Motors stay on.
Add --aside to then swing slowly to the right, off the paper, for a photo."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import draw
from control.probe_page import move
from control.port import PORT
from so101_draw import kinematics
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints

UP = np.array([0.0, -45.0, 96.0, -82.0, 84.0])
kinematics.TIP_IN_WRIST_MM = np.array(draw.json.loads(draw.PAPER.read_text())["tip"])
with _open_follower(PORT, draw.ARM_ID) as bus:
    here = draw.ready(bus); z = kinematics.tip_positions(np.linspace(here, UP, 80))[:, 2]
    if z.min() < z[0] - 3:
        sys.exit(f"that path dips {z[0] - z.min():.0f} mm; not moving")
    move(bus, here, UP, 15)
    if "--aside" in sys.argv:
        move(bus, UP, UP + [60, 0, 0, 0, 0], 10)
    print("pen raised", (kinematics.tip_positions(read_joints(bus))[2] - z[0]).round(), "mm; hottest", max(draw.temps(bus).values()))
