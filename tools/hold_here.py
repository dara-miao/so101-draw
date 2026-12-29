"""Turn torque on at the arm's present pose, without a jump. Someone must be holding the arm.

  python tools/hold_here.py --supported
"""
import sys, time
import numpy as np
from control.probe_page import MAX_TEMP
from control.port import PORT
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints
from so101_draw.kinematics import tip_positions

if "--supported" not in sys.argv:
    sys.exit("hold the arm, then pass --supported")
with _open_follower(PORT, "dara_follower") as bus:
    temps = bus.sync_read("Present_Temperature", normalize=False)
    if max(temps.values()) >= MAX_TEMP:
        sys.exit(f"too warm: {temps}")
    if any(bus.sync_read("Torque_Enable", normalize=False).values()):
        sys.exit("torque is already on")
    a = read_joints(bus); time.sleep(0.3); b = read_joints(bus)
    if np.max(np.abs(a - b)) > 0.6:
        sys.exit("arm is still moving; hold it steady")
    z = tip_positions(b)[2]
    if z < 125:
        sys.exit(f"pen too low (model height {z:.0f}, need 125); lift it a little")
    raw = bus.sync_read("Present_Position", normalize=False)
    bus.sync_write("Goal_Position", raw, normalize=False)
    goal = bus.sync_read("Goal_Position", normalize=False)
    if any(abs(goal[j] - raw[j]) > 3 for j in raw):
        sys.exit(f"goals did not take: {goal}")
    bus.enable_torque()
    time.sleep(0.5)
    print("torque on, moved", np.abs(read_joints(bus) - b).max().round(1), "deg; pose", read_joints(bus).round(1))
