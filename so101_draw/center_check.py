"""Read-only readiness check for the recorded center swatch, not a page calibration."""

import json
from pathlib import Path

import numpy as np

from .arm import _open_follower
from .kinematics import JOINT_NAMES, tip_positions
from .smooth_air import TICK
from .thermal import check_temperatures


def plan_dash(observations):
    """Simulate descent, one short pan, and lift at the end of the mark."""
    if observations["joint_order_deg"] != list(JOINT_NAMES):
        raise ValueError("unexpected joint order")
    home, raised, clear, contact = [
        np.array(observations[key], float)
        for key in ("raised_goal_deg", "raised_measured_deg",
                    "observed_slightly_clear_deg", "observed_touching_deg")
    ]
    poses = np.stack([home, raised, clear, contact])
    if (poses.shape != (4, 5) or not np.isfinite(poses).all()
            or not home[1] < raised[1] < clear[1] < contact[1]
            or np.ptp(poses[1:, [0, 2, 3, 4]], axis=0).max() > 0.25):
        raise ValueError("inconsistent local contact observations")

    # Stop five ticks past barely clear, well short of the observed press.
    # These are command estimates, not a measurement of contact pressure.
    steps = round((clear[1] - home[1]) / TICK) + 5
    if not 5 < steps <= 80 or home[1] + steps * TICK > contact[1] - 1:
        raise ValueError("insufficient margin to the observed press")
    down = np.tile(home, (steps + 1, 1))
    down[:, 1] += np.arange(steps + 1) * TICK
    dash = np.tile(down[-1], (17, 1))
    dash[:, 0] += np.arange(1, 18) * TICK
    lift = down[-2::-1].copy()
    lift[:, 0] = dash[-1, 0]
    return down, dash, lift


def check_center(folder, port=None):
    folder = Path(folder)
    obs = json.loads((folder / "observations.json").read_text())
    down, dash, lift = plan_dash(obs)
    length = np.linalg.norm(tip_positions(dash[-1]) - tip_positions(down[-1]))
    report = dict(dry_run=True, estimated_dash_mm=round(float(length), 2),
                  frames=len(down) + len(dash) + len(lift), hardware_checked=False)
    if port:
        with _open_follower(port, obs["robot_id"]) as bus:
            report["peak_temperature_c"] = check_temperatures(bus, samples=200)
            for reg, expected in (("Moving", 0), ("Torque_Enable", 1)):
                if any(v != expected for v in bus.sync_read(reg, normalize=False).values()):
                    raise RuntimeError(f"unexpected {reg} state")
            for reg, ref, tolerance in (
                ("Goal_Position", down[0], 0.01),
                ("Present_Position", down[0], 2.0),
                ("Present_Position", obs["raised_measured_deg"], 1.0),
            ):
                values = bus.sync_read(reg, JOINT_NAMES, normalize=True)
                if not np.all(np.abs(np.array([values[n] for n in JOINT_NAMES]) - ref) < tolerance):
                    raise RuntimeError(f"{reg} outside recorded center hold")
            report["hardware_checked"] = True
    return report
