"""Read-only checks shared by the two STS3215 playback paths."""

import numpy as np

from .kinematics import JOINT_LIMITS_DEG, JOINT_NAMES
from .thermal import check_temperatures

TICK = 360 / 4095


def read_joints(bus, register="Present_Position"):
    values = bus.sync_read(register, JOINT_NAMES, normalize=True, num_retry=1)
    q = np.array([values[name] for name in JOINT_NAMES], dtype=float)
    if not np.isfinite(q).all():
        raise RuntimeError(f"invalid {register} feedback")
    return q


def check_health(bus):
    check_temperatures(bus)
    for register, limit in (("Torque_Enable", 1), ("Present_Load", 400)):
        values = bus.sync_read(register, normalize=False, num_retry=1)
        for name in (*JOINT_NAMES, "gripper"):
            value = values[name]
            ok = value == 1 if register == "Torque_Enable" else abs(value) < limit
            if not ok:
                raise RuntimeError(f"{name} {register}={value}")


def check_start(bus, path):
    """Validate the entire path and current hold. Never power up or reposition."""
    if path.ndim != 2 or path.shape[1] != 5 or not len(path) or not np.isfinite(path).all():
        raise ValueError("invalid playback path")
    check_health(bus)
    if any(bus.sync_read("Moving", normalize=False, num_retry=1).values()):
        raise RuntimeError("arm already moving")
    measured = read_joints(bus)
    goal = read_joints(bus, "Goal_Position")
    # LeRobot degrees are relative to the midpoint of each calibrated range,
    # not the middle raw encoder tick. Respect both firmware and model limits.
    for j, name in enumerate(JOINT_NAMES):
        cal = bus.calibration[name]
        radius = (cal.range_max - cal.range_min) * TICK / 2
        lo, hi = JOINT_LIMITS_DEG[j]
        lo, hi = max(lo, -radius) + 0.5, min(hi, radius) - 0.5
        if not lo <= measured[j] <= hi:
            raise RuntimeError(f"{name} too close to or outside calibrated limits")
        if not lo <= goal[j] <= hi:
            raise RuntimeError(f"{name} stale or out-of-range goal")
        if path[:, j].min() < lo or path[:, j].max() > hi:
            raise ValueError(f"{name} path outside calibrated limits")
    if np.max(np.abs(goal - path[0])) > TICK or np.max(np.abs(measured - path[0])) >= 2:
        raise RuntimeError("not at the recorded raised start; no motion sent")
    return measured
