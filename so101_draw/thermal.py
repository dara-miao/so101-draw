"""Cross-check follower temperature telemetry without writing motor registers."""

import logging
import math

from .kinematics import JOINT_NAMES

NAMES = (*JOINT_NAMES, "gripper")
MAX_C = 48
MAX_SPREAD_C = 3


def _pair(bus, sample):
    status = bus.sync_read("Status", normalize=False, num_retry=1)
    for name in NAMES:
        if status[name] != 0:
            raise RuntimeError(f"{name} servo Status={status[name]} at sample {sample}")

    def checked(name, value):
        if not math.isfinite(value) or not 0 <= value < MAX_C:
            raise RuntimeError(f"{name} Present_Temperature={value} at sample {sample}")
        return value

    group = bus.sync_read("Present_Temperature", normalize=False, num_retry=1)
    for name in NAMES:
        checked(name, group[name])
    return {
        name: (group[name], checked(name, bus.read(
            "Present_Temperature", name, normalize=False, num_retry=1
        )))
        for name in reversed(NAMES)
    }


def check_temperatures(bus, samples=1):
    """Only a stationary preflight can confirm a single sub-limit outlier."""
    if samples < 1:
        raise ValueError("at least one temperature sample is required")
    bands = {}
    peaks = {}
    confirmed_once = False
    for i in range(samples):
        pair = _pair(bus, i)
        for name, readings in pair.items():
            peaks[name] = max(peaks.get(name, 0), *readings)
            values = (*bands.get(name, ()), *readings)
            if max(values) - min(values) <= MAX_SPREAD_C:
                bands[name] = min(values), max(values)
                continue

            problem = f"{name} inconsistent temperature {values} C at sample {i}"
            if samples == 1 or confirmed_once or i == 0:
                raise RuntimeError(problem)
            # Require both read methods to return to the previous band twice.
            # Never discard a hot reading, a status alarm or another anomaly.
            for _ in range(2):
                for motor, confirm in _pair(bus, i).items():
                    peaks[motor] = max(peaks[motor], *confirm)
                    span = (*bands[motor], *confirm)
                    if max(span) - min(span) > MAX_SPREAD_C:
                        raise RuntimeError(f"{problem}; {motor} failed confirmation {confirm}")
                    bands[motor] = min(span), max(span)
            confirmed_once = True
            logging.getLogger(__name__).warning("%s; two rechecks returned to baseline", problem)
    return peaks
