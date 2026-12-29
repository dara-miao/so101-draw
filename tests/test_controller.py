import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from so101_draw import arm
from so101_draw.controller import check_start, read_joints
from so101_draw.kinematics import JOINT_NAMES
from so101_draw.planner import build_trajectory, load_grid
from so101_draw.strokes import load_plan
from so101_draw.thermal import check_temperatures


class Bus:
    def __init__(self, position):
        self.position = position.copy()
        self.goal = position.copy()
        self.calibration = {
            name: SimpleNamespace(range_min=0, range_max=4095) for name in JOINT_NAMES
        }
        self.calibration["shoulder_lift"] = SimpleNamespace(range_min=804, range_max=3196)
        self.writes = []
        self.temperatures = iter(())
        self.direct = {}
        self.status = 0
        self.torque = 1

    def sync_read(self, register, motors=None, *, normalize, num_retry):
        if normalize:
            values = {"Present_Position": self.position, "Goal_Position": self.goal}
            return dict(zip(motors, values[register]))
        value = {"Status": self.status, "Present_Temperature": 34, "Moving": 0,
                 "Torque_Enable": self.torque, "Present_Load": 0}[register]
        result = dict.fromkeys((*JOINT_NAMES, "gripper"), value)
        if register == "Present_Temperature":
            result["gripper"] = next(self.temperatures, 34)
        return result

    def read(self, register, motor, *, normalize, num_retry):
        if register != "Present_Temperature":
            raise AssertionError("positions must use synchronized reads")
        return self.direct.get(motor, 34)

    def sync_write(self, register, values, *, normalize):
        self.writes.append(values)
        self.position = np.array([values[name] for name in JOINT_NAMES])


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.grid = load_grid("profiles/dara_follower-black.json")
        self.q, self.uvh, self.drawing, _ = build_trajectory(
            load_plan("strokes/square.json"), self.grid
        )
        self.bus = Bus(self.q[0])

    def test_square_rejects_observed_pose_reset_and_low_hover_without_writes(self):
        for reason in ("torque", "limit", "stale", "start", "clearance"):
            with self.subTest(reason=reason):
                b = Bus(self.q[0])
                if reason == "torque":
                    b.torque = 0
                elif reason == "limit":
                    b.position[1] = -104.88
                elif reason == "stale":
                    b.goal[1] = -175.82
                elif reason == "start":
                    b.position[1] = b.goal[1] = -80
                with self.assertRaisesRegex(RuntimeError, {
                    "torque": "Torque_Enable", "limit": "calibrated", "stale": "stale",
                    "start": "raised start", "clearance": "clearance",
                }[reason]):
                    arm._follow(b, self.q, self.drawing, self.uvh, self.grid, [])
                self.assertFalse(b.writes)

    def test_reject_late_out_of_range_frame_before_first_write(self):
        self.q[-1, 1] = 108
        with self.assertRaisesRegex(ValueError, "calibrated"):
            check_start(self.bus, self.q)
        self.assertFalse(self.bus.writes)

    def test_valid_short_raised_move_is_paced(self):
        start = self.q[0].copy()
        start[1] -= 10
        b = Bus(start)
        end = start.copy()
        end[0] += 0.5
        log = []
        with patch.object(arm.time, "sleep"):
            arm._follow(b, np.array([start, end]), np.zeros(2, bool),
                        np.array([[0, 0, 1], [0.01, 0, 1]]), self.grid, log)
        self.assertEqual(len(log), 4)
        np.testing.assert_allclose(read_joints(b), end)

    def test_stationary_spike_requires_two_clean_rechecks_and_preserves_peak(self):
        self.bus.temperatures = iter([34, 45, 34, 34])
        with self.assertLogs("so101_draw.thermal", level="WARNING"):
            peaks = check_temperatures(self.bus, samples=2)
        self.assertEqual(peaks["gripper"], 45)
        for sequence in ([34, 45, 34, 45], [34, 45, 34, 34, 45], [34, 48], [34, 45, 52]):
            with self.subTest(sequence=sequence):
                self.bus.temperatures = iter(sequence)
                with self.assertRaises(RuntimeError):
                    check_temperatures(self.bus, samples=3)
        self.bus.direct["gripper"] = 45
        with self.assertRaisesRegex(RuntimeError, "inconsistent"):
            check_temperatures(self.bus)
        self.bus.status = 1
        with self.assertRaisesRegex(RuntimeError, "Status"):
            check_temperatures(self.bus)
