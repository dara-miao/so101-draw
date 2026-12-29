import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from so101_draw import arm, smooth_air
from so101_draw.center_check import plan_dash
from so101_draw.kinematics import JOINT_NAMES, tip_positions
from so101_draw.planner import load_grid
from so101_draw.strokes import load_plan, stroke_arrays


class SimulatedBus:
    """Only understands position commands; a torque or gain write fails the test."""

    def __init__(self, setup, stalled=False):
        self.home = np.array(setup["home_deg"])
        self.gains = setup["expected_p"]
        self.pos = self.home.copy()
        self.goals = dict.fromkeys((*JOINT_NAMES, "gripper"), 2048)
        self.calibration = {
            name: SimpleNamespace(range_min=0, range_max=4095) for name in self.goals
        }
        self.commands = []
        self.stalled = stalled

    def sync_read(self, name, motors=None, *, normalize, num_retry):
        if normalize:
            values = self.pos if name == "Present_Position" else self.home
            return dict(zip(motors, values))
        if name == "Goal_Position":
            return self.goals.copy()
        if name == "P_Coefficient":
            return dict(zip(JOINT_NAMES, self.gains))
        value = {"Torque_Enable": 1, "Present_Temperature": 33, "Status": 0,
                 "Present_Load": 25, "Moving": 0}[name]
        return dict.fromkeys(self.goals, value)

    def read(self, name, motor, *, normalize, num_retry):
        if name != "Present_Temperature":
            raise AssertionError("unexpected register")
        return 33

    def sync_write(self, name, values, *, normalize):
        if name != "Goal_Position" or normalize or set(values) != set(JOINT_NAMES[:4]):
            raise AssertionError("unexpected motor command")
        self.goals.update(values)
        self.commands.append(values)
        if not self.stalled:
            ticks = np.array([self.goals[n] - 2048 for n in JOINT_NAMES])
            self.pos = self.home + ticks * smooth_air.TICK


class SmoothAirTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        profile = Path("profiles/dara_follower-black.json")
        cls.setup = json.loads(profile.with_name("dara_follower-black-air.json").read_text())
        cls.plan = load_plan("strokes/canton_tower.json")
        cls.plan["strokes"] = cls.plan["strokes"][:2]
        cls.grid = load_grid(profile)
        cls.q, cls.uvh, cls.ids, cls.floor = smooth_air.build_smooth_air(
            cls.plan, cls.grid, cls.setup
        )

    def test_geometry_and_speed(self):
        self.assertTrue(np.all(self.q[[0, -1]] == self.setup["home_deg"]))
        self.assertTrue(np.all(self.uvh[:, 2] == 1))
        self.assertEqual(np.ptp(self.q[:, 4]), 0)
        self.assertGreater(np.min(tip_positions(self.q)[:, 2] - self.floor), 55)
        self.assertLess(np.max(np.abs(np.diff(self.q, axis=0))), 0.18)
        for sid, (_, _, points) in enumerate(stroke_arrays(self.plan)):
            uv = self.uvh[self.ids == sid, :2]
            delta = (points[:, None] - uv[None]) * smooth_air.DEFAULT_PAGE_MM
            self.assertLess(np.linalg.norm(delta, axis=2).min(axis=1).max(), 1.5)

    def test_dry_run_and_contact_rejection(self):
        with tempfile.TemporaryDirectory() as out, patch.object(arm, "_open_follower") as op:
            kwargs = dict(port="", robot_id="dara_follower", smooth_air=True,
                          strokes_path="strokes/canton_tower.json", count=2, out_dir=out)
            arm.run_arm(mode="air", **kwargs)
            with np.load(Path(out) / "trajectory.npz") as path:
                self.assertFalse(path["drawing"].any())
                np.testing.assert_allclose(path["joints"], self.q)
            for mode in ("draw", "swatch"):
                with self.assertRaises(ValueError):
                    arm.run_arm(mode=mode, execute=True, **kwargs)
            op.assert_not_called()

    def test_short_crossing_preserves_source_order(self):
        original = json.dumps(self.plan)
        _, uvh, ids, _ = smooth_air.build_smooth_air(self.plan, self.grid, self.setup)
        first_end = uvh[ids == 0][-1, :2]
        next_start = uvh[ids == 1][0, :2]
        self.assertLess(np.linalg.norm((first_end - next_start) * smooth_air.DEFAULT_PAGE_MM), 15)
        self.assertEqual(json.dumps(self.plan), original)

    def play(self, bus, log):
        now = [0.0]

        def sleep(duration):
            now[0] += duration

        with patch.object(smooth_air, "time") as clock:
            clock.monotonic.side_effect = lambda: now[0]
            clock.sleep.side_effect = sleep
            smooth_air.follow_smooth_air(bus, self.q, self.floor, self.setup, log)

    def test_control_clock_and_return(self):
        bus = SimulatedBus(self.setup)
        log = []
        self.play(bus, log)
        np.testing.assert_allclose(np.diff([s["sent_s"] for s in log]), smooth_air.PERIOD)
        self.assertLess(len(bus.commands), len(self.q))
        np.testing.assert_allclose(bus.pos, bus.home)

    def test_refuse_unexpected_start(self):
        bus = SimulatedBus(self.setup)
        bus.pos[2] += 23 * smooth_air.TICK
        with self.assertRaisesRegex(RuntimeError, "raised start"):
            self.play(bus, [])
        self.assertFalse(bus.commands)

    def test_direction_correction_and_invalid_sources(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            info = dict(mode="air", smooth_air=True, finished=True,
                        profile="test", period_s=smooth_air.PERIOD)
            (root / "plan.json").write_text(json.dumps(info))
            measured = self.q.copy()
            measured[:400, 1] += 2.5
            measured[400:, 1] -= 0.6
            records = [dict(frame=i, goal=q.tolist(), measured=m.tolist())
                       for i, (q, m) in enumerate(zip(self.q, measured))]
            (root / "motor-log.json").write_text(json.dumps(records))

            def correct(q):
                return smooth_air.compensate_air(q, self.floor, root, "test")

            corrected = correct(self.q)
            self.assertLess(corrected[250, 1], self.q[250, 1])
            self.assertGreater(corrected[650, 1], self.q[650, 1])
            self.assertLess(np.max(np.abs(corrected - self.q)), 1.15)
            self.assertLess(np.max(np.abs(np.diff(corrected, axis=0))), 0.18)
            np.testing.assert_allclose(corrected[[0, -1]], self.q[[0, -1]])
            np.testing.assert_allclose(corrected[:, 4], self.q[:, 4])
            with self.assertRaisesRegex(ValueError, "clearance"):
                smooth_air.compensate_air(self.q, self.floor + 10, root, "test")
            with self.assertRaises(ValueError):
                correct(self.q[::-1])
            for change in (dict(finished=False), dict(compensate_from="prior"), dict(mode="draw")):
                (root / "plan.json").write_text(json.dumps({**info, **change}))
                with self.assertRaises(ValueError):
                    correct(self.q)

    def test_load_stop_names_the_motor_and_prevents_next_write(self):
        bus = SimulatedBus(self.setup)
        read = bus.sync_read

        def overload(name, *args, **kwargs):
            result = read(name, *args, **kwargs)
            if name == "Present_Load" and bus.commands:
                result["elbow_flex"] = -401
            return result

        bus.sync_read = overload
        log = []
        with self.assertRaisesRegex(RuntimeError, "elbow_flex Present_Load=-401 at frame 25"):
            self.play(bus, log)
        self.assertEqual(len(log), 25)

    def test_tracking_stop_does_not_jump_home(self):
        bus = SimulatedBus(self.setup, stalled=True)
        log = []
        with self.assertRaisesRegex(RuntimeError, "tracking guard"):
            self.play(bus, log)
        self.assertLess(max(s["max_error_deg"] for s in log), 3)
        self.assertLess(len(log), len(self.q))
        self.assertNotEqual(set(bus.commands[-1].values()), {2048})

    def test_temperature_disagreement_blocks_motion(self):
        for value in (46, 52):
            bus = SimulatedBus(self.setup)
            bus.read = lambda *args, **kwargs: value
            with self.assertRaisesRegex(RuntimeError, "gripper"):
                self.play(bus, [])
            self.assertFalse(bus.commands)

    def test_center_dash_is_bounded_and_lifts_before_any_return(self):
        obs = dict(joint_order_deg=list(JOINT_NAMES), raised_goal_deg=[-10.59, 24.35, 38.59, -51.78, 87.34],
                   raised_measured_deg=[-11.21, 26.37, 39.3, -51.16, 87.52],
                   observed_slightly_clear_deg=[-11.21, 30.42, 39.3, -51.16, 87.52],
                   observed_touching_deg=[-11.21, 32.88, 39.21, -51.25, 87.52])
        down, dash, lift = plan_dash(obs)
        path = np.vstack([down, dash, lift])
        self.assertLessEqual(np.abs(np.diff(path, axis=0)).max(), smooth_air.TICK + 1e-8)
        self.assertEqual(np.ptp(path[:, 2:], axis=0).max(), 0)
        self.assertEqual(np.ptp(lift[:, 0]), 0)
        self.assertEqual(np.ptp(dash[:, 1]), 0)
        self.assertEqual(lift[-1, 1], down[0, 1])
        obs["observed_touching_deg"][1] = 30.6
        with self.assertRaisesRegex(ValueError, "margin"):
            plan_dash(obs)
