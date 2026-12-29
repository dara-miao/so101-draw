import contextlib
import io
import json
import tempfile
import unittest
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import numpy as np

import draw


def _reachable(name):
    draw.Job(name).check()  # exits if any point is out of reach
    return True


class DrawTest(unittest.TestCase):
    def test_same_command_gives_same_path(self):
        for name in draw.DRAWINGS:
            a, b = draw.Job(name), draw.Job(name)
            self.assertEqual(a.key, b.key)
            self.assertNotEqual(a.key, draw.Job(name, left=5).key)

    def test_every_drawing_is_reachable(self):
        with ProcessPoolExecutor(max_workers=4) as pool:  # biggest drawings are slow to check
            self.assertEqual(list(pool.map(_reachable, draw.DRAWINGS)), [True] * len(draw.DRAWINGS))

    def test_simulation_repeats_and_lands_on_the_drawing(self):
        for left in (0, -10):
            job = draw.Job("text", "L", left, 10)
            with patch.object(draw, "ProcessPoolExecutor", _Here):
                (_, a), (_, b) = draw.simulate(job), draw.simulate(job)
            np.testing.assert_array_equal(a[0], b[0])
            want = draw.pen.dense(job.strokes[0]) * draw.DEFAULT_PAGE_MM
            gap = np.linalg.norm(a[0][:, None] - want[None], axis=2).min(1)
            self.assertLess(gap.mean(), 3)

    def test_draw_refuses_heights_from_another_place(self):
        with tempfile.TemporaryDirectory() as d:
            job = draw.Job("tower"); job.out = Path(d)
            with self.assertRaises(SystemExit):
                draw.saved_heights(job)
            (job.out / "heights.json").write_text(json.dumps(dict(key=draw.Job("tower", left=5).key)))
            with self.assertRaises(SystemExit):
                draw.saved_heights(job)

    def test_saying_no_never_opens_the_arm(self):
        with patch("builtins.input", return_value="no"), patch("so101_draw.arm._open_follower") as bus:
            for cmd in ("measure", "hold", "rest"):
                with self.assertRaises(SystemExit), contextlib.redirect_stdout(io.StringIO()):
                    draw.main([cmd])
            bus.assert_not_called()

    def test_size_place_and_steady_change_the_key(self):
        a = draw.Job("canton")
        t = draw.Job("canton", tilt=5)
        self.assertNotEqual(a.key, t.key)
        self.assertAlmostEqual(a.mm, t.mm, places=3)
        i = max(range(len(a.strokes)), key=lambda k: np.ptp(a.strokes[k][:, 0]))
        left, right = np.argmin(a.strokes[i][:, 0]), np.argmax(a.strokes[i][:, 0])
        drop = lambda j: j.strokes[i][right, 1] - j.strokes[i][left, 1]
        self.assertGreater(drop(t), drop(a))  # the right end goes down the page
        self.assertNotEqual(a.key, draw.Job("canton", size=1.2).key)
        self.assertNotEqual(a.key, draw.Job("canton", steady=True).key)  # stiffer joints sag less

    def test_first_contact_and_height_map(self):
        cmd = np.arange(60, 12, -0.5)  # sags a little more on the way down, touches at 20, then gives way by half
        rows = [dict(cmd=float(c), z=float(c - 2 - (60 - c) * 0.03 + max(0, 20 - c) * 0.6)) for c in cmd]
        self.assertAlmostEqual(draw.first_contact(rows), 20, delta=0.6)
        at = [(u, v) for v in (0.1, 0.5, 0.9) for u in (0.1, 0.5, 0.9)]; h = [10, 10.5, 14.5, 21, 20.5, 20, 24, 25.5, 24.5]
        surface = draw.height_map(at, h)
        self.assertTrue(np.allclose(surface(at), h, atol=2.6))
        self.assertTrue(np.allclose(draw.height_map(at, [5 + 3 * u - 2 * v for u, v in at])([(0.0, 1.0)]), 3, atol=0.05))

    def test_drawing_page_follows_the_height_map(self):
        job = draw.Job("text", "L"); plain = job.page(np.zeros(5)); job.paper = {"any": 1}
        at = [(u, v) for v in (0.1, 0.5, 0.9) for u in (0.1, 0.5, 0.9)]; h = [10, 10.5, 14.5, 21, 20.5, 20, 24, 25.5, 24.5]
        with patch.object(draw.Job, "page", lambda self, coef: plain.__class__(np.zeros(5))):
            page = draw.drawing_page(job, dict(at=at, contact=h))
        uv = np.array([(0.5, 0.5), (0.9, 0.9)])
        from so101_draw.kinematics import tip_positions
        up = tip_positions(page.pose(uv, -3.0)[0])[:, 2] - tip_positions(plain.__class__(np.zeros(5)).pose(uv, 0)[0])[:, 2]
        self.assertTrue(np.allclose(up, draw.height_map(at, h)(uv) - 3, atol=0.3), up)

    def test_unbend_cancels_the_measured_miss(self):
        paper = dict(mid=[70, 55], window=[[16, 197], [288, 197], [284, 12], [25, 17]], bend=[[1, .8], [1, .5], [-5, -6], [-3, 0]])
        uv = np.random.default_rng(0).random((50, 2)); shift, size = np.array([3.0, -2.0]), 1.6
        aim = draw.unbend(uv, paper, shift, size)
        to_mm = lambda q: (q * draw.DEFAULT_PAGE_MM - paper["mid"] - shift / size) * size * [1, -1] + draw.window_middle(paper)
        lands = to_mm(aim) + draw.bend_terms(to_mm(aim)) @ np.array(paper["bend"])
        self.assertTrue(np.allclose(lands, to_mm(uv), atol=0.01))

    def test_probe_feels_a_pen_that_gives_way_slowly(self):
        from control import probe_page
        for rate, late in ((1.0, 6), (0.25, 16)):  # hard contact, then a skidding pen; mm of push allowed
            heights = np.arange(75, -15.1, -0.5); path = np.c_[heights, np.zeros((len(heights), 4))]; now = [75.0]
            def read(bus):
                h = now[0]; return np.array([h - 2 - (75 - h) * 0.03 + max(0, 20 - h) * rate, 0, 0, 0, 0])
            with patch.object(probe_page, "send", lambda b, q: now.__setitem__(0, float(q[0]))), \
                 patch.object(probe_page, "read_joints", read), patch.object(probe_page.time, "sleep", lambda s: None), \
                 patch.object(probe_page, "guard", lambda *a: dict.fromkeys(probe_page.JOINT_NAMES, 0)), \
                 patch.object(probe_page, "tip_positions", lambda q: np.array([0, 0, q[0]])):
                touch, _ = probe_page.probe(None, path, heights, 0.0)
            self.assertIsNotNone(touch); self.assertTrue(20 - late < touch["cmd"] < 20, touch["cmd"])

    def test_measured_paper_is_level_and_true_to_size(self):
        import tempfile
        from so101_draw.kinematics import tip_positions
        fit = dict(tip=[27.4, 0.8, -98.8], corner=[196.2, 200.7], angle=14.3, z0=11.3, pose=[0, 32.4, 35.5, -48.9, 84.4],
                   window=[[16, 197], [288, 197], [284, 12], [25, 17]])
        old = draw.PAPER
        with tempfile.TemporaryDirectory() as d:
            draw.PAPER = Path(d) / "p.json"; draw.PAPER.write_text(json.dumps(fit))
            try:
                job = draw.Job("pearl-river-wide", steady=True, paper=True)
                page = job.page(np.zeros(5)); uv = np.vstack([s[::40] for s in job.strokes]); tip = tip_positions(page.pose(uv, 0)[0])
                self.assertLess(np.ptp(tip[:, 2]), 0.5)
                a = np.radians(14.3); xy = (tip[:, :2] - fit["corner"]) @ np.array([[np.sin(a), np.cos(a)], [-np.cos(a), np.sin(a)]])
                flat = uv * draw.DEFAULT_PAGE_MM * job.size
                self.assertTrue(np.allclose(np.ptp(xy, 0), np.ptp(flat, 0), atol=0.5))
                self.assertTrue(xy[:, 0].min() > 25 and xy[:, 0].max() < 284 and xy[:, 1].min() > 17 and xy[:, 1].max() < 196)
                draw.Job("canton").page(np.zeros(5))  # the taught page still loads afterwards
            finally:
                draw.PAPER = old; draw.taught_tip()

    def test_steady_always_restores_the_joints(self):
        class Bus:
            old = dict(shoulder_pan=16, shoulder_lift=28, elbow_flex=24, wrist_flex=16, wrist_roll=16, gripper=16)
            def __init__(self): self.gain = dict(self.old)
            def __enter__(self): return self
            def __exit__(self, *_): pass
            def sync_read(self, *_, **__): return dict(self.gain)
            def write(self, _name, joint, value, **_): self.gain[joint] = value
        bus = Bus()
        def stop(*_): self.assertEqual(bus.gain["elbow_flex"], 48); raise KeyboardInterrupt
        with patch("so101_draw.arm._open_follower", return_value=bus), patch.object(draw, "ready"), \
                patch.object(draw, "draw", stop), patch.object(draw, "saved_heights", return_value={"time": 0}), \
                contextlib.redirect_stdout(io.StringIO()), self.assertRaises(KeyboardInterrupt):
            draw.main(["draw", "canton", "--steady", "--yes"])
        self.assertEqual(bus.gain, bus.old)

    def test_measure_rejects_a_pen_that_starts_on_the_paper(self):
        job = draw.Job("text", "L")
        with tempfile.TemporaryDirectory() as d:
            job.out = Path(d)
            early = lambda bus, path, heights, base: (dict(cmd=float(heights[draw.SETTLE])), [])
            with patch.object(draw, "ready", return_value=np.zeros(5)), patch("control.probe_page.move"), \
                    patch("control.probe_page.probe", early), patch("time.sleep"), self.assertRaises(SystemExit):
                draw.measure(job, None)
            self.assertFalse((job.out / "heights.json").exists())

    def test_front_shapes_hide_what_is_behind(self):
        from drawings import pearl_river
        p = pearl_river.Picture()
        box = np.array([(40, 40), (60, 40), (60, 60), (40, 60)], float)
        p.add("front", [], [box])
        p.add("back", [np.array([(20, 50), (80, 50)], float)])
        self.assertEqual(len(p.strokes), 2)
        for _, s in p.strokes:
            self.assertFalse(((s[:, 0] > 40) & (s[:, 0] < 60)).any())

    def test_pick_strokes(self):
        self.assertEqual(draw.pick(5), [0, 1, 2, 3, 4])
        self.assertEqual(draw.pick(5, 3, 9), [3, 4])
        self.assertEqual(draw.pick(5, only="2,5"), [1, 4])
        for bad in (dict(start=5), dict(only="0"), dict(only="6"), dict(only="x"), dict(count=0)):
            with self.assertRaises(SystemExit):
                draw.pick(5, **bad)

    def test_hot_or_unpowered_arm_is_refused(self):
        class Bus:
            def __init__(self, temp, torque): self.v = dict(Present_Temperature=temp, Torque_Enable=torque)
            def sync_read(self, name, **_): return {"shoulder_lift": self.v[name]}
        for bus in (Bus(48, 1), Bus(30, 0)):
            with self.assertRaises(SystemExit):
                draw.ready(bus)


class _Here:
    def __init__(self, **_): pass
    def __enter__(self): return self
    def __exit__(self, *_): pass
    map = staticmethod(map)


if __name__ == "__main__":
    unittest.main()
