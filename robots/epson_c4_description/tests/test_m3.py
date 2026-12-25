"""Run in the description directory with python -m unittest discover -s tests -v."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from c4_sim import HERE, C4Sim
from m3 import replay, samples


class Motion(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.r = C4Sim()

    def setUp(self):
        self.r.reset()

    def test_replay(self):
        r = self.r
        for goal in samples(HERE / "rcplus_template.csv"):
            r.move_joints(goal)
            s = r.run()
            self.assertEqual(s["status"], "done", s)
            np.testing.assert_allclose(s["joints_deg"], goal, atol=0.001)
            self.assertLessEqual(s["peak_speed"], 40.01)
            self.assertLessEqual(s["peak_accel"], 100.01)
            self.assertFalse(s["contacts"])
            json.dumps(s, allow_nan=False)

    def test_pose(self):
        for goal in [
            [0, 415, 255, 90, 0, 180],
            [-80, 435, 265, 90, 0, 180],
            [100, 450, 200, 90, 0, 180],
            self.r.fk([20, -25, 15, 30, -40, 50]),
        ]:
            self.r.move_pose(goal)
            s = self.r.run()
            self.assertEqual(s["status"], "done", s)
            actual = s["tool0_mm_deg"]
            self.assertLess(np.linalg.norm(np.subtract(actual[:3], goal[:3])), 0.02)
            a, b = Rotation.from_euler("ZYX", [actual[3:], goal[3:]], degrees=True)
            self.assertLess(np.degrees((a.inv() * b).magnitude()), 0.01)

    def test_invalid(self):
        before = self.r.state()
        for q in [
            [0] * 5,
            [float("nan")] * 6,
            [171, 0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0, -361],
        ]:
            with self.assertRaises(ValueError):
                self.r.move_joints(q)
        with self.assertRaises(ValueError):
            self.r.move_pose([0, 1000, 100, 0, 0, 0])
        for kw in [{"speed": 0}, {"accel": -5}, {"speed": 150}, {"accel": 600}]:
            with self.assertRaises(ValueError):
                self.r.move_joints([1] * 6, **kw)
        self.assertEqual(before, self.r.state())

    def test_near_base_pose_from_zero(self):
        for x in (200, -200):
            with self.subTest(x=x):
                self.r.reset()
                goal = [x, 45, 255, 90, 0, 180]
                self.r.move_pose(goal)
                state = self.r.run()
                self.assertEqual(state["status"], "done", state)
                self.assertFalse(state["contacts"])
                actual = state["tool0_mm_deg"]
                np.testing.assert_allclose(actual[:3], goal[:3], atol=0.01)
                target, reached = Rotation.from_euler(
                    "ZYX", [goal[3:], actual[3:]], degrees=True
                )
                self.assertLess((target.inv() * reached).magnitude(), 1e-4)

    def test_contact(self):
        r = self.r
        q = [0, -120, 0, 0, 0, 0]
        self.assertIn(("link_4", "table"), r.collisions(q))
        with self.assertRaisesRegex(ValueError, "Predicted contact"):
            r.move_joints(q)
        if not r.lite:
            self.assertIn(("link_2", "link_4"), r.collisions([0, 0, -51, 0, 0, 0]))
        # Inject an unexpected contact into simulated state after preflight.
        r.move_joints([1] * 6)
        r.data.qpos[:] = np.radians(q)
        r.step()
        self.assertEqual(r.status, "fault")
        self.assertIn("Contact", r.reason)
        with self.assertRaises(RuntimeError):
            r.move_joints([0] * 6)

    def test_stop(self):
        r = self.r
        r.move_joints([10] * 6)
        with self.assertRaises(RuntimeError):
            r.move_joints([0] * 6)
        for _ in range(50):
            r.step()
        self.assertGreater(r.data.time, 0)
        self.assertNotEqual(r.state()["joints_deg"], r.state()["reference_deg"])
        r.stop()
        s = r.state()
        self.assertEqual(s["status"], "stopped")
        r.step()
        self.assertEqual(s, r.state())
        r.reset()
        np.testing.assert_allclose(
            r.state()["tool0_mm_deg"][:3], [0, 415, 570], atol=1e-8
        )

    def test_profile(self):
        r = self.r
        r.move_joints([10, -20, 5, 20, -30, 10], speed=23, accel=55)
        refs = [r.state()["reference_deg"]]
        r.run(lambda s: refs.append(s["reference_deg"]))
        v = np.diff(refs, axis=0) / r.dt
        self.assertLessEqual(np.abs(v).max(), 23)
        self.assertLessEqual(np.abs(np.diff(v, axis=0) / r.dt).max(), 55)
        self.assertEqual(r.status, "done")

    def test_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "trace.csv"
            replay(self.r, [[5] * 6], target)
            with target.open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(rows[-1]["status"], "done")
            self.assertEqual(rows[0]["status"], "moving")
            self.assertGreater(len(rows), 100)


if __name__ == "__main__":
    unittest.main()
