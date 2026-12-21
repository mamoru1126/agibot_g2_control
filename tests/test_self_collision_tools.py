"""Tests of sim/isaac/self_collision_tools.py (no Isaac Sim needed): python3 -m unittest discover -s tests"""

import importlib.util
import json
import math
import os
from pathlib import Path
import tempfile
import unittest

REPO = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("tools", REPO / "sim/isaac/self_collision_tools.py")
tools = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tools)

ROOT = "/World/G2"
LEFT, RIGHT = "idx31_gripper_l_inner_joint1", "idx71_gripper_r_inner_joint1"
INITIAL = dict(zip(tools.ARM, [1.10173, -1.35, -1.570796, -1.570796, 0.0, 0.12, 0.0]), **{LEFT: -0.785, RIGHT: 0.0})


def link(name):
    return f"{ROOT}/g2/{name}"


class FilterFileTest(unittest.TestCase):
    def test_committed_filter_file_loads(self):
        pairs = tools.load_filtered_pairs(REPO / "sim/isaac/physx_filtered_pairs.yaml")
        self.assertEqual(len(pairs), 23)
        names = {tuple(p["links"]) for p in pairs}
        self.assertIn(("gripper_l_base_link", "gripper_l_inner_link2"), names)  # removed loop joint
        self.assertIn(("arm_l_link7", "gripper_l_camera_link"), names)          # rigid mount
        # The torso and the left forearm must stay in contact (not filtered).
        self.assertNotIn(("arm_l_link5", "body_link5"), names)
        self.assertNotIn(("arm_l_link2", "body_link5"), names)
        for p in pairs:
            self.assertEqual(p["links"], sorted(p["links"]))
            self.assertIn(p["category"], {"rigid", "loop", "linkage", "always", "static"})
            self.assertTrue(p["reason"] and p["evidence"])

    def test_rejects_bad_entries(self):
        cases = {
            "filtered_pairs: []\n": "missing or empty",
            "filtered_pairs:\n  - {links: [a, a], category: rigid, reason: r}\n": "two different",
            "filtered_pairs:\n  - {links: [a, b], category: rigid}\n": "reason is missing",
            "filtered_pairs:\n  - {links: [a, b], category: rigid, reason: r}\n"
            "  - {links: [b, a], category: rigid, reason: r}\n": "listed twice",
        }
        for text, message in cases.items():
            with self.subTest(message=message), tempfile.TemporaryDirectory() as d:
                path = os.path.join(d, "pairs.yaml")
                Path(path).write_text(text, encoding="utf-8")
                with self.assertRaisesRegex(ValueError, message):
                    tools.load_filtered_pairs(path)


class ContactLogTest(unittest.TestCase):
    def test_self_and_environment_pairs(self):
        log = tools.ContactLog(ROOT)
        # Speculative points (still apart, no impulse) are reported but do not touch.
        self.assertIsNone(log.add(0.1, link("body_link5"), link("arm_l_link5"), [(0.004, 0.0)]))
        rec = log.add(0.2, link("arm_l_link5"), link("body_link5"), [(0.001, 0.0), (-0.002, 0.03)])
        self.assertIsNotNone(rec)
        self.assertEqual((rec["kind"], rec["a"], rec["b"]), ("self", "arm_l_link5", "body_link5"))
        self.assertAlmostEqual(rec["first_touch"], 0.2)
        self.assertAlmostEqual(rec["min_separation"], -0.002)
        self.assertIsNone(log.add(0.3, link("arm_l_link5"), link("body_link5"), [(-0.001, 0.01)]))  # not new
        env = log.add(0.4, "/World/Bun", link("gripper_l_inner_link4"), [(0.0, 0.2)])
        self.assertEqual((env["kind"], env["a"], env["b"]), ("environment", "gripper_l_inner_link4", "/World/Bun"))
        self.assertIsNone(log.add(0.5, "/World/Bun", "/World/Table", [(-0.01, 1.0)]))  # no robot body
        self.assertEqual([(r["a"], r["b"]) for r in log.touching("self")], [("arm_l_link5", "body_link5")])
        json.dumps(log.summary(), allow_nan=False)
        self.assertIn("penetration 2.0 mm", tools.ContactLog.describe(rec))

    def test_non_finite_contact_data_counts_as_penetration(self):
        log = tools.ContactLog(ROOT)
        rec = log.add(0.0, link("a"), link("b"), [(float("nan"), 0.0)])
        self.assertIsNotNone(rec)
        self.assertEqual(rec["min_separation"], -math.inf)
        json.dumps(log.summary(), allow_nan=False)


class StageTest(unittest.TestCase):
    def setUp(self):
        self.checks = tools.load_checks(REPO / "sim/isaac/self_collision_checks.yaml")
        self.stages = tools.build_stages(self.checks, INITIAL, LEFT, RIGHT, -0.785, 0.0)

    def test_stage_targets(self):
        self.assertEqual([s.name for s in self.stages], ["static", "grippers", "arm", "probe"])
        for stage in self.stages:
            with self.subTest(stage=stage.name):
                start, end = stage.targets(0.0), stage.targets(stage.duration + 1.0)
                for name, value in INITIAL.items():  # every stage starts and ends at the initial pose
                    self.assertAlmostEqual(start[name], value)
                    self.assertAlmostEqual(end[name], value)
                # joint speed of the targets stays below the configured limits
                dt = 0.001
                peak = 0.0
                t = 0.0
                while t < stage.duration:
                    a, b = stage.targets(t), stage.targets(t + dt)
                    peak = max(peak, max(abs(b[n] - a[n]) / dt for n in tools.ARM))
                    t += dt
                self.assertLessEqual(peak, self.checks["move_speed"] * 1.01)
        probe = self.stages[3]
        middle = probe.targets(probe.keyframes[1][0])
        for name, value in zip(tools.ARM, self.checks["poses"]["probe"]):
            self.assertAlmostEqual(middle[name], value)
        grippers = self.stages[1]
        closed = grippers.targets(grippers.keyframes[3][0])
        self.assertAlmostEqual(closed[LEFT], 0.0)
        self.assertAlmostEqual(closed[RIGHT], 0.0)
        opened = grippers.targets(grippers.keyframes[1][0])
        self.assertAlmostEqual(opened[RIGHT], -0.785)

    def run_stage(self, stage, contacts=(), error=0.001, speed=0.1, position=None):
        monitor = tools.StageMonitor(stage, self.checks, ROOT)
        names = list(INITIAL)
        for k in range(5):
            t = k * 0.001
            for (t_contact, a, b, points) in contacts:
                if abs(t_contact - t) < 1e-9:
                    monitor.on_contact(t, link(a), link(b), points)
            targets = stage.targets(t)
            positions = [targets[n] + error if position is None else position for n in names]
            monitor.record(t, names, positions, [speed] * len(names), targets, [1.0] * len(names))
        return monitor.result()

    def test_verdicts(self):
        static, _, _, probe = self.stages
        self.assertTrue(self.run_stage(static)["ok"])
        bad = self.run_stage(static, contacts=[(0.002, "arm_l_link5", "body_link5", [(-0.001, 0.02)])])
        self.assertFalse(bad["ok"])
        self.assertIn("想定外の自己接触", bad["failures"][0])
        # The probe needs a contact between the forearm and the waist / torso.
        self.assertFalse(self.run_stage(probe)["ok"])
        good = self.run_stage(probe, contacts=[(0.001, "body_link4", "arm_l_link5", [(-0.003, 0.5)]),
                                               (0.002, "arm_l_link2", "body_link5", [(-0.0005, 0.01)])])
        self.assertTrue(good["ok"], good["failures"])
        self.assertEqual(len(good["notes"]), 1)
        json.dumps(good, allow_nan=False)
        # Tracking error at the end of the stage.
        self.assertFalse(self.run_stage(static, error=0.05)["ok"])
        # The checks build no table or toaster: a touching environment contact fails the stage, a
        # speculative one (still apart, no impulse, like the wheels above the ground) does not.
        monitor = tools.StageMonitor(static, self.checks, ROOT)
        names = list(INITIAL)
        monitor.on_contact(0.0, link("chassis_lwheel_front_link2"), "/World/Ground/collisionPlane", [(0.02, 0.0)])
        monitor.record(0.0, names, [INITIAL[n] for n in names], [0.0] * len(names), INITIAL)
        self.assertTrue(monitor.result()["ok"])
        monitor.on_contact(0.001, link("gripper_l_outer_link4"), "/World/Toaster/Top", [(-6e-06, 1.53)])
        result = monitor.result()
        self.assertFalse(result["ok"])
        self.assertIn("想定外の環境接触: gripper_l_outer_link4 - /World/Toaster/Top", result["failures"][0])

    def test_stops(self):
        static = self.stages[0]
        deep = self.run_stage(static, contacts=[(0.001, "arm_l_link5", "body_link5", [(-0.05, 3.0)])])
        self.assertIn("貫通", deep["stopped"])
        fast = self.run_stage(static, speed=50.0)
        self.assertIn("速度", fast["stopped"])
        nan = self.run_stage(static, position=float("nan"))
        self.assertIn("非有限", nan["stopped"])
        self.assertFalse(nan["ok"])
        json.dumps(nan, allow_nan=False)

    def test_rejects_bad_check_settings(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "checks.yaml")
            text = Path(REPO / "sim/isaac/self_collision_checks.yaml").read_text(encoding="utf-8")
            Path(path).write_text(text.replace("probe: [", "probe: [9, "), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "poses.probe"):
                tools.load_checks(path)


if __name__ == "__main__":
    unittest.main()
