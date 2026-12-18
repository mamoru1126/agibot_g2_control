"""Tests of scripts/analyze_physx_self_collision.py (needs numpy, scipy, PyYAML)."""

import importlib.util
import math
import os
from pathlib import Path
import tempfile
import unittest

try:
    import numpy as np
    import scipy  # noqa: F401
    HAVE_DEPS = True
except ImportError:  # pragma: no cover
    HAVE_DEPS = False

REPO = Path(__file__).resolve().parents[1]

if HAVE_DEPS:
    spec = importlib.util.spec_from_file_location("analysis", REPO / "scripts/analyze_physx_self_collision.py")
    analysis = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(analysis)

# base -> torso (fixed); base -> arm (idx21_arm_l_joint1) -> cam (fixed), arm -> grip (fixed)
# grip -> f1 (master idx31_gripper_l_inner_joint1) -> f2 (mimic); grip -> g1 (mimic, other jaw)
# loop joint grip - f2
TOY_URDF = """<robot name="toy">
  <link name="base"/>
  <link name="torso"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision></link>
  <link name="arm"><collision><origin xyz="0.3 0 0"/><geometry><sphere radius="0.05"/></geometry></collision></link>
  <link name="cam"><collision><origin xyz="0.4 0 0"/><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <link name="grip"><collision><origin xyz="0.45 0 0"/><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <link name="f1"/><link name="f2"/><link name="g1"/>
  <joint name="j_torso" type="fixed"><parent link="base"/><child link="torso"/></joint>
  <joint name="idx21_arm_l_joint1" type="revolute"><parent link="base"/><child link="arm"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="j_cam" type="fixed"><parent link="arm"/><child link="cam"/></joint>
  <joint name="j_grip" type="fixed"><parent link="arm"/><child link="grip"/></joint>
  <joint name="idx31_gripper_l_inner_joint1" type="revolute"><parent link="grip"/><child link="f1"/>
    <axis xyz="0 0 1"/><limit lower="-0.5" upper="0" effort="1" velocity="1"/></joint>
  <joint name="j_f2" type="revolute"><parent link="f1"/><child link="f2"/><axis xyz="0 0 1"/>
    <limit lower="-2" upper="2" effort="1" velocity="1"/><mimic joint="idx31_gripper_l_inner_joint1" multiplier="0.5"/></joint>
  <joint name="j_g1" type="revolute"><parent link="grip"/><child link="g1"/><axis xyz="0 0 1"/>
    <limit lower="0" upper="0.5" effort="1" velocity="1"/><mimic joint="idx31_gripper_l_inner_joint1" multiplier="-1"/></joint>
  <loop_joint name="loop_f2" type="spherical"><link1 link="grip"/><link2 link="f2"/></loop_joint>
</robot>
"""


@unittest.skipUnless(HAVE_DEPS, "numpy / scipy not installed")
class GeometryTest(unittest.TestCase):
    def cube(self, center, size=1.0, yaw=0.0):
        t = np.eye(4)
        t[:3, :3] = analysis.rpy_matrix(0.0, 0.0, yaw)
        t[:3, 3] = center
        return analysis.Convex.box([size] * 3).transformed(t)

    def test_convex_pairs(self):
        a = self.cube([0.0, 0.0, 0.0])
        overlap, depth = analysis.convex_convex(a, self.cube([0.9, 0.0, 0.0]))
        self.assertTrue(overlap)
        self.assertAlmostEqual(depth, -0.1)
        overlap, gap = analysis.convex_convex(a, self.cube([1.2, 0.0, 0.0]))
        self.assertFalse(overlap)
        self.assertAlmostEqual(gap, 0.2)
        # Two thin bars crossing like a plus sign: no vertex of one is inside the other.
        bar_x = analysis.Convex(np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-0.1, 0.1) for sz in (-0.1, 0.1)]))
        bar_y = analysis.Convex(np.array([[sx, sy, sz] for sx in (-0.1, 0.1) for sy in (-1, 1) for sz in (-0.05, 0.05)]))
        self.assertTrue(analysis.convex_convex(bar_x, bar_y)[0])

    def test_sphere_convex_is_exact_near_corners(self):
        a = self.cube([0.0, 0.0, 0.0])
        corner = np.array([0.6, 0.6, 0.6])
        self.assertAlmostEqual(analysis.sphere_convex(corner, 0.1, a), math.sqrt(3) * 0.1 - 0.1)
        self.assertAlmostEqual(analysis.sphere_convex(np.zeros(3), 0.1, a), -0.6)


@unittest.skipUnless(HAVE_DEPS, "numpy / scipy not installed")
class RobotTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        path = os.path.join(self.dir.name, "toy.urdf")
        Path(path).write_text(TOY_URDF, encoding="utf-8")
        self.robot = analysis.Robot(path)

    def tearDown(self):
        self.dir.cleanup()

    def test_relations(self):
        r = self.robot
        self.assertEqual(r.root, "base")
        self.assertTrue(r.adjacent("arm", "cam"))
        self.assertFalse(r.adjacent("cam", "grip"))
        self.assertTrue(r.rigidly_connected("cam", "grip"))       # siblings on fixed joints
        self.assertFalse(r.rigidly_connected("torso", "arm"))
        self.assertEqual(r.path("torso", "arm"), ["j_torso", "idx21_arm_l_joint1"])
        self.assertEqual(r.loops, [("loop_f2", "grip", "f2")])
        self.assertTrue(r.same_jaw("f1", "f2"))
        self.assertTrue(r.same_jaw("grip", "f2"))
        self.assertFalse(r.same_jaw("f2", "g1"))                    # the two jaws
        self.assertFalse(r.same_jaw("cam", "f1"))                   # outside the mechanism
        self.assertEqual(r.followers("idx31_gripper_l_inner_joint1"), {"j_f2", "j_g1"})

    def test_overlap_follows_the_joint(self):
        r = self.robot
        shapes = r.place(r.fk({}))
        self.assertTrue(analysis.evaluate_pair(shapes["cam"], shapes["grip"])[0])     # 0.05 apart, 0.1 boxes
        self.assertFalse(analysis.evaluate_pair(shapes["torso"], shapes["arm"])[0])   # 0.15 clearance
        overlap, clearance = analysis.evaluate_pair(shapes["torso"], shapes["arm"])
        self.assertAlmostEqual(clearance, 0.15)
        moved = r.place(r.fk({"idx21_arm_l_joint1": math.pi / 2}))
        self.assertAlmostEqual(moved["arm"][0][0][0][1], 0.3)                         # sphere now on +y


if __name__ == "__main__":
    unittest.main()
