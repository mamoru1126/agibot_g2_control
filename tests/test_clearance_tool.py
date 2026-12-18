import importlib.util
import math
from pathlib import Path
import unittest


spec = importlib.util.spec_from_file_location(
    "clearance", Path(__file__).resolve().parents[1] / "scripts/check_torso_forearm_clearance.py")
clearance = importlib.util.module_from_spec(spec)
spec.loader.exec_module(clearance)


class ClearanceToolTest(unittest.TestCase):
    def test_rotated_box_axes_use_rotation_columns(self):
        rotation = clearance.rpy_matrix(0.0, 0.0, math.pi / 6.0)
        offset = clearance.mat_vec(rotation, (0.0, 0.4, 0.0))
        half = (1.0, 0.1, 0.1)
        gap = clearance.box_separation((rotation, (0.0, 0.0, 0.0)), half, (rotation, offset), half)
        self.assertAlmostEqual(gap, 0.2)

    def test_triangle_distance_handles_face_edge_and_vertex(self):
        triangle = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        for point, expected in (((0.2, 0.2, 0.3), 0.3), ((0.5, -0.2, 0.0), 0.2),
                                ((-0.3, -0.4, 0.0), 0.5)):
            with self.subTest(point=point):
                self.assertAlmostEqual(clearance.point_triangle_distance(point, *triangle), expected)

    def test_containment_is_not_mistaken_for_surface_separation(self):
        vertices = ((0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
        triangles = [tuple(vertices[i] for i in face)
                     for face in ((0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3))]
        self.assertTrue(clearance.point_inside_mesh((0.1, 0.1, 0.1), triangles))
        self.assertFalse(clearance.point_inside_mesh((1.1, 0.1, 0.1), triangles))


if __name__ == "__main__":
    unittest.main()
