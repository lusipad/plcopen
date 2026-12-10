import math
import unittest
from unittest.mock import Mock

from tools.st_workbench.trajectory import TrajectoryView, plot_indices, projector


class ProjectionTests(unittest.TestCase):
    def test_xy_uses_the_same_length_scale_and_ignores_height(self):
        project = projector([(0, 0), (0, 8), (0, 30)], 500, 260, None)
        origin = project(0, 0, 0)
        self.assertEqual(origin, project(0, 0, 30))
        self.assertAlmostEqual(math.dist(origin, project(1, 0, 0)),
                               math.dist(origin, project(0, 1, 0)))
        self.assertLess(project(0, 1, 0)[1], origin[1])

    def test_vertical_motion_and_point_are_visible_in_xyz(self):
        for bounds in ([(0, 0)] * 3, [(0, 0), (0, 0), (-7, 2)]):
            project = projector(bounds, 400, 240, (0.6, 0.4))
            for z in bounds[2]:
                u, v = project(0, 0, z)
                self.assertTrue(0 < u < 400 and 0 < v < 240)
            self.assertNotEqual(project(0, 0, 0), project(0, 0, 1))

    def test_long_trace_keeps_a_single_scan_excursion_and_endpoints(self):
        rows = [[i, 0, 0, 0] for i in range(10000)]
        rows[6147][3] = 9
        indices = plot_indices(rows)
        self.assertEqual(indices, sorted(set(indices)))
        self.assertEqual((indices[0], indices[-1]), (0, 9999))
        self.assertIn(6147, indices)
        self.assertLessEqual(len(indices), 1200)

    def test_recompile_resets_cursor_even_when_slider_is_disabled(self):
        view = Mock(count=3, index=2)
        TrajectoryView.set_samples(view, [])
        TrajectoryView.set_samples(view, [[0, 0, 0, 0]])
        self.assertEqual(view.index, 0)
        self.assertEqual(view.rows[view.index][0], 0)


if __name__ == "__main__":
    unittest.main()
