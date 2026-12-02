import unittest

import numpy as np

from obser.tof_only.contours import connect_corners, link_segments, repeated_cells


class ContourTests(unittest.TestCase):
    def test_repeated_cells_require_separate_frames(self):
        points = np.array([[.01, .01], [.02, .01], [.02, .01], [.21, .01], [.22, .01]])
        result = repeated_cells(points, np.array([0, 0, 0, 1, 2]), .05)
        np.testing.assert_allclose(result, [[.215, .01]])

    def test_bridges_a_small_sampling_gap_but_preserves_an_observed_opening(self):
        x = np.r_[np.arange(0., .42, .02), np.arange(.54, 1.01, .02)]
        points = np.column_stack((x, np.zeros_like(x)))
        origins = np.array([[.45, -.7, .25], [.48, -.8, .23], [.51, -.8, .21]])
        hits = origins.copy()
        hits[:, 1] = .6
        joined = link_segments(points, origins[:0], hits[:0], np.array([], dtype=int))
        self.assertEqual(len(joined), 1)
        separated = link_segments(points, origins, hits, np.arange(3))
        self.assertEqual(len(separated), 2)
        self.assertLessEqual(max(separated[0][:, 0]), .41)
        self.assertGreaterEqual(min(separated[1][:, 0]), .53)

    def test_large_unobserved_gap_remains_open(self):
        x = np.r_[np.arange(0., .42, .02), np.arange(.92, 1.51, .02)]
        points = np.column_stack((x, np.zeros_like(x)))
        self.assertEqual(len(link_segments(points, np.empty((0, 3)), np.empty((0, 3)),
                                           np.empty(0, dtype=int))), 2)

    def test_near_perpendicular_ends_meet_without_extending_distant_ends(self):
        segments = np.array([[[0., 0.], [0., .95]], [[.06, 1.], [1., 1.]], [[.6, 1.2], [.6, 1.8]]])
        empty = np.empty((0, 3))
        result = connect_corners(segments, empty, empty, np.empty(0, dtype=int), .09, (.1, .65))
        np.testing.assert_allclose(result[0, 1], [0., 1.])
        np.testing.assert_allclose(result[1, 0], [0., 1.])
        np.testing.assert_equal(result[2], segments[2])
