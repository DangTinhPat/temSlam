import unittest

import numpy as np

from replay import align, optimize, relative, transform, valid_loop


class ScanMatchTests(unittest.TestCase):
    def test_two_rows_average_only_agreeing_columns_after_height_filter(self):
        from replay import combine_scan_rows

        points = np.array([[[1.00, .02, .27], [1.5, .10, .27], [1., .2, .02], [1., .3, .02]],
                           [[1.03, .00, .19], [.6, .06, .19], [.8, .2, .20], [1., .3, .60]]])
        picked, counts = combine_scan_rows(points, np.ones((2, 4), dtype=bool), np.zeros(3))
        np.testing.assert_allclose(picked, [[1.015, .01, .23], [.6, .06, .19], [.8, .2, .20]])
        self.assertEqual(counts, (1, 1, 1))

    def test_occupancy_records_free_hit_and_unseen_separately(self):
        from replay import occupancy_grid

        pose = np.zeros((4, 3))
        scans = [np.array([[1., 0., .20]])] * len(pose)
        grid, origin = occupancy_grid(pose, scans, pose, .05)
        ij = np.floor((np.array([[.4, 0.], [1., 0.], [1.12, 0.]])-origin)/.05).astype(int)
        np.testing.assert_equal(grid[ij[:, 1], ij[:, 0]], [0, 100, -1])

    def test_2d_free_ray_stops_at_confirmed_obstacle_in_its_path(self):
        from replay import occupancy_grid

        poses = np.zeros((6, 3))
        origins = np.zeros_like(poses)
        scans = [np.array([[1.02, 0., .2]])] * 3 + [np.array([[2.02, 0., .3]])] * 3
        grid, origin = occupancy_grid(poses, scans, origins, .05)
        coordinates = np.array([[.4, 0.], [1.02, 0.], [1.5, 0.], [2.02, 0.]])
        indices = np.floor((coordinates-origin)/.05).astype(int)
        np.testing.assert_equal(grid[indices[:, 1], indices[:, 0]], [0, 100, -1, 100])

        # A separate unobstructed viewpoint can still see the region behind the obstacle.
        origins[3:, 0] = 1.3
        grid, origin = occupancy_grid(poses, scans, origins, .05)
        indices = np.floor((coordinates-origin)/.05).astype(int)
        np.testing.assert_equal(grid[indices[:, 1], indices[:, 0]], [0, 100, 0, 100])

    def test_corner_recovers_planar_transform_but_wall_cannot_close_loop(self):
        u = np.linspace(.2, 1.8, 82)
        wall = np.column_stack((u, np.ones_like(u)))
        corner = np.vstack((wall, np.column_stack((np.full_like(u, 1.8), u))))
        expected = np.array([.043, .061, .048])
        for points, observable in ((wall, False), (corner, True)):
            target = transform(expected, points)
            result = align(points, target, np.zeros(3))
            self.assertIsNotNone(result)
            self.assertEqual(result.full_rank, observable)
            self.assertEqual(valid_loop(result, np.zeros(3)), observable)
            if observable:
                np.testing.assert_allclose(result.pose, expected, atol=.012)

    def test_wall_refinement_corrects_pose_drift_on_observed_corner(self):
        from replay import refine_wall_poses

        t = np.linspace(0., 1., 65)
        truth = np.column_stack((t, .3*t, np.zeros(len(t))))
        drifted = truth + np.column_stack((.036*np.sin(t*2*np.pi),
                                           .045*np.sin(t*4*np.pi), np.zeros(len(t))))
        scans = []
        for phase, pose in zip(t, truth):
            u = np.linspace(.1, 3.3, 8) + .4*phase
            points = np.vstack((np.column_stack((u, np.full_like(u, 4.))),
                                np.column_stack((np.full_like(u, 4.), u))))
            scans.append(points - pose[:2])
        anchors = np.arange(0, len(t), 2)
        corrected, walls = refine_wall_poses(drifted, scans, anchors, [])
        self.assertEqual(walls, 2)
        np.testing.assert_array_equal(corrected[0], drifted[0])
        initial_error = np.linalg.norm(drifted[:, :2] - truth[:, :2])
        self.assertLess(np.linalg.norm(corrected[:, :2] - truth[:, :2]), .75*initial_error)
        unchanged, walls = refine_wall_poses(drifted, [scan[:8] for scan in scans], anchors, [])
        self.assertEqual(walls, 0)
        np.testing.assert_array_equal(unchanged, drifted)

    def test_loop_edge_distributes_correction_and_keeps_the_origin(self):
        original = np.column_stack((np.linspace(0., .2, 9), np.zeros((9, 2))))
        edges = [(i-1, i, relative(original[i-1], original[i]), np.eye(3)*30)
                 for i in range(1, len(original))]
        edges.append((0, len(original)-1, np.zeros(3), np.eye(3)*80))
        corrected, converged = optimize(original, edges)
        self.assertTrue(converged)
        np.testing.assert_equal(corrected[0], original[0])
        self.assertLess(corrected[-1, 0], .02)
        self.assertLess(corrected[4, 0], original[4, 0])


if __name__ == '__main__':
    unittest.main()
