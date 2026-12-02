import numpy as np

from obser.lidar_2d.replay import project_scan
from obser.planar_slam import graph, occupancy_grid, relative, transform


def test_scan_projects_four_quadrants_and_distinguishes_missing_returns():
    ranges = np.zeros(360)
    ranges[[0, 90, 180, 270]] = [1., 2., 3., -1.]
    points, hits = project_scan(ranges, 8.)
    np.testing.assert_allclose(points, [[1., 0.], [0., 2.], [-3., 0.], [0., -8.]], atol=1e-12)
    np.testing.assert_array_equal(hits, [True, True, True, False])


def test_no_return_clears_free_space_without_creating_an_occupied_endpoint():
    endpoints = np.array([[2.025, .025], [.025, 2.025]])
    grid, origin = occupancy_grid(np.zeros((2, 3)), [endpoints]*2, np.zeros((2, 2)),
                                  hit_masks=[np.array([True, False])]*2)

    def cell(x, y):
        col, row = np.floor((np.array([x, y])-origin)/.05).astype(int)
        return grid[row, col]

    assert cell(2.025, .025) == 100
    assert cell(.025, 1.825) == 0
    assert cell(.025, 2.025) != 100
    assert cell(2.225, .025) == -1


def test_360_degree_lidar_closes_a_loop_facing_the_opposite_direction():
    line = np.linspace(.1, 2., 90)
    walls = np.concatenate((np.column_stack((line, np.zeros_like(line))),
                            np.column_stack((np.zeros_like(line), line))))
    poses = np.array([[0., 0., 0.], [3., 0., 0.], [3., 2., np.pi/2], [.05, .03, np.pi]])
    scans = [transform(relative(pose, np.zeros(3)), walls) for pose in poses]
    stamps = np.array([0., 12., 24., 50.])

    _, same_heading_loops = graph(stamps, poses, scans, scans)
    _, full_circle_loops = graph(stamps, poses, scans, scans, full_circle=True)

    assert same_heading_loops == []
    assert [(i, j) for i, j, _ in full_circle_loops] == [(0, 3)]
