from pathlib import Path

import numpy as np

from map2_navigation import load_map, transform_xy

ROOT = Path(__file__).resolve().parents[3]


def test_map2_reaches_both_rooms_without_using_unknown():
    directory = ROOT / 'datasets/maps/map2'
    grid, meta = load_map(directory)
    start, west, east = [transform_xy(meta['sim_to_map'], xy) for xy in ((.8, -.6), (-4., 0.), (4., 0.))]
    path = np.asarray(grid.plan(west, east))
    assert len(grid.plan(start, west)) > 2
    assert np.allclose(path[[0, -1]], [west, east])
    assert all(grid.segment_clear(a, b) for a, b in zip(path, path[1:]))
    assert grid.blocked[grid.cells == -1].all()


def test_native_pose_reports_wall_contact():
    from map2_navigation import SimulationPose

    scene = ROOT/'simulation/scenarios/bmap1_tof_three_rooms.xml'
    pose = SimulationPose(scene, [0., 0., 0.])
    sample = dict(x=-5.02, y=0., z=.14, qw=1., qx=0., qy=0., qz=0.,
                  lh=0., lk=0., lw=0., rh=0., rk=0., rw=0.)
    _, contacts = pose.sample(sample)
    assert 'west_wall' in contacts
    sample['x'] = -3.6
    _, contacts = pose.sample(sample)
    assert contacts == []


def test_bounded_turn_drift_keeps_the_visible_waypoint():
    from navigation_grid import NavigationGrid
    from path_follower import Navigator

    navigator = Navigator(NavigationGrid(np.zeros((40, 40)), [-1., -1.], .05))
    navigator.set_goal([0., 0.], [-.65, 0.])
    first = dict(xy=[0., 0.], yaw=0., stamp=0., usable=True, uncertainty_m=0.)
    assert navigator.update(first, 0., dict(clear=True, stamp=0.), .025)['state']=='aligning'
    second = dict(first, xy=[.06, 0.], stamp=.075)
    assert navigator.update(second, .075, dict(clear=True, stamp=.075), .075)['state']=='aligning'


def test_local_crop_has_no_artificial_obstacles_at_the_edges():
    from navigation_grid import NavigationGrid

    grid = NavigationGrid(np.zeros((90, 90)), [0., 0.], .05)
    window = np.s_[15:75, 15:75]
    empty = np.zeros_like(grid.cells, dtype=bool)
    assert not grid.local_costs(window, empty).any()

    hits = empty.copy()
    hits[40, 14] = True
    local = grid.local_costs(window, hits)
    assert local[25, 0] == 99
    assert 0 < local[25, 6] < 99
    assert local[-1, -1] == 0


def test_cost_falls_with_distance_without_overwriting_unknown():
    from navigation_grid import NavigationGrid

    cells = np.zeros((51, 51))
    cells[25, 25] = 1
    cells[5, 5] = -1
    grid = NavigationGrid(cells, [0., 0.], .05)
    assert grid.costs[25, 25] == 100 and grid.costs[5, 5] == -1
    assert grid.costs[25, 30] == 99
    assert 0 < grid.costs[25, 33] < grid.costs[25, 32] < 99
    assert grid.costs[25, 38] == 0


def test_moving_obstacle_uses_native_pose_and_reports_contact():
    from map2_navigation import SimulationPose

    scene = ROOT/'simulation/scenarios/bmap1_tof_three_rooms.xml'
    pose = SimulationPose(scene, [0., 0., 0.])
    for name, x, y in [('npc_west', -2.5, -.75), ('npc_east', 2.5, .75)]:
        sample = dict(x=x, y=y, z=.14, qw=1., qx=0., qy=0., qz=0.,
                      lh=0., lk=0., lw=0., rh=0., rk=0., rw=0.)
        _, contacts = pose.sample(dict(sample, **{name+'_x': x, name+'_y': y}))
        assert name+'_collision' in contacts
        _, contacts = pose.sample(dict(sample, **{name+'_x': x+.8, name+'_y': y}))
        assert contacts == []
