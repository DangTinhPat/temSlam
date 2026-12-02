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
    assert 0 < local[25, 6] < local[25, 0] < 100
    assert local[-1, -1] == 0


def test_cost_falls_with_distance_without_overwriting_unknown():
    from navigation_grid import NavigationGrid

    cells = np.zeros((51, 51))
    cells[25, 25] = 1
    cells[5, 5] = -1
    grid = NavigationGrid(cells, [0., 0.], .05)
    assert grid.costs[25, 25] == 100 and grid.costs[5, 5] == -1
    assert grid.blocked[25, 30]
    assert np.all(np.diff(grid.costs[25, 25:34]) < 0)
    assert grid.costs[25, 38] == 0


def test_shorter_soft_inflation_applies_to_global_and_local_costmaps():
    from navigation_grid import NavigationGrid

    cells = np.zeros((51, 51))
    hits = cells.astype(bool)
    hits[25, 25] = True
    standard = NavigationGrid(hits, [0., 0.], .05)
    compact = NavigationGrid(hits, [0., 0.], .05, soft_margin_m=.10)
    np.testing.assert_array_equal(compact.blocked, standard.blocked)
    assert compact.costs[25, 33] == 0 < standard.costs[25, 33] < 99

    window = np.s_[:, :]
    local = NavigationGrid(cells, [0., 0.], .05, soft_margin_m=.10).local_costs(window, hits)
    assert local[25, 25] == 100 and np.all(np.diff(local[25, 25:32]) < 0)
    assert local[25, 33] == 0


def test_rviz_displays_multiple_increasing_opacities_in_the_inflation_band():
    from builtin_interfaces.msg import Time
    from visualization_msgs.msg import Marker
    from map2_navigation import cost_markers

    image = np.array([[0, 10, 25, 45, 65, 93, 100]])
    local = cost_markers(Time(), image, np.zeros(2), .05, local=True)
    rendered = [band for band in local.markers if band.action == Marker.ADD]
    assert len(rendered) == 6
    assert np.all(np.diff([band.color.a for band in rendered]) > 0)
    assert rendered[0].color.a > .30 and rendered[-2].color.a > .85
    assert all(len(band.points) == 1 for band in rendered)
    assert all(band.color.r > .7 and max(band.color.g, band.color.b) < .1 for band in rendered)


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
