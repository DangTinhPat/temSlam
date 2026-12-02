import numpy as np

from dwa import DWANavigator
from navigation_grid import NavigationGrid


def make_controller():
    grid = NavigationGrid(np.zeros((80, 80)), [-2., -2.], .05)
    controller = DWANavigator(grid)
    controller.set_goal([0., 0.], [1., 0.])
    return controller


def step(controller, now, points=(), danger=False, clear=True):
    pose = dict(xy=[0., 0.], yaw=0., stamp=now, usable=True, uncertainty_m=0.)
    return controller.update(pose, now, dict(clear=clear, stamp=now, points=points, danger=danger), .05)


def test_dynamic_window_respects_acceleration_and_brakes_for_obstacle():
    controller = make_controller()
    moving = step(controller, 0.)
    assert 0 < moving['v'] <= .2*.05 + 1e-9
    assert abs(moving['w']) <= .8*.05 + 1e-9
    assert len(controller.rollout) > 2
    waiting = step(controller, .05, [[.19, 0.]], danger=True)
    assert waiting['state'] == 'waiting' and waiting['v'] == waiting['w'] == 0.
    assert waiting['goal'] == moving['goal']
    assert step(controller, .1)['state'] == 'waiting'
    for tick in range(3, 13):
        resumed = step(controller, tick*.05)
    assert resumed['v'] > 0.


def test_stale_tof_stops_and_requires_new_goal():
    controller = make_controller()
    assert step(controller, 0., clear=False)['state'] == 'blocked'
    assert step(controller, .05)['state'] == 'blocked'


def test_dwa_keeps_forward_speed_at_the_goal_tolerance_boundary():
    controller = make_controller()
    controller.set_goal([0., 0.], [.101, 0.], 0.)
    controller.v = .08
    result = step(controller, 0.)
    assert result['state'] == 'driving'
    assert result['v'] >= .08


def test_lidar_drives_along_soft_inflation_but_stops_inside_footprint():
    cells = np.zeros((60, 80))
    cells[15:45, 40] = 1  # Wall begins at x=0.
    grid = NavigationGrid(cells, [-2., -1.5], .05, soft_margin_m=.10)
    controller = DWANavigator(grid, lidar_360=True)
    result = controller.set_goal([-.32, -.30], [-.28, .45])
    assert result['state'] == 'planning'

    xy = [-.28, .01]
    assert 0 < grid.costs[grid.world_to_cell(xy)] < 100
    pose = dict(xy=xy, yaw=np.pi/2, stamp=0., usable=True, uncertainty_m=0.)
    result = controller.update(pose, 0., dict(clear=True, stamp=0.), .05)
    assert result['v'] > 0.
    assert not grid.segment_clear([-.28, -.1], [.32, -.1])

    pose.update(xy=[-.24, .01], stamp=.05)
    result = controller.update(pose, .05, dict(clear=True, stamp=.05), .05)
    assert result['state'] == 'blocked' and result['v'] == result['w'] == 0.


def test_tof_hit_changes_rollout_even_outside_emergency_corridor():
    clear = make_controller()
    guarded = make_controller()
    clear.v = guarded.v = .09
    pose = dict(xy=[0., 0.], yaw=0., stamp=0., usable=True, uncertainty_m=0.)
    clear_result = clear.update(pose, 0., dict(clear=True, stamp=0.), .25)
    hit = np.array([.30, .16])
    guarded_result = guarded.update(pose, 0., dict(clear=True, stamp=0., points=[hit]), .25)
    assert np.linalg.norm(clear.rollout-hit, axis=1).min() < .25
    assert np.linalg.norm(guarded.rollout-hit, axis=1).min() >= .25
    assert 0. < guarded_result['v'] < clear_result['v']


def test_rviz_marks_rollout_endpoint_above_driven_trail():
    from builtin_interfaces.msg import Time
    from visualization_msgs.msg import Marker
    from map2_navigation import local_prediction_markers

    rollout = np.array([[.1, .2], [.11, .21], [.12, .22]])
    plan = local_prediction_markers(Time(), rollout, .5)
    line, endpoint = plan.markers
    assert line.type == Marker.LINE_STRIP and line.action == Marker.ADD
    np.testing.assert_allclose([(p.x, p.y) for p in line.points], rollout)
    assert all(p.z > .07 for p in line.points)
    assert endpoint.pose.position.x == rollout[-1, 0]
    assert endpoint.pose.position.y == rollout[-1, 1]
    turn = local_prediction_markers(Time(), np.repeat(rollout[:1], 3, axis=0), 1.)
    assert turn.markers[0].action == Marker.DELETE
    assert turn.markers[1].type == Marker.ARROW
    assert all(m.action == Marker.DELETE for m in local_prediction_markers(Time(), [], None).markers)


def test_wide_aisle_commits_to_a_lateral_detour_before_braking():
    controller = make_controller()
    result = step(controller, 0., [[.56, 0.], [.56, .06]])
    assert result['state'] in ('driving', 'aligning')
    detour = np.array(controller.detour)
    assert detour.shape == (3, 2)
    assert abs(detour[0, 1]) >= .30
    assert abs(detour[-1, 1]) < .08
    # A turn temporarily takes the obstacle outside the ToF field of view.
    step(controller, .1)
    np.testing.assert_allclose(controller.detour, detour)


def test_narrow_aisle_waits_when_both_detours_are_blocked():
    cells = np.ones((40, 80))
    cells[13:27] = 0
    controller = DWANavigator(NavigationGrid(cells, [-2., -1.], .05))
    controller.set_goal([0., 0.], [1., 0.])
    assert step(controller, 0., [[.20, 0.]], danger=True)['state'] == 'waiting'
    assert not controller.detour


def test_detour_rejoins_global_path_and_reaches_goal():
    controller = make_controller()
    controller.set_goal([0., 0.], [1.5, 0.])
    pose = np.zeros(3)
    hits = np.array([[.58, -.03], [.59, .02], [.61, .065]])
    traveled = [pose.copy()]
    for frame in range(340):
        now = frame*.1
        state = dict(xy=pose[:2], yaw=pose[2], stamp=now, usable=True, uncertainty_m=0.)
        result = controller.update(state, now, dict(clear=True, stamp=now, points=hits), .1)
        if result['state'] == 'reached':
            break
        v, w = result['v'], result['w']
        mid = pose[2]+w*.05
        pose += .1*np.array([v*np.cos(mid), v*np.sin(mid), w])
        traveled.append(pose.copy())
    track = np.asarray(traveled)
    assert result['state'] == 'reached'
    assert abs(track[:, 1]).max() > .30
    assert abs(track[-1, 1]) < .08
    assert np.linalg.norm(track[:, None, :2]-hits[None, :, :], axis=2).min() >= .25


def test_lidar_dwa_cruises_faster_in_open_space_and_slows_in_a_narrow_aisle():
    open_grid = NavigationGrid(np.zeros((80, 80)), [-2., -2.], .05)
    cells = np.ones((80, 80))
    cells[32:48] = 0
    narrow_grid = NavigationGrid(cells, [-2., -2.], .05)
    speeds = []
    for grid in (open_grid, narrow_grid):
        controller = DWANavigator(grid, lidar_360=True)
        controller.set_goal([0., 0.], [1.5, 0.])
        for tick in range(45):
            result = step(controller, tick*.05)
        speeds.append(result['v'])
    assert .30 <= speeds[0] <= .32
    assert .15 <= speeds[1] < .19


def test_lidar_dwa_turns_faster_without_exceeding_angular_acceleration():
    grid = NavigationGrid(np.zeros((80, 80)), [-2., -2.], .05)
    controller = DWANavigator(grid, lidar_360=True)
    controller.set_goal([0., 0.], [-1.5, 0.])
    commands = [step(controller, tick*.05) for tick in range(23)]
    assert all(cmd['v'] == 0. for cmd in commands)
    assert .56 <= abs(commands[-1]['w']) <= .60
    assert np.all(np.abs(np.diff([0., *[cmd['w'] for cmd in commands]])) <= .8*.05 + 1.e-9)


def test_lidar_releases_the_detour_after_a_clear_corridor_is_confirmed():
    grid = NavigationGrid(np.zeros((80, 80)), [-2., -2.], .05)
    controller = DWANavigator(grid, lidar_360=True)
    controller.set_goal([0., 0.], [1.5, 0.])
    step(controller, 0., [[.56, 0.], [.56, .06]])
    assert controller.detour
    assert not len(controller.detour_hits)
    step(controller, .05)
    assert controller.detour
    for tick in range(2, 10):
        result = step(controller, tick*.05)
    assert not controller.detour and result['state'] == 'driving'


def test_lidar_replans_from_the_current_pose_when_the_old_path_index_is_unreachable():
    grid = NavigationGrid(np.zeros((100, 100)), [-2.5, -2.5], .05)
    controller = DWANavigator(grid, lidar_360=True)
    controller.set_goal([0., 0.], [1.8, 0.])
    controller._index = len(controller.path)-3
    pose = dict(xy=[.4, .4], yaw=0., stamp=0., usable=True, uncertainty_m=0.)

    result = controller.update(pose, 0., dict(clear=True, stamp=0.), .025)
    assert result['state'] in ('driving', 'aligning')
    assert result['path'][0] == pose['xy']
    assert result['goal'] == [1.8, 0.]


def test_lidar_dwa_previews_distinct_arcs_before_the_base_moves():
    grid = NavigationGrid(np.zeros((100, 100)), [-2.5, -2.5], .05)
    controller = DWANavigator(grid, lidar_360=True)
    controller.set_goal([0., 0.], [2., 0.])
    pose = dict(xy=[0., 0.], yaw=0., stamp=0., usable=True, uncertainty_m=0.)
    result = controller.update(pose, 0., dict(clear=True, stamp=0.), .025)
    assert 0 < result['v'] <= .2*.025 + 1e-9
    assert abs(result['w']) <= .8*.025 + 1e-9
    assert np.linalg.norm(controller.rollout[-1]) > .20
    assert len(controller.candidate_paths) >= 9
    assert np.ptp(controller.candidate_paths[:, -1, 1]) > .15

    waiting = controller.update(dict(pose, stamp=.025), .025,
                                dict(clear=True, stamp=.025, danger=True), .025)
    assert waiting['state'] == 'waiting' and waiting['v'] == 0.
    assert not len(controller.rollout)
    assert len(controller.candidate_paths) and not controller.candidate_valid.any()
    controller.cancel()
    assert not len(controller.candidate_paths)


def test_rviz_candidate_rays_are_distinct_from_the_selected_prediction():
    from builtin_interfaces.msg import Time
    from visualization_msgs.msg import Marker
    from map2_navigation import local_candidate_markers

    paths = np.array([[[0., 0.], [.10, .01], [.21, .02]],
                      [[0., 0.], [.10, -.04], [.20, -.08]]])
    display = local_candidate_markers(Time(), paths, [True, False])
    assert [marker.type for marker in display.markers] == [Marker.LINE_LIST]*2
    assert all(len(marker.points) == 4 for marker in display.markers)
    assert display.markers[0].color.b > display.markers[1].color.b
    assert all(marker.action == Marker.DELETE
               for marker in local_candidate_markers(Time(), [], []).markers)


def test_lidar_stops_and_retains_goal_after_a_gap_with_a_fresh_scan():
    from types import SimpleNamespace
    from map2_navigation import NavigationNode

    controller = make_controller()
    step(controller, 0.)
    calls = []
    node = SimpleNamespace(
        obstacles=np.empty((0, 2)), sensor_stamp=.41, sensor='LiDAR', localizer=True,
        pose=np.array([.03, 0., 0.]), controller='dwa', navigator=controller, grid=controller.grid,
        confirmed_hits=np.zeros_like(controller.grid.cells, dtype=bool), trail=[],
        backend=SimpleNamespace(command_stop=lambda: calls.append('stop'), send=calls.append),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    NavigationNode.follow(node, .42, .42)
    assert calls == ['stop']
    assert controller.state == 'planning' and controller.goal == [1., 0.]
    assert controller.path[0] == [0., 0.]
    assert controller.v == 0.
    NavigationNode.follow(node, .72, .025)
    assert calls == ['stop', 'stop']
    assert controller.state == 'planning' and controller.goal == [1., 0.]


def test_lidar_uses_first_scan_hits_within_the_stopping_envelope():
    from types import SimpleNamespace
    from map2_navigation import NavigationNode

    controller = make_controller()
    controller.v = .30
    observed = np.zeros_like(controller.grid.cells, dtype=bool)
    observed[40, [48, 58]] = True
    update = controller.update
    guards = []

    def capture(pose, now, guard, dt):
        guards.append(guard)
        return update(pose, now, guard, dt)

    controller.update = capture
    node = SimpleNamespace(
        obstacles=np.empty((0, 2)), sensor_stamp=0., sensor='LiDAR', localizer=True,
        pose=np.zeros(3), controller='dwa', navigator=controller, grid=controller.grid,
        previous_hits=observed, confirmed_hits=np.zeros_like(observed), trail=[],
        backend=SimpleNamespace(command_stop=lambda: None, send=lambda _: None),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
    )
    NavigationNode.follow(node, .025, .025)
    np.testing.assert_allclose(guards[0]['points'], [[.425, .025]])
