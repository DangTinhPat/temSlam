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
