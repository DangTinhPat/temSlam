"""Bounded following and braking checks on an inflated occupancy grid.

The caller supplies fresh pose and a forward obstacle check.
"""

import math

import numpy as np


def _angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _fresh(stamp, now, age):
    return math.isfinite(stamp) and 0 <= now-stamp <= age


class Navigator:
    """Forward-only path follower, latched until a new explicit goal after stops."""

    lookahead_m = .30

    def __init__(self, grid):
        if not math.isfinite(grid.clearance_m) or grid.clearance_m < .25:
            raise ValueError('Navigation requires at least .25m map footprint clearance')
        self.grid = grid
        self.path, self.goal = [], None
        self.state, self.reason = 'idle', ''
        self.v = self.w = 0.
        self._goal_yaw = None
        self._index = 0
        self._last_now = self._progress_at = None
        self._best_distance = self._best_angle = math.inf

    def _result(self):
        return dict(state=self.state, reason=self.reason, v=self.v, w=self.w,
                    path=[point[:] for point in self.path],
                    goal=None if self.goal is None else self.goal[:])

    def _stop(self, state, reason):
        # Safety stops bypass the comfort ramp; a stale command must never linger.
        self.state, self.reason = state, reason
        self.v = self.w = 0.
        return self._result()

    def set_goal(self, start_xy, goal_xy, goal_yaw=None):
        self._stop('blocked', 'invalid goal')
        self.path, self.goal = [], None
        try:
            start, goal = np.asarray(start_xy, float), np.asarray(goal_xy, float)
            if (start.shape != (2,) or goal.shape != (2,) or
                    not np.isfinite(start).all() or not np.isfinite(goal).all() or
                    (goal_yaw is not None and not math.isfinite(goal_yaw))):
                raise ValueError('goal and start must be finite XY, yaw must be finite')
        except (TypeError, ValueError) as exc:
            raise ValueError('goal and start must be finite XY, yaw must be finite') from exc
        self.goal = goal.tolist()
        self._goal_yaw = None if goal_yaw is None else _angle(goal_yaw)
        self._index = 0
        self._last_now = self._progress_at = None
        self._best_distance = self._best_angle = math.inf
        try:
            self.path = [list(point) for point in self.grid.plan(start, goal)]
        except ValueError as exc:
            return self._stop('blocked', str(exc))
        self.state, self.reason = 'planning', ''
        return self._result()

    def cancel(self):
        return self._stop('cancelled', 'cancelled by operator')

    def pause(self, reason):
        self._last_now = self._progress_at = None
        return self._stop('planning', reason)

    def update(self, pose, now, obstacles, dt):
        if self.state not in ('planning', 'driving', 'aligning', 'waiting'):
            return self._result()
        try:
            if (not math.isfinite(now) or not math.isfinite(dt) or not 0 < dt <= .3 or
                    (self._last_now is not None and
                     not 0 <= now-self._last_now <= .3+1e-9)):
                return self._stop('lost', 'invalid control clock or update gap')
            xy, yaw = np.asarray(pose['xy'], float), float(pose['yaw'])
            uncertainty = float(pose['uncertainty_m'])
            if (xy.shape != (2,) or not np.isfinite(xy).all() or not math.isfinite(yaw) or
                    pose['usable'] is not True or not math.isfinite(uncertainty) or
                    not 0 <= uncertainty <= .05 or not _fresh(pose['stamp'], now, .3)):
                return self._stop('lost', 'pose invalid, stale or uncertain')
        except (KeyError, TypeError, ValueError, OverflowError):
            return self._stop('lost', 'pose missing or invalid')
        self._last_now = now
        try:
            if obstacles['clear'] is not True or not _fresh(obstacles['stamp'], now, .5):
                return self._stop('blocked', str(obstacles.get('reason', 'depth blocked or stale')))
        except (KeyError, TypeError, ValueError):
            return self._stop('blocked', 'depth missing or invalid')
        if not self.grid.segment_clear(xy, xy):
            return self._stop('blocked', 'pose outside free map footprint')

        distance = float(np.linalg.norm(np.asarray(self.goal)-xy))
        # The balancing robot shifts slightly as it brakes and turns.
        if distance <= .10:
            if self._goal_yaw is None:
                return self._stop('reached', 'goal reached')
            error = _angle(self._goal_yaw-yaw)
            if abs(error) <= .08:
                return self._stop('reached', 'goal and heading reached')
            target_distance = 0.
            self.state = 'aligning'
        else:
            waypoint = self._waypoint(xy, obstacles, now)
            if waypoint is None:
                return self._stop('blocked', 'path no longer visible from pose')
            delta = np.asarray(waypoint)-xy
            target_distance = float(np.linalg.norm(delta))
            error = _angle(math.atan2(delta[1], delta[0])-yaw)
            self.state = 'aligning' if abs(error) > .15 else 'driving'

        if (self._progress_at is None or target_distance < self._best_distance-.01 or
                abs(error) < self._best_angle-.03):
            self._progress_at = now
            self._best_distance = min(self._best_distance, target_distance)
            self._best_angle = min(self._best_angle, abs(error))
        if now-self._progress_at > 15.:
            return self._stop('blocked', 'no progress for 15 seconds')

        return self._command(xy, yaw, error, target_distance, obstacles, now, dt)

    def _waypoint(self, xy, obstacles, now):
        # Short lookahead prevents a visible waypoint beyond a corner advancing the index early.
        target_index = None
        for index in range(len(self.path)-1, self._index-1, -1):
            if np.linalg.norm(np.asarray(self.path[index])-xy) > self.lookahead_m:
                continue
            if self.grid.segment_clear(xy, self.path[index]):
                target_index = index
                break
        # A balancing turn can shift the base away from its active waypoint.
        if target_index is None:
            current = self.path[self._index]
            if np.linalg.norm(np.asarray(current)-xy) <= .45 and self.grid.segment_clear(xy, current):
                target_index = self._index
        if target_index is None:
            return None
        if target_index != self._index:
            self._best_distance = self._best_angle = math.inf
            self._progress_at = now
            self._index = target_index
        return self.path[self._index]

    def _command(self, xy, yaw, error, target_distance, obstacles, now, dt):
        desired_v = min(.1, .8*max(0., target_distance-.01)) if self.state == 'driving' else 0.
        desired_w = float(np.clip(1.5*error, -.4, .4))
        # Brake translation before a large in-place turn.
        if self.state == 'aligning' and self.v > .001:
            desired_w = 0.
        self.v += float(np.clip(desired_v-self.v, -.2*dt, .2*dt))
        self.w += float(np.clip(desired_w-self.w, -.8*dt, .8*dt))
        # Check the next command plus braking travel against the same inflated map.
        horizon = dt+self.v/.2
        end = xy + self.v*horizon*np.array([math.cos(yaw+self.w*horizon/2),
                                           math.sin(yaw+self.w*horizon/2)])
        if not self.grid.segment_clear(xy, end):
            return self._stop('blocked', 'command or braking distance leaves free map')
        self.reason = ''
        return self._result()
