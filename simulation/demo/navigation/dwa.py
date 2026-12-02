"""Dynamic Window Approach on the inflated map and current range hits."""

import numpy as np
from scipy.ndimage import distance_transform_edt

from path_follower import Navigator


FORWARD_ACCEL_M_S2 = .20
YAW_ACCEL_RAD_S2 = .80
LIDAR_CRUISE_M_S = .32
LIDAR_NARROW_M_S = .16


def point_distances(points, start, end):
    delta = end-start
    scale = np.clip((points-start) @ delta/max(np.dot(delta, delta), 1e-12), 0., 1.)
    return np.linalg.norm(points-(start+scale[:, None]*delta), axis=1)


class DWANavigator(Navigator):
    def __init__(self, grid, *, lidar_360=False):
        super().__init__(grid)
        self.lidar_360 = lidar_360
        self.lookahead_m = .78 if lidar_360 else .30
        self.travel_margin = distance_transform_edt(~grid.blocked)*grid.resolution if lidar_360 else None
        self.rollout = np.empty((0, 2))
        self.rollout_yaw = None
        self.candidate_paths = np.empty((0, 0, 2))
        self.candidate_valid = np.empty(0, dtype=bool)
        self.wait_since = self.clear_since = None
        self.detour = []
        self.detour_hits = np.empty((0, 2))
        self.detour_until = 0.
        self.detour_clear_since = None

    def _stop(self, state, reason):
        self.rollout = np.empty((0, 2))
        self.rollout_yaw = None
        self.candidate_paths = np.empty((0, 0, 2))
        self.candidate_valid = np.empty(0, dtype=bool)
        self.wait_since = self.clear_since = None
        self.detour = []
        self.detour_hits = np.empty((0, 2))
        self.detour_until = 0.
        self.detour_clear_since = None
        return super()._stop(state, reason)

    def _wait(self, now):
        if self.wait_since is None:
            self.wait_since = now
        if now-self.wait_since > 35.:
            return self._stop('blocked', 'No safe local trajectory for 35 seconds')
        self._progress_at = now
        # Reacquire the path after the balancing base moves during a stop.
        self._index = 0
        self.state, self.reason = 'waiting', 'DWA waiting for a safe trajectory'
        self.v = self.w = 0.
        self.rollout = np.empty((0, 2))
        self.rollout_yaw = None
        return self._result()

    def _waypoint(self, xy, obstacles, now):
        hits = np.asarray(obstacles.get('points', ()), dtype=float).reshape(-1, 2)
        if self.lidar_360 and self.detour:
            rejoin = self.detour[-1]
            clear = (self.grid.segment_clear(xy, rejoin)
                     and np.all(point_distances(hits, xy, rejoin) >= .31))
            if not clear:
                self.detour_clear_since = None
            elif self.detour_clear_since is None:
                self.detour_clear_since = now
            elif now-self.detour_clear_since >= .30:
                self.detour = []
                self._best_distance = self._best_angle = np.inf
                self._progress_at = now
        if self.detour and now < self.detour_until:
            distance = np.linalg.norm(self.detour[0]-xy)
            beyond_corner = (len(self.detour) > 1 and distance <= .16
                             and self.grid.segment_clear(xy, self.detour[1])
                             and np.all(point_distances(np.vstack((hits, self.detour_hits)),
                                                        xy, self.detour[1]) >= .28))
            if distance <= .10 or beyond_corner:
                self.detour.pop(0)
                self._best_distance = self._best_angle = np.inf
                self._progress_at = now
            if self.detour and self.grid.segment_clear(xy, self.detour[0]):
                return self.detour[0]
        self.detour = []
        self.detour_hits = np.empty((0, 2))
        self.detour_clear_since = None
        waypoint = super()._waypoint(xy, obstacles, now)
        if waypoint is None and self.lidar_360:
            try:
                self.path = self.grid.plan(xy, self.goal)
            except ValueError:
                return None
            self._index = 0
            self._best_distance = self._best_angle = np.inf
            self._progress_at = now
            waypoint = super()._waypoint(xy, obstacles, now)
        if waypoint is None or not len(hits):
            return waypoint
        direction = np.asarray(waypoint)-xy
        distance = np.linalg.norm(direction)
        if distance < .04:
            return waypoint
        forward = direction/distance
        sideways = forward[::-1]*[-1, 1]
        relative = hits-xy
        along, across = relative @ forward, relative @ sideways
        relevant = (along > .12) & (along < .88) & (abs(across) < .32)
        if not relevant.any():
            return waypoint

        lead = max(0., along[relevant].min()-.40)
        pass_at = along[relevant].max()+.42
        future = np.asarray(self.path[self._index:])-xy
        advance = future @ forward
        rejoinable = (advance >= pass_at) & (advance <= pass_at+.22) & (abs(future @ sideways)<.30)
        if not rejoinable.any():
            return waypoint
        rejoin = xy+future[np.flatnonzero(rejoinable)[0]]
        candidates = []
        for offset in (min(-.36, across[relevant].min()-.36), max(.36, across[relevant].max()+.36)):
            candidate = [xy+lead*forward+offset*sideways, xy+pass_at*forward+offset*sideways, rejoin]
            segments = list(zip([xy]+candidate, candidate))
            if all(self.grid.segment_clear(a,b) and np.all(point_distances(hits,a,b)>=.31)
                   for a,b in segments):
                candidates.append((sum(np.linalg.norm(b-a) for a,b in segments),candidate))
        if not candidates:
            return waypoint
        self.detour = min(candidates, key=lambda option: option[0])[1]
        if not self.lidar_360:  # Keep ToF obstacles when a turn takes them outside its field of view.
            self.detour_hits = hits[relevant]
        self.detour_until = now+50.
        self._best_distance = self._best_angle = np.inf
        self._progress_at = now
        return self.detour[0]

    def _command(self, xy, yaw, error, target_distance, obstacles, now, dt):
        danger = obstacles.get('danger', False)
        live_hits = np.asarray(obstacles.get('points', ()), dtype=float).reshape(-1, 2)
        turning_away = (danger and self.detour and abs(error) > .20 and self.v < .005
                        and len(live_hits) and np.all(np.linalg.norm(live_hits-xy, axis=1)>=.25))
        holding = bool(danger and not turning_away)
        if danger:
            self.clear_since = None
        elif self.wait_since is not None:
            if self.clear_since is None:
                self.clear_since = now
            holding = now-self.clear_since < .45
        if holding and not self.lidar_360:
            return self._wait(now)

        # shortcut: center the window on the last issued command until measured twist is available.
        turn_only = target_distance == 0. or abs(error) > .65 or turning_away
        direction = np.array([np.cos(yaw+error), np.sin(yaw+error)])
        target = xy+target_distance*direction
        max_speed, max_yaw_rate, horizon = .10, .40, 12
        if self.lidar_360:
            checkpoints = xy + np.linspace(0., 1., 7)[:, None]*(target-xy)
            cols, rows = np.floor((checkpoints-self.grid.origin)/self.grid.resolution).astype(int).T
            margin = self.travel_margin[rows, cols].min()
            max_speed = float(LIDAR_NARROW_M_S + (LIDAR_CRUISE_M_S-LIDAR_NARROW_M_S)
                              * np.clip((margin-.12)/.18, 0., 1.))
            max_yaw_rate = .60
            horizon = min(30, max(12, int(target_distance/(LIDAR_CRUISE_M_S*.10))+1))
        window = .65 if self.lidar_360 else dt
        v_low = max(0., self.v-FORWARD_ACCEL_M_S2*window)
        v_high = min(max_speed, self.v+FORWARD_ACCEL_M_S2*window)
        # The goal tolerance already stops translation; avoid tapering twice near it.
        v_limit = min(v_high, .8*target_distance)
        turn_speed = 0. if self.lidar_360 else v_low
        v = np.linspace(v_low, max(v_low, v_limit), 4) if not turn_only else np.array([turn_speed])
        w = np.linspace(max(-max_yaw_rate, self.w-YAW_ACCEL_RAD_S2*window),
                        min(max_yaw_rate, self.w+YAW_ACCEL_RAD_S2*window), 9)
        v, w = (values.ravel() for values in np.meshgrid(v, w))

        interval = .10
        velocity = np.broadcast_to(v[:, None], (len(v), horizon))
        omega = np.broadcast_to(w[:, None], (len(w), horizon))
        end_v, end_w = v, w
        if self.lidar_360:
            # Preview attainable twists over the horizon and send only the first control step.
            times = interval*(np.arange(horizon)+.5)
            velocity = self.v+np.clip(v[:, None]-self.v, -FORWARD_ACCEL_M_S2*times, FORWARD_ACCEL_M_S2*times)
            omega = self.w+np.clip(w[:, None]-self.w, -YAW_ACCEL_RAD_S2*times, YAW_ACCEL_RAD_S2*times)
            travel_ramp = FORWARD_ACCEL_M_S2*interval*horizon
            turn_ramp = YAW_ACCEL_RAD_S2*interval*horizon
            end_v = self.v+np.clip(v-self.v, -travel_ramp, travel_ramp)
            end_w = self.w+np.clip(w-self.w, -turn_ramp, turn_ramp)
            v = self.v+np.clip(v-self.v, -FORWARD_ACCEL_M_S2*dt, FORWARD_ACCEL_M_S2*dt)
            w = self.w+np.clip(w-self.w, -YAW_ACCEL_RAD_S2*dt, YAW_ACCEL_RAD_S2*dt)
        # Check a full stop even when the robot accelerates within the rollout.
        stop_time = max(end_v.max()/FORWARD_ACCEL_M_S2, abs(end_w).max()/YAW_ACCEL_RAD_S2)
        stop_steps = np.arange(max(6, int(np.ceil(stop_time/interval))+1))
        braking = np.maximum(end_v[:, None]-FORWARD_ACCEL_M_S2*interval*stop_steps, 0.)
        velocity = np.concatenate((velocity, braking), axis=1)
        omega = np.concatenate((omega, np.sign(end_w[:, None])
                                * np.maximum(abs(end_w[:, None])-YAW_ACCEL_RAD_S2*interval*stop_steps, 0.)), axis=1)
        angles = yaw+np.cumsum(omega*interval, axis=1)
        mid = angles-.5*omega*interval
        heading = np.stack((np.cos(mid), np.sin(mid)), axis=-1)
        paths = xy+np.cumsum(velocity[..., None]*interval*heading, axis=1)

        ij = np.floor((paths-self.grid.origin)/self.grid.collision_resolution).astype(int)
        height, width = self.grid.collision_mask.shape
        inside = (ij[..., 0] >= 0) & (ij[..., 0] < width) & (ij[..., 1] >= 0) & (ij[..., 1] < height)
        i, j = np.clip(ij[..., 0], 0, width-1), np.clip(ij[..., 1], 0, height-1)
        valid = np.all(inside & ~self.grid.collision_mask[j, i], axis=1)
        hits = np.vstack((live_hits, self.detour_hits))
        if len(hits):
            distances = np.linalg.norm(paths[:, :, None, :]-hits[None, None, :, :], axis=-1)
            # A static footprint already protects rotation. Keep forward motion clear of live hits.
            valid &= (velocity.max(axis=1) < 1e-5) | (distances.min(axis=(1, 2)) >= .25)

        if self.lidar_360:
            start = np.broadcast_to(xy, (len(paths), 1, 2))
            self.candidate_paths = np.concatenate((start, paths[:, :horizon]), axis=1)
            self.candidate_valid = valid & (not holding)
        if holding:
            return self._wait(now)

        endpoint = paths[:, horizon-1]
        delta = target-endpoint
        desired = np.arctan2(delta[:, 1], delta[:, 0]) if target_distance else yaw+error
        if self.lidar_360 and target_distance:
            # A rollout that reaches the waypoint should keep its approach heading.
            desired = np.where(delta @ direction <= .04, yaw+error, desired)
        heading_error = desired-angles[:, horizon-1]
        subdivisions = width//self.grid.cells.shape[1]
        costs = self.grid.costs[j//subdivisions, i//subdivisions]
        score = (4.*np.linalg.norm(delta, axis=1)
                 + .85*abs(np.arctan2(np.sin(heading_error), np.cos(heading_error)))
                 + .20*costs.mean(axis=1)/100.
                 + .05*abs(w)-.55*v)
        # Check entire cell squares along the chosen track, including the braking tail.
        for index in np.argsort(np.where(valid, score, np.inf)):
            if not valid[index]:
                break
            path = np.vstack((xy, paths[index]))
            if not all(self.grid.segment_clear(a, b) for a, b in zip(path, path[1:])):
                if self.lidar_360:
                    self.candidate_valid[index] = False
                continue
            self.v, self.w = float(v[index]), float(w[index])
            if self.v < 1e-5 and abs(self.w) < 1e-5 and not turn_only:
                break
            self.rollout = path[:horizon+1]
            self.rollout_yaw = float(angles[index, horizon-1])
            self.wait_since = self.clear_since = None
            self.state = 'driving' if self.v > .005 else 'aligning'
            self.reason = 'DWA taking a lateral detour' if self.detour else ''
            return self._result()
        return self._wait(now)
