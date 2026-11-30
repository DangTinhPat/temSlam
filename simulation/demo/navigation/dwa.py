"""Dynamic Window Approach on the inflated map and current ToF hits."""

import numpy as np

from path_follower import Navigator


def point_distances(points, start, end):
    delta = end-start
    scale = np.clip((points-start) @ delta/max(np.dot(delta, delta), 1e-12), 0., 1.)
    return np.linalg.norm(points-(start+scale[:, None]*delta), axis=1)


class DWANavigator(Navigator):
    def __init__(self, grid):
        super().__init__(grid)
        self.rollout = np.empty((0, 2))
        self.rollout_yaw = None
        self.wait_since = self.clear_since = None
        self.detour = []
        self.detour_hits = np.empty((0, 2))
        self.detour_until = 0.

    def _stop(self, state, reason):
        self.rollout = np.empty((0, 2))
        self.rollout_yaw = None
        self.wait_since = self.clear_since = None
        self.detour = []
        self.detour_hits = np.empty((0, 2))
        self.detour_until = 0.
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
        if danger:
            self.clear_since = None
            if not turning_away:
                return self._wait(now)
        if self.wait_since is not None and not turning_away:
            if self.clear_since is None:
                self.clear_since = now
            if now-self.clear_since < .45:
                return self._wait(now)

        # shortcut: center the window on the last issued command until measured twist is available.
        turn_only = target_distance == 0. or abs(error) > .65 or turning_away
        v_low = max(0., self.v-.2*dt)
        v_high = min(.10, self.v+.2*dt)
        v_limit = min(v_high, .8*max(0., target_distance-.025))
        v = np.linspace(v_low, max(v_low, v_limit), 4) if not turn_only else np.array([v_low])
        w = np.linspace(max(-.40, self.w-.8*dt), min(.40, self.w+.8*dt), 9)
        v, w = (values.ravel() for values in np.meshgrid(v, w))

        # Roll out unicycle arcs, then append a full braking tail.
        interval = .10
        braking = np.maximum(v[:, None]-.2*interval*np.arange(6), 0.)
        velocity = np.concatenate((np.broadcast_to(v[:, None], (len(v), 12)), braking), axis=1)
        omega = np.concatenate((np.broadcast_to(w[:, None], (len(w), 12)),
                                np.sign(w[:, None])*np.maximum(abs(w[:, None])-.8*interval*np.arange(6), 0.)),
                               axis=1)
        angles = yaw+np.cumsum(omega*interval, axis=1)
        mid = angles-.5*omega*interval
        heading = np.stack((np.cos(mid), np.sin(mid)), axis=-1)
        paths = xy+np.cumsum(velocity[..., None]*interval*heading, axis=1)

        ij = np.floor((paths-self.grid.origin)/self.grid.resolution).astype(int)
        width, height = self.grid.cells.shape[::-1]
        inside = (ij[..., 0] >= 0) & (ij[..., 0] < width) & (ij[..., 1] >= 0) & (ij[..., 1] < height)
        i, j = np.clip(ij[..., 0], 0, width-1), np.clip(ij[..., 1], 0, height-1)
        valid = np.all(inside & ~self.grid.blocked[j, i], axis=1)
        hits = np.vstack((live_hits, self.detour_hits))
        if len(hits):
            distances = np.linalg.norm(paths[:, :, None, :]-hits[None, None, :, :], axis=-1)
            # A static footprint already protects rotation. Keep forward motion clear of live hits.
            valid &= (v < 1e-5) | (distances.min(axis=(1, 2)) >= .25)

        target = xy+target_distance*np.array([np.cos(yaw+error), np.sin(yaw+error)])
        endpoint = paths[:, 11]
        delta = target-endpoint
        desired = np.arctan2(delta[:, 1], delta[:, 0]) if target_distance else yaw+error
        heading_error = desired-angles[:, 11]
        score = (4.*np.linalg.norm(delta, axis=1)
                 + .85*abs(np.arctan2(np.sin(heading_error), np.cos(heading_error)))
                 + .20*self.grid.costs[j, i].mean(axis=1)/100.
                 + .05*abs(w)-.55*v)
        # Check entire cell squares along the chosen track, including the braking tail.
        for index in np.argsort(np.where(valid, score, np.inf)):
            if not valid[index]:
                break
            path = np.vstack((xy, paths[index]))
            if not all(self.grid.segment_clear(a, b) for a, b in zip(path, path[1:])):
                continue
            self.v, self.w = float(v[index]), float(w[index])
            if self.v < 1e-5 and abs(self.w) < 1e-5 and not turn_only:
                break
            self.rollout = path[:13]
            self.rollout_yaw = float(angles[index, 11])
            self.wait_since = self.clear_since = None
            self.state = 'driving' if self.v > .005 else 'aligning'
            self.reason = 'DWA taking a lateral detour' if self.detour else ''
            return self._result()
        return self._wait(now)
