"""Inflation and A* on an observed planar grid."""
import heapq

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt


FREE, OCCUPIED, UNKNOWN = 0, 1, -1
SOFT_MARGIN_M = .18


class NavigationGrid:
    def __init__(self, cells, origin_xy, resolution, clearance_m=.25):
        cells, origin = np.asarray(cells), np.asarray(origin_xy, dtype=float)
        if (cells.ndim != 2 or not cells.size or not np.isin(cells, [FREE, OCCUPIED, UNKNOWN]).all()
                or origin.shape != (2,) or not np.isfinite(origin).all()
                or not np.isfinite(resolution) or resolution <= 0
                or not np.isfinite(clearance_m) or clearance_m < 0):
            raise ValueError('Invalid navigation grid geometry or cell states')
        self.cells, self.origin = cells.astype(np.int8, copy=True), origin.copy()
        self.resolution, self.clearance_m = float(resolution), float(clearance_m)
        radius = int(np.ceil(clearance_m/resolution))+1
        y, x = np.mgrid[-radius:radius+1, -radius:radius+1]
        # Inflate entire cell squares, so exact endpoint positions remain safe.
        self.footprint = (np.hypot(np.maximum(abs(x)-1, 0), np.maximum(abs(y)-1, 0))
                          * resolution <= clearance_m+1e-12) if clearance_m else x*x+y*y == 0
        forbidden = self.cells != FREE
        self.blocked = binary_dilation(forbidden, self.footprint, border_value=1)
        self.costs = self.soft_cost(distance_transform_edt(np.pad(~forbidden, 1))[1:-1, 1:-1])
        self.costs[self.blocked] = 99
        self.costs[self.cells == OCCUPIED] = 100
        self.costs[self.cells == UNKNOWN] = -1
        for array in (self.cells, self.origin, self.blocked, self.costs, self.footprint):
            array.flags.writeable = False

    def soft_cost(self, distance_cells):
        distance = distance_cells*self.resolution
        ramp = (self.clearance_m+SOFT_MARGIN_M-distance)/SOFT_MARGIN_M
        return np.rint(75*np.clip(ramp, 0., 1.)).astype(np.int8)

    def local_costs(self, window, observed):
        """Combine live endpoints with the global costs before cropping the view."""
        if not observed.any():
            return self.costs[window]
        extra = self.soft_cost(distance_transform_edt(~observed))
        extra[binary_dilation(observed, self.footprint)] = 99
        extra[observed] = 100
        # Unknown stays blocked even when a nearby live obstacle adds inflation.
        base, dynamic = self.costs[window], extra[window]
        return np.where((base == UNKNOWN) & ~observed[window], UNKNOWN, np.maximum(base, dynamic))

    def world_to_cell(self, xy):
        xy = np.asarray(xy, dtype=float)
        if xy.shape != (2,) or not np.isfinite(xy).all():
            raise ValueError('Require finite x/y coordinates')
        col, row = np.floor((xy-self.origin)/self.resolution).astype(np.int64)
        return int(row), int(col)

    def cell_to_world(self, cell):
        cell = np.asarray(cell)
        if cell.shape != (2,) or not np.isfinite(cell).all() or not np.equal(cell, np.floor(cell)).all():
            raise ValueError('Require integer row/column coordinates')
        return self.origin+(cell[::-1]+.5)*self.resolution

    def segment_clear(self, a_xy, b_xy):
        a, b = np.asarray(a_xy, dtype=float), np.asarray(b_xy, dtype=float)
        if a.shape != (2,) or b.shape != (2,) or not np.isfinite([a, b]).all():
            return False
        a, b = (a-self.origin)/self.resolution, (b-self.origin)/self.resolution
        if np.any(np.minimum(a, b) <= 0) or np.any(np.maximum(a, b) >= self.cells.shape[::-1]):
            return False
        lo = np.maximum(np.floor(np.minimum(a, b)).astype(int)-1, 0)
        hi = np.minimum(np.floor(np.maximum(a, b)).astype(int)+2, self.cells.shape[::-1])
        rows, cols = np.nonzero(self.blocked[lo[1]:hi[1], lo[0]:hi[0]])
        if not len(rows):
            return True
        lower = np.column_stack((cols+lo[0], rows+lo[1]))
        enter, leave = np.zeros(len(rows)), np.ones(len(rows))
        for axis in range(2):
            delta = b[axis]-a[axis]
            if abs(delta) < 1e-12:
                outside = (a[axis] < lower[:, axis]-1e-12) | (a[axis] > lower[:, axis]+1+1e-12)
                enter[outside] = np.inf
            else:
                t0, t1 = (lower[:, axis]-a[axis])/delta, (lower[:, axis]+1-a[axis])/delta
                enter = np.maximum(enter, np.minimum(t0, t1))
                leave = np.minimum(leave, np.maximum(t0, t1))
        return not np.any(enter <= leave+1e-12)

    def plan(self, start_xy, goal_xy):
        start, goal = np.asarray(start_xy, dtype=float), np.asarray(goal_xy, dtype=float)
        if not self.segment_clear(start, start) or not self.segment_clear(goal, goal):
            raise ValueError('Start or goal is outside observed traversable space')
        source, target = self.world_to_cell(start), self.world_to_cell(goal)
        if source == target and self.segment_clear(start, goal):
            return [start.tolist(), goal.tolist()]
        queue, costs, previous = [(0., source)], {source: 0.}, {}
        while queue:
            _, current = heapq.heappop(queue)
            if current == target:
                chain = [target]
                while chain[-1] != source:
                    chain.append(previous[chain[-1]])
                path = [start.tolist()]+[self.cell_to_world(c).tolist() for c in reversed(chain)]+[goal.tolist()]
                if not all(self.segment_clear(a, b) for a, b in zip(path, path[1:])):
                    raise ValueError('Exact endpoint connection is blocked')
                return path
            row, col = current
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
                r, c = row+dr, col+dc
                if not (0 <= r < self.cells.shape[0] and 0 <= c < self.cells.shape[1]) or self.blocked[r, c]:
                    continue
                if dr and dc and (self.blocked[row, c] or self.blocked[r, col]):
                    continue
                distance = np.hypot(dr, dc)
                cost = costs[current]+distance*(1.+.35*self.costs[r, c]/98.)
                neighbor = (r, c)
                if cost >= costs.get(neighbor, np.inf):
                    continue
                costs[neighbor], previous[neighbor] = cost, current
                heuristic = np.hypot(r-target[0], c-target[1])
                heapq.heappush(queue, (cost+heuristic, neighbor))
        raise ValueError('No path through observed traversable space')
