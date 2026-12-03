"""Temporal filter for hardware VL53L8CX range frames."""

from collections import deque
from statistics import median

import numpy as np


class RangeFilter:
    """Filter each zone in time. Return metres, with zero for invalid zones."""

    def __init__(self, max_sigma_mm=40):
        self.max_sigma_mm = max_sigma_mm
        self.history = deque(maxlen=5)
        self.last_stamp_ms = None

    def update(self, stamp_ms, distances_mm, statuses, sigma_mm):
        if self.last_stamp_ms is not None and not 0 < stamp_ms - self.last_stamp_ms <= 250:
            self.history.clear()
        self.last_stamp_ms = stamp_ms
        valid = ((statuses == 5) & (sigma_mm <= self.max_sigma_mm) &
                 (distances_mm >= 20) & (distances_mm <= 4000))
        self.history.append(np.where(valid, distances_mm, 0))
        ranges_m = np.zeros_like(distances_mm, dtype=float)
        for zone in np.flatnonzero(valid):
            values = [frame[zone] for frame in self.history if frame[zone] > 0]
            if len(values) >= 3:
                ranges_m[zone] = median(values) / 1000
        return ranges_m
