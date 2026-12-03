import numpy as np

from obser.tof_only.range_filter import RangeFilter


def test_temporal_median_suppresses_isolated_spike_and_accepts_persistent_step():
    filt = RangeFilter()
    good = np.full(64, 5)
    sigma = np.full(64, 2)

    def update(stamp, mm):
        return filt.update(stamp, np.full(64, mm), good, sigma)[0]

    assert update(0, 500) == 0
    assert update(67, 500) == 0
    assert update(134, 500) == .5
    assert update(201, 1800) == .5
    assert update(268, 500) == .5
    assert update(335, 800) == .5
    assert update(402, 800) == .8
    assert update(469, 800) == .8


def test_invalid_zone_is_not_held_and_history_expires_after_gap():
    filt = RangeFilter()
    ranges = np.full(64, 500)
    good = np.full(64, 5)
    sigma = np.full(64, 2)
    for stamp in (0, 67, 134):
        filt.update(stamp, ranges, good, sigma)

    good[0] = 255
    sigma[1] = 41
    actual = filt.update(201, ranges, good, sigma)
    np.testing.assert_array_equal(actual[:3], [0, 0, .5])
    assert not filt.update(600, ranges, good, sigma).any()
