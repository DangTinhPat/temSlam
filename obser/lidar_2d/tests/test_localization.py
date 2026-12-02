import numpy as np

from obser.lidar_2d.localization import ScanLocalizer
from obser.planar_slam import relative, transform


def test_lidar_localization_corrects_the_hint_and_requires_recent_map_matches():
    line = np.linspace(-1.5, 1.5, 120)
    walls = np.vstack((np.column_stack((line, np.full_like(line, 1.5))),
                       np.column_stack((np.full_like(line, 1.5), line))))
    actual = np.array([.35, -.25, .3])
    scan = transform(relative(actual, np.zeros(3)), walls)
    localizer = ScanLocalizer(walls, actual + [.06, -.07, .04])

    pose = localizer.update(np.float64(1.), np.zeros(3), scan)
    np.testing.assert_allclose(pose, actual, atol=.01)
    assert localizer.localized(1.) is True

    predicted = localizer.update(1.2, np.array([.1, 0., 0.]), np.empty((0, 2)))
    np.testing.assert_allclose(predicted[:2], transform(actual, [.1, 0.]), atol=.01)
    assert localizer.localized(1.2)
    assert localizer.localized(2.) is False
