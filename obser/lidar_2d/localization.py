"""Pose tracking on a fixed map from LiDAR scans and wheel/IMU odometry."""
import numpy as np

from .replay import load_scans
from ..planar_slam import align, relative, transform, voxel


def map_reference(capture, trajectory):
    stamps, _, endpoints, masks = load_scans(capture)
    path = np.loadtxt(trajectory, delimiter=',', skiprows=1, ndmin=2)
    if (path.shape != (len(stamps), 4) or not np.isfinite(path).all()
            or not np.allclose(path[:, 0], stamps, atol=1e-6, rtol=0.)):
        raise ValueError('LiDAR scans and optimized map poses must cover the same timestamps')
    points = np.concatenate([transform(path[i, 1:], endpoints[i][masks[i]])
                             for i in range(0, len(stamps), 8)])
    # Space the reference points so ICP estimates normals across the noisy wall band.
    return path[0], voxel(points, .08)


class ScanLocalizer:
    def __init__(self, reference, hint):
        self.reference = reference
        self.odom = None
        self.reset(hint)

    def reset(self, hint):
        self.pose = np.asarray(hint, dtype=float).copy()
        self.matched_at = -np.inf

    def update(self, stamp, odom, scan):
        if self.odom is not None:
            delta = relative(self.odom, odom)
            heading = self.pose[2] + delta[2]
            self.pose = np.r_[transform(self.pose, delta[:2]), np.arctan2(np.sin(heading), np.cos(heading))]
        self.odom = odom
        fit = align(scan, self.reference, self.pose)
        if fit and fit.full_rank and fit.overlap >= .55 and fit.rms <= .04:
            correction = relative(self.pose, fit.pose)
            if np.linalg.norm(correction[:2]) <= .16 and abs(correction[2]) <= .14:
                self.pose = fit.pose
                self.matched_at = stamp
        return self.pose

    def localized(self, stamp):
        return bool(-.09 <= stamp - self.matched_at <= .7)
