"""Link repeatedly observed ToF returns into planar contours."""
import argparse
from pathlib import Path

import numpy as np

from .geometry import session_geometry
from .replay import aligned_rays


def repeated_cells(points, frames, cell):
    cells = np.floor(points / cell).astype(int)
    _, labels = np.unique(cells, axis=0, return_inverse=True)
    observations = np.unique(np.column_stack((labels, frames)), axis=0)
    count = np.bincount(observations[:, 0])
    points_per_cell = np.bincount(labels)
    centroid = np.column_stack([np.bincount(labels, weights=v) / points_per_cell for v in points.T])
    return centroid[count >= 2]


def free_crossings(center, tangent, origins, hits, frames, height):
    """Return where rays crossed a line before hitting a surface behind it."""
    normal = np.array([-tangent[1], tangent[0]])
    a = (origins[:, :2] - center) @ normal
    b = (hits[:, :2] - center) @ normal
    crossed = (a * b < 0) & (abs(b) > .10)
    weight = a[crossed] / (a[crossed] - b[crossed])
    points = origins[crossed] + weight[:, None] * (hits[crossed] - origins[crossed])
    use = (points[:, 2] >= height[0]) & (points[:, 2] <= height[1])
    return (points[use, :2] - center) @ tangent, frames[crossed][use]


def observed_open(crossings, low, high):
    positions, frames = crossings
    inside = (positions > low + .015) & (positions < high - .015)
    return len(np.unique(frames[inside])) >= 3


def connect_corners(segments, origins, hits, frames, limit, height):
    directions = segments[:, 1] - segments[:, 0]
    lengths = np.linalg.norm(directions, axis=1)
    tangents = directions / lengths[:, None]
    candidates = []
    for i, (a, u) in enumerate(zip(segments[:, 0], tangents)):
        for j in range(i + 1, len(segments)):
            b, v = segments[j, 0], tangents[j]
            if abs(u @ v) > .35:
                continue
            s, t = np.linalg.solve(np.column_stack((u, -v)), b - a)
            ii, jj = int(s > lengths[i] / 2), int(t > lengths[j] / 2)
            ends = (ii * lengths[i], jj * lengths[j])
            error = max(abs(s - ends[0]), abs(t - ends[1]))
            if error <= limit:
                candidates.append((error, i, j, ii, jj, s, t, ends))
    output = segments.copy()
    assigned = set()
    for _, i, j, ii, jj, s, t, ends in sorted(candidates):
        if (i, ii) in assigned or (j, jj) in assigned:
            continue
        if any(observed_open(free_crossings(segments[k, 0], tangents[k], origins, hits, frames, height),
                             *sorted((coord, end)))
               for k, coord, end in ((i, s, ends[0]), (j, t, ends[1]))):
            continue
        output[i, ii] = output[j, jj] = segments[i, 0] + s * tangents[i]
        assigned.update(((i, ii), (j, jj)))
    return output


def link_segments(points, origins, hits, frames, *, max_gap=.16, height=(.10, .65)):
    """Fit ordered line pieces and preserve gaps supported by independent rays."""
    rng = np.random.default_rng(0)
    segments = []
    thickness = .043
    while len(points) >= 6:
        starts, ends = points[rng.integers(len(points), size=(2, 320))]
        vectors = ends - starts
        length = np.linalg.norm(vectors, axis=1)
        keep = length >= .18
        if not np.any(keep):
            break
        normals = vectors[keep][:, [1, 0]] * [-1, 1] / length[keep, None]
        distance = abs(points @ normals.T - np.sum(starts[keep] * normals, axis=1))
        inliers = distance <= thickness
        band = inliers[:, np.argmax(inliers.sum(axis=0))]
        if band.sum() < 6:
            break
        support = points[band]
        center = support.mean(axis=0)
        _, _, axes = np.linalg.svd(support - center, full_matrices=False)
        tangent, normal = axes
        if np.dot(tangent, [1, .001]) < 0:
            tangent = -tangent
        band = abs((points - center) @ normal) <= thickness
        if not np.any(band):
            break
        coords = np.sort((points[band] - center) @ tangent)
        crossings = free_crossings(center, tangent, origins, hits, frames, height)
        gaps = np.diff(coords)
        split_at = list(np.flatnonzero(gaps > max_gap) + 1)
        for i in np.flatnonzero((gaps > .045) & (gaps <= max_gap)):
            if observed_open(crossings, coords[i], coords[i+1]):
                split_at.append(i+1)
        for run in np.split(coords, sorted(split_at)):
            if len(run) >= 4 and run[-1] - run[0] >= .13:
                segments.append(center + run[[0, -1], None] * tangent)
        points = points[~band]
    return connect_corners(np.asarray(segments).reshape(-1, 2, 2), origins, hits, frames,
                           min(.085, max_gap), height)


def generate(session, trajectory, scene, output, height, max_gap, *, ten_hz=False):
    origins, hits, frames = aligned_rays(session, trajectory, scene, ten_hz=ten_hz)
    keep = (hits[:, 2] >= height[0]) & (hits[:, 2] <= height[1])
    points = repeated_cells(hits[keep, :2], frames[keep], .04)
    segments = link_segments(points, origins, hits, frames, max_gap=max_gap, height=height)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('w') as stream:
        np.savetxt(stream, segments.reshape(-1, 4), delimiter=',',
                   header='x1_m,y1_m,x2_m,y2_m', comments='')
    print(f'{len(points)} repeatedly observed cells; {len(segments)} segments; {output}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--scene', type=Path, help='Override the session calibration or demo scene')
    parser.add_argument('--height', type=float, nargs=2, default=(.10, .65), metavar=('LOW_M', 'HIGH_M'))
    parser.add_argument('--max-gap', type=float, default=.16, metavar='METRES')
    parser.add_argument('--10hz', dest='ten_hz', action='store_true', help='Use the same 10 Hz selection as replay')
    args = parser.parse_args()
    if not (0 <= args.height[0] < args.height[1] and 0 < args.max_gap < np.inf):
        parser.error('Expected an ordered nonnegative height interval and a positive gap limit')
    scene = session_geometry(args.session, args.scene)
    generate(args.session, args.trajectory, scene, args.output, args.height, args.max_gap, ten_hz=args.ten_hz)
