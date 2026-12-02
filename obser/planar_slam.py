"""Shared planar scan matching, pose graph and occupancy mapping."""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial import cKDTree


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def transform(pose, points):
    return points @ rotation(pose[2]).T + pose[:2]


def relative(origin, pose):
    angle = pose[2] - origin[2]
    return np.r_[rotation(origin[2]).T @ (pose[:2] - origin[:2]),
                 np.arctan2(np.sin(angle), np.cos(angle))]


def voxel(points, size):
    return points[np.sort(np.unique(np.floor(points / size), axis=0, return_index=True)[1])]


@dataclass
class Match:
    pose: np.ndarray
    information: np.ndarray
    overlap: float
    rms: float
    full_rank: bool


def align(source, target, initial):
    """Robust point-to-line ICP with a rank test in metres and radians."""
    if min(len(source), len(target)) < 30:
        return None
    tree = cKDTree(target)
    distances, neighbours = tree.query(target, k=8)
    patch = target[neighbours] - target[neighbours].mean(axis=1, keepdims=True)
    eigenvalues, axes = np.linalg.eigh(patch.transpose(0, 2, 1) @ patch)
    normals = axes[:, :, 0]
    planar = (eigenvalues[:, 0] < .18 * eigenvalues[:, 1]) & (distances[:, -1] < .35)
    pose = initial.copy()
    for _ in range(18):
        points = transform(pose, source)
        distance, index = tree.query(points)
        keep = (distance < .15) & planar[index]
        if keep.sum() < 24:
            return None
        n = normals[index[keep]]
        residual = np.sum(n * (points[keep] - target[index[keep]]), axis=1)
        lever = points[keep] - pose[:2]
        jac = np.column_stack((n, n[:, 1] * lever[:, 0] - n[:, 0] * lever[:, 1]))
        weight = np.sqrt(np.minimum(1., .035 / np.maximum(abs(residual), 1e-8)))
        weighted = jac * weight[:, None]
        _, values, axes = np.linalg.svd(weighted, full_matrices=False)
        observed = values > .10 * values[0]
        delta = -axes[observed].T @ ((weighted @ axes[observed].T).T @ (weight * residual)
                                      / values[observed]**2)
        pose += delta
        if np.linalg.norm(delta) < .0008:
            break
    return Match(pose, values[observed, None] * axes[observed] / np.sqrt(keep.sum()),
                 float(keep.mean()), float(np.sqrt(np.mean(residual**2))), bool(observed.all()))


def make_submaps(poses, scans):
    groups = [[0]]
    for i in range(1, len(poses)):
        movement = relative(poses[groups[-1][0]], poses[i])
        if np.linalg.norm(movement[:2]) > .13 or abs(movement[2]) > .14:
            groups.append([])
        groups[-1].append(i)
    anchors = [group[len(group) // 2] for group in groups]
    world = [transform(pose, scan[:, :2]) for pose, scan in zip(poses, scans)]
    submaps, scans_by_group = [], []
    for i, idx in enumerate(anchors):
        own = np.concatenate([world[j] for j in groups[i]])
        scans_by_group.append(voxel((own - poses[idx, :2]) @ rotation(poses[idx, 2]), .032))
        nearby = groups[max(0, i - 1):i + 2]
        points = np.concatenate([world[j] for group in nearby for j in group])
        submaps.append(voxel((points - poses[idx, :2]) @ rotation(poses[idx, 2]), .032))
    return np.asarray(anchors), scans_by_group, submaps


def graph(stamps, poses, scans, submaps, *, full_circle=False):
    length = np.r_[0., np.cumsum(np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1))]
    edges = []
    candidates = []
    for j in range(1, len(poses)):
        prediction = relative(poses[j - 1], poses[j])
        edges.append((j - 1, j, prediction, np.diag([1/.035, 1/.035, 1/.043])))
        local = align(scans[j], scans[j - 1], prediction)
        if local and local.overlap > .48 and local.rms < .05 and np.linalg.norm(local.pose - prediction) < .12:
            edges.append((j - 1, j, local.pose, local.information / .026))
        possible = np.flatnonzero((length[j] - length[:j] > 5.)
                                  & (stamps[j] - stamps[:j] > 35.)
                                  & (np.linalg.norm(poses[:j, :2] - poses[j, :2], axis=1) < .45))
        for i in possible:
            guess = relative(poses[i], poses[j])
            if (not full_circle and abs(guess[2]) > .32) or np.linalg.norm(guess[:2]) > .36:
                continue
            match = align(submaps[j], submaps[i], guess)
            if not valid_loop(match, guess):
                continue
            backward = align(submaps[i], submaps[j], relative(poses[j], poses[i]))
            if not valid_loop(backward, relative(poses[j], poses[i])):
                continue
            inverse = relative(match.pose, np.zeros(3))
            if np.linalg.norm(relative(inverse, backward.pose)) < .065:
                candidates.append((max(match.rms, backward.rms), int(i), j, match))
    loops = []
    for _, i, j, match in sorted(candidates, key=lambda candidate: candidate[0]):
        if any(abs(length[a] - length[i]) < .4 and abs(length[b] - length[j]) < .4
               for a, b, _ in loops):
            continue
        loops.append((i, j, match))
    return edges, loops


def valid_loop(match, guess):
    # shortcut: odometry seeds nearby revisits; global search needs a stronger place descriptor.
    if not match or not match.full_rank or match.overlap < .65 or match.rms > .034:
        return False
    delta = match.pose - guess
    return np.linalg.norm(delta[:2]) < .16 and abs(delta[2]) < .14


def optimize(poses, edges):
    if len(poses) == 1:
        return poses.copy(), True
    sparsity = lil_matrix((sum(len(info) for _, _, _, info in edges), (len(poses)-1)*3), dtype=bool)
    row = 0
    for i, j, _, info in edges:
        for index in (i, j):
            if index:
                sparsity[row:row+len(info), (index-1)*3:index*3] = True
        row += len(info)

    def residual(flat):
        trajectory = np.vstack((poses[0], flat.reshape(-1, 3)))
        errors = np.array([relative(trajectory[i], trajectory[j]) - measured
                           for i, j, measured, _ in edges])
        errors[:, 2] = (errors[:, 2] + np.pi) % (2*np.pi) - np.pi
        return np.concatenate([info @ error for (_, _, _, info), error in zip(edges, errors)])

    result = least_squares(residual, poses[1:].ravel(), jac_sparsity=sparsity.tocsr(),
                           loss='soft_l1', ftol=1e-4, max_nfev=40)
    if not np.isfinite(result.x).all():
        raise RuntimeError('Pose graph returned nonfinite values')
    return np.vstack((poses[0], result.x.reshape(-1, 3))), bool(result.success)


def occupancy_grid(poses, scans, origins, resolution=.05, *, hit_masks=None):
    """Create a 2D grid from returns and sightlines, including rays with no return."""
    starts = np.array([transform(p, o[:2]) for p, o in zip(poses, origins)])
    hits = [transform(p, scan[:, :2]) for p, scan in zip(poses, scans)]
    extents = np.concatenate([starts]+hits)
    origin = np.floor((extents.min(axis=0)-.25)/resolution)*resolution
    width, height = (np.ceil((extents.max(axis=0)-origin+.25)/resolution).astype(int)+1)
    occupied = np.zeros((height, width), dtype=np.int32)
    free = np.zeros_like(occupied)

    masks = [None] * len(hits) if hit_masks is None else hit_masks
    for start, endpoints, mask in zip(starts, hits, masks):
        integrate_grid(start, endpoints, origin, resolution, occupied, free, hit_mask=mask)
    blockers = grid_values(occupied, free) == 100
    if blockers.any():
        # A beam that sees over or under an object cannot clear its 2D shadow.
        occupied.fill(0)
        free.fill(0)
        for start, endpoints, mask in zip(starts, hits, masks):
            integrate_grid(start, endpoints, origin, resolution, occupied, free, blockers=blockers, hit_mask=mask)
    return grid_values(occupied, free), origin


def integrate_grid(start, endpoints, origin, resolution, occupied, free, *, blockers=None, hit_mask=None):
    if not len(endpoints):
        return
    height, width = occupied.shape

    def flat(points):
        x, y = np.floor((points-origin)/resolution).astype(int).T
        valid = (x >= 0) & (x < width) & (y >= 0) & (y < height)
        return np.unique(y[valid]*width+x[valid])

    seen = flat(endpoints if hit_mask is None else endpoints[hit_mask])
    occupied.flat[seen] += 1
    rays = endpoints - start
    distance = np.linalg.norm(rays, axis=1)
    samples = np.arange(0., distance.max(), resolution/2)
    margin = max(.075, resolution)
    minimum = distance - (margin if hit_mask is None else margin * hit_mask)
    before_hit = samples[None, :] < minimum[:, None]
    fraction = samples[None, :] / np.maximum(distance[:, None], 1e-8)
    trace = start + fraction[..., None]*rays[:, None, :]
    if blockers is not None:
        cells = np.floor((trace-origin)/resolution).astype(int)
        x, y = cells[..., 0], cells[..., 1]
        in_grid = (x >= 0) & (x < width) & (y >= 0) & (y < height)
        blocked = np.zeros_like(before_hit)
        blocked[in_grid] = blockers[y[in_grid], x[in_grid]]
        before_hit &= ~np.maximum.accumulate(blocked, axis=1)
    empty = np.setdiff1d(flat(trace[before_hit]), seen, assume_unique=True)
    free.flat[empty] += 1


def grid_values(occupied, free):
    grid = np.full(occupied.shape, -1, dtype=np.int8)
    grid[(free >= 2) & (free > 3*occupied)] = 0
    grid[(occupied >= 2) & (3*occupied >= free)] = 100
    return grid


def solve_scans(stamps, odom, scans, *, full_circle=False):
    indices, blocks, submaps = make_submaps(odom, scans)
    keyframes = odom[indices]
    edges, loops = graph(stamps[indices], keyframes, blocks, submaps, full_circle=full_circle)
    local, local_converged = optimize(keyframes, edges)
    loop_edges = [(i, j, match.pose, match.information / .012) for i, j, match in loops]
    corrected, converged = optimize(keyframes, edges + loop_edges) if loops else (local, local_converged)
    poses = {'odom': odom, 'local': apply_correction(odom, indices, local),
             'loop': apply_correction(odom, indices, corrected)}
    return poses, indices, edges, loops, local_converged, converged


def apply_correction(odom, indices, optimized):
    yaw_delta = np.unwrap(optimized[:, 2] - odom[indices, 2])
    shift = optimized[:, :2] - np.array([rotation(a) @ p[:2] for a, p in zip(yaw_delta, odom[indices])])
    frames = np.arange(len(odom))
    shift = np.column_stack([np.interp(frames, indices, shift[:, dim]) for dim in (0, 1)])
    yaw = np.interp(frames, indices, yaw_delta)
    return np.column_stack((np.array([rotation(a) @ p[:2] for a, p in zip(yaw, odom)]) + shift,
                            odom[:, 2] + yaw))
