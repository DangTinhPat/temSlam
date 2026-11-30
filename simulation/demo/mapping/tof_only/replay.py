"""Replay direct ToF ranges and wheel/IMU on a fixed-camera bmap1 recording."""
import argparse
from dataclasses import dataclass
import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix, diags, lil_matrix, vstack
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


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


def combine_scan_rows(points, valid, origin):
    """Collapse adjacent ToF rows into one endpoint per observed column."""
    valid = valid & (points[..., 2] >= .10) & (points[..., 2] <= .45)
    distance = np.linalg.norm(points[..., :2] - origin[:2], axis=2)
    both = valid.all(axis=0)
    agree = both & (abs(distance[0]-distance[1]) <= .05)
    representative = points[np.argmin(np.where(valid, distance, np.inf), axis=0), np.arange(points.shape[1])].copy()
    representative[agree] = points[:, agree].mean(axis=0)
    return representative[valid.any(axis=0)], (int(agree.sum()), int((both & ~agree).sum()),
                                            int((valid.sum(axis=0) == 1).sum()))


def tof_geometry(scene):
    camera = ElementTree.parse(scene).find(".//camera[@name='tof_camera']")
    if camera is None:
        raise ValueError('Scene is missing the fixed ToF mount')
    mount = np.fromstring(camera.attrib['pos'], sep=' ')
    right, up = np.fromstring(camera.attrib['xyaxes'], sep=' ').reshape(2, 3)
    scale = np.tan(np.deg2rad(float(camera.attrib['fovy']) / 2))
    grid = (np.arange(8) * 2 + 1) / 8 - 1
    rays = -np.cross(right, up) + scale * (grid[None, :, None] * right - grid[:, None, None] * up)
    rays = rays.reshape(64, 3)
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    return mount, rays


def project_scan(sample, packet, mount, rays, two_rows):
    offset = np.array([packet['axle_body_x'], 0., packet['axle_body_z']])
    tilt = Rotation.from_euler('YX', [packet['pitch'], packet['roll']])
    ranges = sample[12:]
    valid = (ranges >= .02) & (ranges <= 4.)
    origin = tilt.apply(mount - offset) + [0., 0., packet['wheel_radius']]
    if two_rows:
        rows = slice(8, 24)
        zones = origin + tilt.apply(rays[rows] * ranges[rows, None])
        points, _ = combine_scan_rows(zones.reshape(2, 8, 3), valid[rows].reshape(2, 8), origin)
        return points, origin, offset, points
    hits = tilt.apply(mount - offset + rays[valid] * ranges[valid, None])
    hits[:, 2] += packet['wheel_radius']
    points = hits[(hits[:, 2] > .10) & (hits[:, 2] < .95)]
    return points, origin, offset, hits


def load_scans(session, scene, *, ten_hz=False, two_rows=False):
    mount, rays = tof_geometry(scene)
    odom = {round(row['time_s'], 6): row for row in
            map(json.loads, (session / 'odometry.jsonl').read_text().splitlines()) if 'time_s' in row}
    stamps, poses, scans, axle, origins, hits = [], [], [], [], [], []
    last_slot = -1
    for line in (session / 'sensors.log').read_text().splitlines():
        if not line.startswith('TOFMAP '):
            continue
        sample = np.fromstring(line[7:], sep=' ')
        if len(sample) != 76 or not np.isfinite(sample).all():
            raise ValueError('Expected a fixed-mount TOFMAP record with 64 ranges')
        t = sample[0]
        packet = odom[round(t, 6)]
        if not packet['valid']:
            continue
        if abs(sample[11]) > .001:
            raise ValueError('Replay requires a fixed ToF head')
        if stamps and t <= stamps[-1]:
            raise ValueError('Unordered ToF samples')
        slot = int(np.floor((t - (stamps[0] if stamps else t) + .001) * 10))
        if (ten_hz and slot <= last_slot) or (not ten_hz and stamps and t - stamps[-1] < .19):
            continue
        last_slot = slot
        points, origin, offset, returns = project_scan(sample, packet, mount, rays, two_rows)
        hits.append(returns)
        origins.append(origin)
        stamps.append(t)
        poses.append([packet['x'], packet['y'], packet['yaw']])
        scans.append(points)
        axle.append(offset)
    if len(stamps) < 20:
        raise ValueError('Insufficient synchronized ToF and odometry')
    return np.asarray(stamps), np.asarray(poses), scans, np.asarray(axle), np.asarray(origins), hits


def aligned_rays(session, trajectory, scene, *, ten_hz=False):
    t, _, _, _, sensor_origins, ranges = load_scans(session, scene, ten_hz=ten_hz)
    poses = np.loadtxt(trajectory, delimiter=',', skiprows=1)
    if (poses.shape != (len(t), 4) or not np.isfinite(poses).all()
            or not np.allclose(poses[:, 0], t, rtol=0., atol=1e-6)):
        raise ValueError('Pose history must cover every retained ToF scan in timestamp order')
    poses = poses[:, 1:]
    frames = np.repeat(np.arange(len(ranges)), [len(scan) for scan in ranges])
    hits = np.concatenate([np.column_stack((transform(p, scan[:, :2]), scan[:, 2]))
                           for p, scan in zip(poses, ranges)])
    sensor_origins[:, :2] = [transform(p, origin[:2]) for p, origin in zip(poses, sensor_origins)]
    return sensor_origins[frames], hits, frames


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


def graph(stamps, poses, scans, submaps):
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
            if abs(guess[2]) > .32 or np.linalg.norm(guess[:2]) > .36:
                continue
            match = align(submaps[j], submaps[i], guess)
            if not valid_loop(match, guess):
                continue
            backward = align(submaps[i], submaps[j], relative(poses[j], poses[i]))
            if not valid_loop(backward, relative(poses[j], poses[i])):
                continue
            inverse = relative(match.pose, np.zeros(3))
            if np.linalg.norm(backward.pose - inverse) < .065:
                candidates.append((max(match.rms, backward.rms), int(i), j, match))
    loops = []
    for _, i, j, match in sorted(candidates, key=lambda candidate: candidate[0]):
        if any(abs(length[a] - length[i]) < .4 and abs(length[b] - length[j]) < .4
               for a, b, _ in loops):
            continue
        loops.append((i, j, match))
    return edges, loops


def valid_loop(match, guess):
    # shortcut: close-by, same-heading revisits only; global search needs a stronger place descriptor.
    if not match or not match.full_rank or match.overlap < .65 or match.rms > .034:
        return False
    delta = match.pose - guess
    return np.linalg.norm(delta[:2]) < .16 and abs(delta[2]) < .14


def optimize(poses, edges):
    sparsity = lil_matrix((sum(len(info) for _, _, _, info in edges), (len(poses)-1)*3), dtype=bool)
    row = 0
    for i, j, _, info in edges:
        for index in (i, j):
            if index:
                sparsity[row:row+len(info), (index-1)*3:index*3] = True
        row += len(info)

    def residual(flat):
        trajectory = np.vstack((poses[0], flat.reshape(-1, 3)))
        return np.concatenate([info @ (relative(trajectory[i], trajectory[j]) - measured)
                               for i, j, measured, info in edges])

    result = least_squares(residual, poses[1:].ravel(), jac_sparsity=sparsity.tocsr(),
                           loss='soft_l1', ftol=1e-4, max_nfev=40)
    if not np.isfinite(result.x).all():
        raise RuntimeError('Pose graph returned nonfinite values')
    return np.vstack((poses[0], result.x.reshape(-1, 3))), bool(result.success)


def save_cloud(path, poses, scans):
    xyz = voxel(np.concatenate([np.column_stack((transform(p, scan[:, :2]), scan[:, 2]))
                                 for p, scan in zip(poses, scans)]), .025)
    with path.open('w') as out:
        out.write(f'ply\nformat ascii 1.0\nelement vertex {len(xyz)}\n'
                  'property float x\nproperty float y\nproperty float z\nend_header\n')
        np.savetxt(out, xyz, fmt='%.5f')
    return xyz


def occupancy_grid(poses, scans, origins, resolution=.05):
    """Create a 2D grid from endpoints and the sightlines before each hit."""
    starts = np.array([transform(p, o[:2]) for p, o in zip(poses, origins)])
    hits = [transform(p, scan[:, :2]) for p, scan in zip(poses, scans)]
    extents = np.concatenate([starts]+hits)
    origin = np.floor((extents.min(axis=0)-.25)/resolution)*resolution
    width, height = (np.ceil((extents.max(axis=0)-origin+.25)/resolution).astype(int)+1)
    occupied = np.zeros((height, width), dtype=np.int32)
    free = np.zeros_like(occupied)

    for start, endpoints in zip(starts, hits):
        integrate_grid(start, endpoints, origin, resolution, occupied, free)
    blockers = grid_values(occupied, free) == 100
    if blockers.any():
        # A beam that sees over or under an object cannot clear its 2D shadow.
        occupied.fill(0)
        free.fill(0)
        for start, endpoints in zip(starts, hits):
            integrate_grid(start, endpoints, origin, resolution, occupied, free, blockers=blockers)
    return grid_values(occupied, free), origin


def integrate_grid(start, endpoints, origin, resolution, occupied, free, *, blockers=None):
    if not len(endpoints):
        return
    height, width = occupied.shape

    def flat(points):
        x, y = np.floor((points-origin)/resolution).astype(int).T
        valid = (x >= 0) & (x < width) & (y >= 0) & (y < height)
        return np.unique(y[valid]*width+x[valid])

    seen = flat(endpoints)
    occupied.flat[seen] += 1
    rays = endpoints - start
    distance = np.linalg.norm(rays, axis=1)
    samples = np.arange(0., distance.max(), resolution/2)
    before_hit = samples[None, :] < distance[:, None]-max(.075, resolution)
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


def solve_scans(stamps, odom, scans):
    indices, blocks, submaps = make_submaps(odom, scans)
    keyframes = odom[indices]
    edges, loops = graph(stamps[indices], keyframes, blocks, submaps)
    local, local_converged = optimize(keyframes, edges)
    loop_edges = [(i, j, match.pose, match.information / .012) for i, j, match in loops]
    corrected, converged = optimize(keyframes, edges + loop_edges) if loops else (local, local_converged)
    poses = {'odom': odom, 'local': apply_correction(odom, indices, local),
             'loop': apply_correction(odom, indices, corrected)}
    return poses, indices, edges, loops, local_converged, converged


def observed_wall_lines(points):
    """Find long supported lines at arbitrary angles in the initial map."""
    cloud = voxel(points, .035)
    rng = np.random.default_rng(55)
    models = []
    while len(cloud) >= 120:
        pairs = rng.integers(len(cloud), size=(1024, 2))
        start = cloud[pairs[:, 0]]
        direction = cloud[pairs[:, 1]] - start
        length = np.linalg.norm(direction, axis=1)
        valid = length > 1.5
        if not valid.any():
            break
        direction = direction[valid] / length[valid, None]
        normals = direction[:, ::-1] * [-1, 1]
        offsets = np.sum(start[valid] * normals, axis=1)
        votes = np.concatenate([(abs(cloud @ normals[i:i+128].T - offsets[i:i+128]) < .045).sum(axis=0)
                                for i in range(0, len(normals), 128)])
        best = np.argmax(votes)
        if votes[best] < 55:
            break
        inliers = cloud[abs(cloud @ normals[best] - offsets[best]) < .045]
        center = inliers.mean(axis=0)
        _, _, axes = np.linalg.svd(inliers - center, full_matrices=False)
        tangent, normal = axes
        along = (inliers - center) @ tangent
        low, high = np.percentile(along, [2, 98])
        if high - low > 2.2 and np.unique(np.floor(along / .15)).size >= 15:
            models.append((center, tangent, normal, low, high))
        cloud = cloud[abs((cloud - center) @ normal) > .105]
    return models


def refine_wall_poses(poses, scans, indices, loops):
    """Use repeated wall observations to refine poses while retaining loop constraints."""
    if len(indices) < 2 or not any(len(scan) for scan in scans):
        return poses, 0
    offsets = np.concatenate([scan[:, :2] @ rotation(pose[2]).T for pose, scan in zip(poses, scans)])
    frames = np.repeat(np.arange(len(poses)), [len(scan) for scan in scans])
    points = offsets + poses[frames, :2]
    models = observed_wall_lines(points)
    normals = np.asarray([model[2] for model in models])
    if len(normals) < 2 or np.min(abs(normals @ normals.T)) > .97:
        return poses, 0
    distances = []
    for center, tangent, normal, low, high in models:
        along = (points - center) @ tangent
        within = (along >= low - .1) & (along <= high + .1)
        distances.append(np.where(within, abs((points - center) @ normal), np.inf))
    distances = np.column_stack(distances)
    nearest = np.argmin(distances, axis=1)
    first, second = np.partition(distances, 1, axis=1)[:, :2].T
    selected = np.flatnonzero((first < .10) & (second > 1.6 * first + .015))
    # Limit the influence of repeated hits while the robot is nearly stationary.
    bins = np.column_stack((nearest[selected], np.floor(poses[frames[selected], :2] / .06),
                            np.floor(offsets[selected] / .06)))
    selected = selected[np.unique(bins, axis=0, return_index=True)[1]]
    if len(selected) < 55:
        return poses, 0
    normals = normals[nearest[selected]]
    centers = np.asarray([model[0] for model in models])[nearest[selected]]
    target = np.sum((centers - points[selected]) * normals, axis=1)
    yaw_derivative = np.sum(offsets[selected, ::-1] * [-1, 1] * normals, axis=1)
    coefficients = np.column_stack((normals, yaw_derivative))
    frame = frames[selected]
    right = np.searchsorted(indices, frame, side='right').clip(1, len(indices)-1)
    left = right - 1
    rate = np.clip((frame - indices[left]) / (indices[right] - indices[left]), 0., 1.)
    columns = np.column_stack((3 * left[:, None] + np.arange(3), 3 * right[:, None] + np.arange(3)))
    weights = np.column_stack((coefficients * (1-rate[:, None]), coefficients * rate[:, None]))
    n = 3 * len(indices)
    hits = coo_matrix((weights.ravel(), (np.repeat(np.arange(len(frame)), 6), columns.ravel())),
                      shape=(len(frame), n)).tocsr()
    smooth = diags([-np.ones(n-3), np.ones(n-3)], [0, 3], shape=(n-3, n)) * 4.
    prior = diags(np.full(n, .35))
    closure = lil_matrix((3 * len(loops), n))
    for edge, (i, j, _) in enumerate(loops):
        row = 3 * edge
        closure[row:row+3, 3*i:3*i+3] = -np.eye(3)
        closure[row:row+3, 3*j:3*j+3] = np.eye(3)
        dx, dy = poses[indices[j], :2] - poses[indices[i], :2]
        closure[row, 3*i+2] = dy
        closure[row+1, 3*i+2] = -dx
    # Fix the first keyframe and solve only for small corrections to the existing graph.
    jac = vstack((hits, smooth, prior, 15. * closure), format='csr')[:, 3:]
    rhs = np.r_[target, np.zeros(jac.shape[0] - len(target))]
    fit = least_squares(lambda x: jac @ x - rhs, np.zeros(n-3), jac=lambda _: jac.copy(),
                        loss='soft_l1', f_scale=.018, max_nfev=50)
    if not fit.success or not np.isfinite(fit.x).all():
        return poses, 0
    changes = np.vstack((np.zeros(3), fit.x.reshape(-1, 3)))
    scale = max(1., np.linalg.norm(changes[:, :2], axis=1).max() / .18, abs(changes[:, 2]).max() / .07)
    changes /= scale
    correction = np.column_stack([np.interp(np.arange(len(poses)), indices, row) for row in changes.T])
    return poses + correction, len(models)


def generate(session, scene, out, *, ten_hz=False, two_rows=False, refine_walls=False):
    out.mkdir(parents=True, exist_ok=False)
    stamps, odom, scans, axle, origins, _ = load_scans(session, scene, ten_hz=ten_hz, two_rows=two_rows)
    poses, indices, edges, loops, local_converged, converged = solve_scans(stamps, odom, scans)
    walls = 0
    if two_rows and refine_walls and converged:
        poses['loop'], walls = refine_wall_poses(poses['loop'], scans, indices, loops)
    clouds = {name: save_cloud(out / f'{name}.ply', p, scans) for name, p in poses.items()}
    report = dict(session=session.name, scene=str(scene), sensors=['ToF 8x8', 'wheel encoder', 'IMU'],
                  sample_hz=float((len(stamps) - 1) / np.ptp(stamps)),
                  scans=len(stamps), keyframes=len(indices), odometry_edges=len(indices)-1,
                  local_edges=len(edges)-len(indices)+1, optimizer_converged=converged,
                  local_optimizer_converged=local_converged,
                  loops=[dict(nodes=[i, j], timestamps_s=stamps[indices[[i, j]]].tolist(),
                              overlap=match.overlap, rms_m=match.rms, transform=match.pose.tolist())
                         for i, j, match in loops])
    if two_rows:
        grid, origin = occupancy_grid(poses['loop'], scans, origins)
        np.savez_compressed(out/'occupancy.npz', data=grid, origin=origin, resolution=.05)
        report.update(rows_from_top=[2, 3], row_agreement_m=.05, wall_refinement_lines=walls,
                      endpoints_per_scan=float(np.mean([len(scan) for scan in scans])),
                      occupied_cells=int(np.count_nonzero(grid == 100)), free_cells=int(np.count_nonzero(grid == 0)))
    for name, p in poses.items():
        np.savetxt(out / f'{name}.csv', np.column_stack((stamps,p)), delimiter=',',
                   header='timestamp_s,x_m,y_m,yaw_rad', comments='')
    if (session / 'live_capture.jsonl').exists():
        report.update(evaluate(session, out, stamps, poses, axle, clouds, indices, loops))
    (out / 'metrics.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'{out}: {len(stamps)} ToF scans, {len(loops)} loop edges')


def apply_correction(odom, indices, optimized):
    yaw_delta = np.unwrap(optimized[:, 2] - odom[indices, 2])
    shift = optimized[:, :2] - np.array([rotation(a) @ p[:2] for a, p in zip(yaw_delta, odom[indices])])
    frames = np.arange(len(odom))
    shift = np.column_stack([np.interp(frames, indices, shift[:, dim]) for dim in (0, 1)])
    yaw = np.interp(frames, indices, yaw_delta)
    return np.column_stack((np.array([rotation(a) @ p[:2] for a, p in zip(yaw, odom)]) + shift,
                            odom[:, 2] + yaw))


def evaluate(session, out, stamps, poses, axle, clouds, indices, loops):
    """Ground truth enters here, after both trajectories and all loop edges are frozen."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    capture = list(map(json.loads, (session / 'live_capture.jsonl').read_text().splitlines()))
    times = np.array([float(row['t']) for row in capture])
    upper = np.searchsorted(times, stamps).clip(1, len(times)-1)
    nearest = np.where(abs(times[upper-1]-stamps) < abs(times[upper]-stamps), upper-1, upper)
    # CAPTURE logs use six significant digits, reaching 10 ms resolution after 1000 s.
    if np.any(abs(times[nearest]-stamps) > .006):
        raise ValueError('Missing synchronized reference capture for evaluation')
    rows = [capture[i] for i in nearest]
    orientation = Rotation.from_quat([[float(r[k]) for k in ('qx', 'qy', 'qz', 'qw')] for r in rows])
    xy = np.array([[float(r['x']), float(r['y'])] for r in rows]) + orientation.apply(axle)[:, :2]
    yaw = orientation.as_euler('ZYX')[:, 0]
    truth = np.column_stack((xy, yaw))
    fig, axes = plt.subplots(1, 3, figsize=(12, 5), sharex=True, sharey=True, layout='constrained')
    scores = {}
    for panel, (name, path) in zip(axes, poses.items()):
        turn = yaw[0] - path[0, 2]
        shift = xy[0] - rotation(turn) @ path[0, :2]
        estimate = transform(np.r_[shift, turn], path[:, :2])
        error = np.linalg.norm(estimate - xy, axis=1)
        last_heading_error = np.rad2deg(relative(truth[-1], np.r_[estimate[-1], path[-1, 2]+turn])[2])
        points = transform(np.r_[shift, turn], clouds[name][:, :2])
        walls = {}
        for label, axis, plane in [('north',1,2.5),('south',1,-2.5),('left',0,-2.46),('right',0,2.46)]:
            band = points[(abs(points[:, axis]-plane)<.14) & (abs(points[:, 1-axis])<2.1)]
            walls[label] = len(np.unique(np.floor((band[:, 1-axis]+2.1)/.15)))
        scores[name] = dict(xy_rmse_m=float(np.sqrt(np.mean(error**2))), end_xy_m=float(error[-1]),
                            end_yaw_deg=float(abs(last_heading_error)), occupied_wall_bins=walls)
        panel.scatter(*points.T, s=.6, color='#267785', rasterized=True)
        panel.plot(*xy.T, '--', linewidth=1, color='#606060')
        panel.plot(*estimate.T, linewidth=1, color='#aa4a27')
        panel.set(title={'odom':'Odom thuần','local':'ToF + khớp cục bộ','loop':'ToF + pose graph'}[name],
                  aspect='equal', xlabel='X (m)')
    axes[0].set_ylabel('Y (m)')
    fig.savefig(out / 'comparison.png', dpi=150)
    reference_edges = []
    for i, j, match in loops:
        measured = relative(truth[indices[i]], truth[indices[j]])
        error = relative(measured, match.pose)
        reference_edges.append(dict(nodes=[i, j], axle_gap_m=float(np.linalg.norm(measured[:2])),
                                    heading_gap_deg=float(abs(np.rad2deg(measured[2]))),
                                    edge_xy_error_m=float(np.linalg.norm(error[:2])),
                                    edge_yaw_error_deg=float(abs(np.rad2deg(error[2])))))
    return dict(reference=scores, loop_reference=reference_edges)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--10hz', dest='ten_hz', action='store_true', help='Keep one scan per 100 ms slot')
    parser.add_argument('--two-rows', action='store_true', help='Fuse rows 2 and 3 into a 2D scan and occupancy grid')
    parser.add_argument('--refine-walls', action='store_true', help='Refine the final two-row map using observed walls')
    parser.add_argument('--scene', type=Path, default=Path(__file__).resolve().parents[3] /
                        'scenarios/bmap1_demo_fixed_camera.xml')
    args = parser.parse_args()
    if args.refine_walls and not args.two_rows:
        parser.error('--refine-walls requires --two-rows')
    generate(args.session, args.scene, args.output, ten_hz=args.ten_hz, two_rows=args.two_rows,
             refine_walls=args.refine_walls)
