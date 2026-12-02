"""Replay direct ToF ranges and wheel/IMU on a fixed-camera bmap1 recording."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix, diags, lil_matrix, vstack
from scipy.spatial.transform import Rotation

from ..planar_slam import occupancy_grid, relative, rotation, solve_scans, transform, voxel
from .geometry import session_geometry, tof_geometry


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


def save_cloud(path, poses, scans):
    xyz = voxel(np.concatenate([np.column_stack((transform(p, scan[:, :2]), scan[:, 2]))
                                 for p, scan in zip(poses, scans)]), .025)
    with path.open('w') as out:
        out.write(f'ply\nformat ascii 1.0\nelement vertex {len(xyz)}\n'
                  'property float x\nproperty float y\nproperty float z\nend_header\n')
        np.savetxt(out, xyz, fmt='%.5f')
    return xyz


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
    parser.add_argument('--scene', type=Path, help='Override the session calibration or demo scene')
    args = parser.parse_args()
    if args.refine_walls and not args.two_rows:
        parser.error('--refine-walls requires --two-rows')
    scene = session_geometry(args.session, args.scene)
    generate(args.session, scene, args.output, ten_hz=args.ten_hz, two_rows=args.two_rows,
             refine_walls=args.refine_walls)
