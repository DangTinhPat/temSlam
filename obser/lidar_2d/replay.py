"""Build a 2D map from synchronized LiDAR and wheel/IMU odometry."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from ..planar_slam import occupancy_grid, solve_scans

BEAMS = 360
RESOLUTION = .05
ANGLES = np.arange(BEAMS) * (2 * np.pi / BEAMS)
DIRECTIONS = np.column_stack((np.cos(ANGLES), np.sin(ANGLES)))


def project_scan(ranges, max_range):
    """Project valid returns and clear sightlines in the leveled axle frame."""
    hits = (ranges > 0.) & (ranges < max_range)
    usable = hits | (ranges == -1.)
    distances = np.where(hits, ranges, max_range)
    return DIRECTIONS[usable] * distances[usable, None], hits[usable]


def parse_scan(line):
    if not line.startswith('LIDAR2D '):
        raise ValueError('Expected a LIDAR2D record')
    record = np.asarray(line.split()[1:], dtype=float)
    if (record.shape != (5 + BEAMS,) or not np.isfinite(record).all() or record[4] <= 0.
            or ((record[5:] < 0.) & (record[5:] != -1.)).any()
            or (record[5:] >= record[4]).any() or record[0] < 0.):
        raise ValueError('Invalid LIDAR2D ranges, odometry or timestamp')
    return record[0], record[1:4], record[4], record[5:]


def load_scans(path):
    stamps, odom, endpoints, masks = [], [], [], []
    with path.open() as stream:
        for number, line in enumerate(stream, 1):
            if line.rstrip() == 'MAPRESET' and stamps:
                raise ValueError('LiDAR capture contains a simulator reset. Record one run at a time.')
            if not line.startswith('LIDAR2D '):
                continue
            try:
                stamp, pose, max_range, ranges = parse_scan(line)
            except ValueError as exc:
                raise ValueError(f'Invalid LiDAR record at line {number}') from exc
            if stamps and stamp <= stamps[-1]:
                raise ValueError(f'Unordered LiDAR record at line {number}')
            points, hit_mask = project_scan(ranges, max_range)
            stamps.append(stamp)
            odom.append(pose)
            endpoints.append(points)
            masks.append(hit_mask)
    if len(stamps) < 2 or not any(mask.any() for mask in masks):
        raise ValueError('Capture needs at least two synchronized scans and at least one LiDAR return')
    return np.asarray(stamps), np.asarray(odom), endpoints, masks


def export_map(output, grid, origin, poses):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    np.savez_compressed(output / 'occupancy.npz', data=grid, origin=origin, resolution=RESOLUTION)
    pixels = np.where(grid == 100, 0, np.where(grid == 0, 254, 205)).astype(np.uint8)
    height, width = grid.shape
    (output / 'map.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels[::-1].tobytes())
    (output / 'map.yaml').write_text(
        f'image: map.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
        f'origin: [{origin[0]:.6f}, {origin[1]:.6f}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')

    x, y = origin
    fig, ax = plt.subplots(figsize=(10, 6), layout='constrained')
    ax.imshow(pixels, cmap='gray', vmin=0, vmax=255, origin='lower', interpolation='nearest',
              extent=(x, x+width*RESOLUTION, y, y+height*RESOLUTION))
    ax.plot(*poses[:, :2].T, color='tab:orange', linewidth=1., label='SLAM trajectory')
    ax.set(title='2D LiDAR · 360°', xlabel='X (m)', ylabel='Y (m)')
    ax.legend(loc='upper right')
    fig.savefig(output / 'map.png', dpi=140)
    plt.close(fig)


def generate(capture, output):
    start = perf_counter()
    stamps, odom, endpoints, masks = load_scans(capture)
    scans = [points[mask] for points, mask in zip(endpoints, masks)]
    poses, indices, edges, loops, local_converged, converged = solve_scans(
        stamps, odom, scans, full_circle=True)
    # Use about 3.3 Hz for ray tracing and retain every pose-graph keyframe.
    mapping_frames = np.unique(np.r_[np.arange(0, len(stamps), 3), indices, len(stamps)-1])
    grid, origin = occupancy_grid(poses['loop'][mapping_frames],
                                  [endpoints[i] for i in mapping_frames], np.zeros((len(mapping_frames), 2)),
                                  RESOLUTION, hit_masks=[masks[i] for i in mapping_frames])
    output.mkdir(parents=True, exist_ok=False)
    export_map(output, grid, origin, poses['loop'])
    for name, path in poses.items():
        np.savetxt(output / f'{name}.csv', np.column_stack((stamps, path)), delimiter=',',
                   header='timestamp_s,x_m,y_m,yaw_rad', comments='')
    metrics = dict(scans=len(stamps), sample_hz=(len(stamps)-1) / np.ptp(stamps),
                   rays_per_scan=BEAMS, keyframes=len(indices), local_edges=len(edges)-len(indices)+1,
                   loop_edges=[dict(nodes=[i, j], timestamps_s=stamps[indices[[i, j]]].tolist(),
                                    overlap=match.overlap, rms_m=match.rms) for i, j, match in loops],
                   optimizer_converged=converged, local_optimizer_converged=local_converged,
                   occupied_cells=int(np.count_nonzero(grid == 100)), free_cells=int(np.count_nonzero(grid == 0)),
                   replay_seconds=perf_counter()-start)
    (output / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
    print(f'{output}: {len(stamps)} LiDAR scans, {len(loops)} loop edges')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path, help='Path to lidar.log')
    parser.add_argument('output', type=Path, help='New directory for the map and trajectories')
    args = parser.parse_args()
    generate(args.capture, args.output)
