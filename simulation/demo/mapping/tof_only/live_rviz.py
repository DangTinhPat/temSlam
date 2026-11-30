"""Publish the incremental two-row ToF map, then the finalized replay if available."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
import json
import multiprocessing
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.executors import ExternalShutdownException
from visualization_msgs.msg import Marker

from replay import grid_values, integrate_grid, occupancy_grid, project_scan, solve_scans, tof_geometry, transform


def optimize_preview(stamps, poses, scans, origins):
    if (np.linalg.norm(poses[:, :2]-poses[0, :2], axis=1).max() <= .13
            and abs(poses[:, 2]-poses[0, 2]).max() <= .14):
        return None
    path, indices, edges, loops, _, converged = solve_scans(stamps, poses, scans)
    if not converged or (len(edges) == len(indices)-1 and not loops):
        return None
    corrected = path['loop']
    grid, origin = occupancy_grid(corrected, scans, origins)
    return grid, origin, corrected, len(loops)


def complete_lines(stream):
    while True:
        offset = stream.tell()
        line = stream.readline()
        if not line.endswith('\n'):
            stream.seek(offset)
            return
        yield offset, line


def display(session, result=None):
    root = Path(__file__).resolve().parents[4]
    route = json.loads((session/'scan_route.json').read_text())
    mount, rays = tof_geometry(root / route['scene'])
    resolution = .05
    origin = np.array([-6.4, -6.4])
    occupied = np.zeros((256, 256), dtype=np.int32)
    free = np.zeros_like(occupied)
    queued = {}
    trajectory = []
    poses, scans, origins, stamps = [], [], [], []
    pending = preview = None
    last_request = 0.
    requested_samples = 0
    first_time = None
    last_slot = -1
    last_raw_time = -1.
    updated_at = 0.
    final = None
    status = session/'tof_2d_live_status.json' if result is None else result/'rviz_status.json'
    result = result or session/'tof_2d_final'
    rclpy.init()
    node = rclpy.create_node('bmap1_tof_2d_live')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    grid_pub = node.create_publisher(OccupancyGrid, '/tof_2d/map', qos)
    path_pub = node.create_publisher(Marker, '/tof_2d/path', qos)
    with ExitStack() as files:
        raw = files.enter_context((session/'sensors.log').open())
        odometry = files.enter_context((session/'odometry.jsonl').open())
        worker = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'))
        files.callback(worker.shutdown, wait=False, cancel_futures=True)

        def tick():
            nonlocal first_time, last_slot, last_raw_time, updated_at, final
            nonlocal pending, preview, last_request, requested_samples
            if final is None and (result/'metrics.json').is_file():
                with np.load(result/'occupancy.npz', allow_pickle=False) as data:
                    final = (data['data'], data['origin'])
                trajectory[:] = np.loadtxt(result/'loop.csv', delimiter=',', skiprows=1)[:, 1:3].tolist()
                node.get_logger().info('Publishing finalized ToF map after pose graph optimization.')
            if final is None:
                for _, line in complete_lines(raw):
                    if line.startswith('TOFMAP '):
                        sample = np.fromstring(line[7:], sep=' ')
                        if len(sample) == 76 and np.isfinite(sample).all():
                            last_raw_time = round(float(sample[0]), 6)
                            queued[last_raw_time] = sample
                for offset, line in complete_lines(odometry):
                    packet = json.loads(line)
                    if 'time_s' not in packet:
                        continue
                    t = packet['time_s']
                    if round(t, 6) > last_raw_time:
                        odometry.seek(offset)
                        break
                    sample = queued.pop(round(t, 6), None)
                    if not packet['valid'] or sample is None or abs(sample[11]) > .001:
                        continue
                    if first_time is None:
                        first_time = t
                    slot = int(np.floor((t-first_time+.001)*10))
                    if slot <= last_slot:
                        continue
                    last_slot, updated_at = slot, t
                    points, start, _, _ = project_scan(sample, packet, mount, rays, True)
                    pose = [packet['x'], packet['y'], packet['yaw']]
                    if preview is None:
                        integrate_grid(transform(pose, start[:2]), transform(pose, points[:, :2]),
                                       origin, resolution, occupied, free)
                    poses.append(pose)
                    scans.append(points)
                    origins.append(start)
                    stamps.append(t)
                    trajectory.append(pose[:2])
                if len(queued) > 90:
                    cutoff = sorted(queued)[-90]
                    for t in list(queued):
                        if t < cutoff:
                            del queued[t]
                if pending is not None and pending.done():
                    try:
                        candidate = pending.result()
                        if candidate is not None:
                            preview = candidate
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        node.get_logger().warning(f'ToF preview rejected: {exc}')
                    finally:
                        pending = None
                now = monotonic()
                if (pending is None and len(poses) >= 100 and len(poses)-requested_samples >= 30
                        and now-last_request >= 6.):
                    pending = worker.submit(optimize_preview, np.array(stamps), np.array(poses),
                                            scans.copy(), np.asarray(origins))
                    last_request, requested_samples = now, len(poses)
            displayed_path = trajectory
            if final is not None:
                grid, lower = final
            elif preview is not None:
                grid, lower, corrected, _ = preview
                displayed_path = corrected[:, :2]
            else:
                grid, lower = grid_values(occupied, free), origin
            stamp = node.get_clock().now().to_msg()
            msg = OccupancyGrid()
            msg.header.frame_id = 'map'
            msg.header.stamp = stamp
            msg.info.resolution = resolution
            msg.info.height, msg.info.width = grid.shape
            msg.info.origin.position.x, msg.info.origin.position.y = map(float, lower)
            msg.info.origin.orientation.w = 1.
            msg.data = grid.ravel().tolist()
            grid_pub.publish(msg)
            path = Marker()
            path.header = msg.header
            path.ns = 'tof_path'
            path.type = Marker.LINE_STRIP
            path.pose.orientation.w = 1.
            path.scale.x = .025
            path.color.r, path.color.g, path.color.b, path.color.a = .91, .40, .18, 1.
            path.points = [Point(x=float(x), y=float(y), z=.04) for x,y in displayed_path[::3]]
            path_pub.publish(path)
            temporary = status.with_suffix('.tmp')
            temporary.write_text(json.dumps(dict(sensor_time_s=updated_at, samples=len(trajectory),
                                                occupied=int((grid == 100).sum()), final=final is not None,
                                                published_samples=len(displayed_path),
                                                pose_source=('final' if final is not None else
                                                             'scan_graph' if preview is not None else 'odom'),
                                                preview_loop_edges=0 if preview is None else preview[3])))
            temporary.replace(status)

        node.create_timer(.5, tick)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('--result', type=Path, help='Show this completed replay in RViz')
    args = parser.parse_args()
    if args.result is not None and not all(
            (args.result / name).is_file() for name in ('metrics.json', 'occupancy.npz', 'loop.csv')):
        parser.error('--result must contain metrics.json, occupancy.npz and loop.csv')
    display(args.session, args.result)
