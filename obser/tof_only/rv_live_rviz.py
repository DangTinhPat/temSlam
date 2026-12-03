"""Display live synchronized RV encoder/IMU/ToF data and robot TF in RViz."""
import argparse
import json
from pathlib import Path
import socket
import subprocess
import tempfile
import time
from xml.etree import ElementTree

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from ..planar_slam import grid_values, integrate_grid, transform
from .geometry import tof_geometry
from .range_filter import RangeFilter
from .replay import project_scan
from .rv_pose_sync import PoseSync, esp_sample


def set_quat(msg, rotation):
    msg.x, msg.y, msg.z, msg.w = map(float, rotation.as_quat())


def tf(stamp, parent, child, translation, rotation):
    msg = TransformStamped(header=Header(frame_id=parent, stamp=stamp), child_frame_id=child)
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, translation)
    set_quat(msg.transform.rotation, rotation)
    return msg


def sensor_frames(stream, radius):
    sync, filt = PoseSync(), RangeFilter()
    for line in stream:
        if line.startswith(b'F2,'):
            fields = line.split(b',')
            if len(fields) != 195:
                continue
            try:
                data = np.array(fields[1:], dtype=np.int64)
            except ValueError:
                continue
            stamp = data[1]
            ranges = filt.update(stamp, data[2:66], data[66:130], data[130:194])
            sync.tof(stamp/1000, ranges)
        elif line.startswith(b'E1,'):
            try:
                motion = esp_sample(line, radius)
            except (ValueError, KeyError, IndexError):
                continue
            yield from sync.motion(motion)


def run_session(args, node, cloud_pub, map_pub, odom_pub, broadcaster, mount, rays):
    origin, resolution = np.array([-4.5, -4.5]), .05
    occupied = np.zeros((180, 180), dtype=np.int32)
    free = np.zeros_like(occupied)
    axle = np.array([args.axle_x, 0., args.axle_z])
    floor_to_axle = np.array([0., 0., args.radius])
    with (tempfile.TemporaryDirectory(prefix='rb-tof-live-') as directory,
          socket.create_connection((args.host, args.port), timeout=3) as sock,
          sock.makefile('rb') as stream,
          subprocess.Popen([args.mapper, directory], stdin=subprocess.PIPE) as mapper):
        try:
            file = Path(directory)/'odometry.jsonl'
            deadline = time.monotonic()+1
            while not file.exists() and mapper.poll() is None and time.monotonic()<deadline:
                time.sleep(.005)
            count, last_map = 0, -float('inf')
            previous_pose = None
            last_stamp = -1
            # Convert the RV's monotonic time into the laptop ROS clock using the
            # shortest observed transport/buffering delay. Pairing itself uses RV time.
            clock_offset = None
            with file.open() as odometry:
                for stamp, ranges, motion in sensor_frames(stream, args.radius):
                    if not rclpy.ok():
                        break
                    receipt = node.get_clock().now().nanoseconds
                    sample_ns = round(stamp * 1e9)
                    newest_offset = receipt - sample_ns
                    clock_offset = newest_offset if clock_offset is None else min(clock_offset, newest_offset)
                    ros_ns = max(last_stamp + 1, sample_ns + clock_offset)
                    last_stamp = ros_ns
                    when = rclpy.time.Time(nanoseconds=ros_ns).to_msg()
                    record = np.r_[stamp, 1, motion, args.axle_x, args.axle_z, args.radius, args.track, 0, ranges]
                    fields = [str(stamp), '1', *map(str, record[2:])]
                    mapper.stdin.write(('TOFMAP ' + ' '.join(fields) + '\n').encode())
                    mapper.stdin.flush()
                    deadline = time.monotonic()+.35
                    while not (line := odometry.readline()) and time.monotonic()<deadline and mapper.poll() is None:
                        time.sleep(.001)
                    if not line:
                        raise RuntimeError('Mapper did not return odometry')
                    packet = json.loads(line)
                    if not packet['valid']:
                        previous_pose = None
                        continue
                    xyz, start, _, _ = project_scan(record, packet, mount, rays, True)
                    pose = np.array([packet['x'], packet['y'], packet['yaw']])
                    tilt = Rotation.from_euler('YX', [packet['pitch'], packet['roll']])
                    heading = Rotation.from_euler('z', pose[2])
                    frame = Header(frame_id='odom', stamp=when)
                    broadcaster.sendTransform([
                        tf(when, 'odom', 'base_footprint', (*pose[:2], 0.), heading),
                        tf(when, 'base_footprint', 'base_link', floor_to_axle-tilt.apply(axle), tilt),
                    ])
                    odom = Odometry(header=frame, child_frame_id='base_footprint')
                    odom.pose.pose.position.x, odom.pose.pose.position.y = map(float, pose[:2])
                    set_quat(odom.pose.pose.orientation, heading)
                    cov = np.zeros((6, 6))
                    cov[np.ix_([0,1,5], [0,1,5])] = np.array(packet['covariance']).reshape(3, 3)
                    cov[2,2] = cov[3,3] = cov[4,4] = 1e3
                    odom.pose.covariance = cov.ravel().tolist()
                    if previous_pose is not None:
                        previous_stamp, previous = previous_pose
                        local = heading.inv().apply([*(pose[:2]-previous[:2]), 0.]) / (stamp-previous_stamp)
                        odom.twist.twist.linear.x, odom.twist.twist.linear.y = map(float, local[:2])
                        odom.twist.twist.angular.z = float((pose[2]-previous[2])/(stamp-previous_stamp))
                    previous_pose = stamp, pose
                    odom_pub.publish(odom)
                    endpoints = transform(pose, xyz[:, :2])
                    cloud = PointCloud2(header=frame, height=1, width=len(xyz),
                                        point_step=12, row_step=12*len(xyz), is_dense=True)
                    cloud.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                                    for i,k in enumerate('xyz')]
                    cloud.data = np.c_[endpoints, xyz[:,2]].astype('<f4').tobytes()
                    cloud_pub.publish(cloud)
                    integrate_grid(transform(pose, start[:2]), endpoints, origin, resolution, occupied, free)
                    count += 1
                    if stamp-last_map >= .4:
                        last_map = stamp
                        grid = grid_values(occupied, free)
                        msg = OccupancyGrid(header=frame)
                        msg.info.resolution = resolution
                        msg.info.height, msg.info.width = grid.shape
                        msg.info.origin.position.x, msg.info.origin.position.y = map(float, origin)
                        msg.info.origin.orientation.w = 1.
                        msg.data = grid.ravel().tolist()
                        map_pub.publish(msg)
                        print(f'frames={count} t_rv={stamp:.3f} pose={pose.tolist()} '
                              f'points={len(xyz)} occupied={int((grid == 100).sum())}', flush=True)
        finally:
            mapper.stdin.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', required=True)
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--mapper', required=True)
    parser.add_argument('--calibration', required=True, type=Path)
    for field in ('axle-x', 'axle-z', 'radius', 'track'):
        parser.add_argument('--'+field, required=True, type=float)
    args = parser.parse_args()
    mount, rays = tof_geometry(args.calibration)
    camera = ElementTree.parse(args.calibration).find(".//camera[@name='tof_camera']")
    right, up = np.fromstring(camera.get('xyaxes'), sep=' ').reshape(2, 3)
    sensor_rotation = Rotation.from_matrix(np.column_stack((-np.cross(right, up), -right, up)))
    rclpy.init()
    node = rclpy.create_node('rb_real_tof_odometry')
    cloud_pub = node.create_publisher(PointCloud2, '/tof_2d/points', 5)
    map_pub = node.create_publisher(OccupancyGrid, '/tof_2d/map',
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    broadcaster = TransformBroadcaster(node)
    static = StaticTransformBroadcaster(node)
    static.sendTransform(tf(node.get_clock().now().to_msg(), 'base_link', 'tof_link', mount, sensor_rotation))
    try:
        while rclpy.ok():
            try:
                run_session(args, node, cloud_pub, map_pub, odom_pub, broadcaster, mount, rays)
            except (OSError, RuntimeError) as exc:
                node.get_logger().warning(f'Live session restarting: {exc}')
            time.sleep(.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
