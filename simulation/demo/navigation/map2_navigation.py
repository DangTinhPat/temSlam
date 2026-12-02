"""Drive the MuJoCo robot on a saved ToF or LiDAR map using RViz tools."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from scipy.ndimage import binary_dilation, distance_transform_edt
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from dwa import DWANavigator, FORWARD_ACCEL_M_S2
from navigation_grid import NavigationGrid, SOFT_MARGIN_M
from path_follower import Navigator, _angle

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT/'simulation/demo/live'), str(ROOT)]
from backend import NativeBackend, apply_door_npcs
from obser.lidar_2d.localization import ScanLocalizer, map_reference
from obser.lidar_2d.replay import ANGLES, parse_scan, project_scan as project_lidar
from obser.tof_only.replay import project_scan, tof_geometry

ACTIVE = ('planning', 'driving', 'aligning', 'waiting')


def load_map(directory, meta=None, *, soft_margin_m=SOFT_MARGIN_M):
    if meta is None:
        meta = json.loads((directory/'metadata.json').read_text())
    alignment = np.asarray(meta['sim_to_map'], dtype=float)
    if alignment.shape != (3,) or not np.isfinite(alignment).all():
        raise ValueError('Expected a finite simulator-to-map transform')
    with np.load(directory/'occupancy.npz', allow_pickle=False) as data:
        cells = data['data']
        if not np.isin(cells, [-1, 0, 100]).all():
            raise ValueError('Unexpected occupancy values')
        grid = NavigationGrid(np.where(cells == 100, 1, cells), data['origin'], float(data['resolution']),
                              soft_margin_m=soft_margin_m)
    return grid, meta


def transform_xy(pose, xy):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(xy) @ np.array([[c, s], [-s, c]]) + [x, y]


def read_pose(message):
    if message.header.frame_id != 'map':
        raise ValueError('Choose a pose in the map frame')
    p = message.pose.pose if isinstance(message, PoseWithCovarianceStamped) else message.pose
    q = np.array([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
    xy = np.array([p.position.x, p.position.y])
    if not np.isfinite(xy).all() or not np.isclose(np.linalg.norm(q), 1., atol=.001) or np.any(abs(q[:2])>.001):
        raise ValueError('Invalid planar pose')
    return np.r_[xy, 2*math.atan2(q[2], q[3])]


def pose_message(stamp, pose):
    msg = PoseStamped()
    msg.header.frame_id, msg.header.stamp = 'map', stamp
    msg.pose.position.x, msg.pose.position.y = map(float, pose[:2])
    yaw = float(pose[2])
    msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    return msg


def map_message(stamp, data, origin, resolution, height=0.):
    msg = OccupancyGrid()
    msg.header.frame_id, msg.header.stamp = 'map', stamp
    msg.info.resolution = resolution
    msg.info.height, msg.info.width = data.shape
    msg.info.origin.position.x, msg.info.origin.position.y = map(float, origin)
    msg.info.origin.position.z = height
    msg.info.origin.orientation.w = 1.
    msg.data = data.ravel().tolist()
    return msg


def local_prediction_markers(stamp, rollout, yaw):
    line, endpoint = Marker(), Marker()
    for index, marker in enumerate((line, endpoint)):
        marker.header.frame_id, marker.header.stamp = 'map', stamp
        marker.ns, marker.id = 'dwa_prediction', index
        marker.action = Marker.DELETE
        marker.pose.orientation.w = 1.
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = .54, .14, .79, 1.
    if len(rollout):
        height = .18
        x, y = rollout[-1]
        endpoint.action = Marker.ADD
        endpoint.pose = pose_message(stamp, [x, y, yaw]).pose
        endpoint.pose.position.z = height
        if np.linalg.norm(rollout[-1]-rollout[0]) >= .005:
            line.type, line.action = Marker.LINE_STRIP, Marker.ADD
            line.scale.x = .047
            line.points = [Point(x=float(x), y=float(y), z=height) for x, y in rollout]
            endpoint.type = Marker.SPHERE
            endpoint.scale.x = endpoint.scale.y = endpoint.scale.z = .085
        else:
            endpoint.type = Marker.ARROW
            endpoint.scale.x, endpoint.scale.y, endpoint.scale.z = .16, .055, .045
    return MarkerArray(markers=[line, endpoint])


def local_candidate_markers(stamp, paths, valid):
    paths, valid = np.asarray(paths), np.asarray(valid, dtype=bool)
    if len(paths):
        # Show two speed samples per steering rate when the window has 36 candidates.
        stride = math.ceil(len(paths)/18)
        paths, valid = paths[stride-1::stride], valid[stride-1::stride]
        visible = np.linalg.norm(paths[:, -1]-paths[:, 0], axis=1) >= .015
    array = MarkerArray()
    for index, (accepted, color) in enumerate(((True, (.16, .48, .73, .76)),
                                               (False, (.34, .36, .40, .44)))):
        marker = Marker()
        marker.header.frame_id, marker.header.stamp = 'map', stamp
        marker.ns, marker.id, marker.type = 'dwa_candidates', index, Marker.LINE_LIST
        marker.pose.orientation.w = 1.
        marker.scale.x = .015
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        if len(paths):
            curves = paths[visible & (valid == accepted)]
            segments = np.stack((curves[:, :-1], curves[:, 1:]), axis=2).reshape(-1, 2)
            marker.points = [Point(x=float(x), y=float(y), z=.16) for x, y in segments]
        marker.action = Marker.ADD if marker.points else Marker.DELETE
        array.markers.append(marker)
    return array


def cost_markers(stamp, costs, origin, resolution, *, local=False):
    """Draw only cost bands, leaving the underlying map visible."""
    markers = MarkerArray()
    bands = [(low, min(low+15, 100), .30+.65*(low+7)/100) for low in range(1, 100, 15)]
    if local:
        bands.append((100, 101, .98))
    for index, (low, high, opacity) in enumerate(bands):
        rows, cols = np.nonzero((costs >= low) & (costs < high))
        marker = Marker()
        marker.header.frame_id, marker.header.stamp = 'map', stamp
        marker.id, marker.type, marker.action = index, Marker.CUBE_LIST, Marker.ADD
        if not len(rows):
            marker.action = Marker.DELETE
            markers.markers.append(marker)
            continue
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = resolution
        marker.scale.z = .004
        marker.color.r, marker.color.g, marker.color.b = (.78, .015, .035) if local else (.92, .035, .065)
        marker.color.a = opacity
        height = .033 if local else .019
        marker.points = [Point(x=float(origin[0]+(col+.5)*resolution),
                               y=float(origin[1]+(row+.5)*resolution), z=height)
                         for row, col in zip(rows, cols)]
        markers.markers.append(marker)
    return markers


class SimulationPose:
    """Mirror native generalized coordinates to obtain axle pose and contact checks."""

    def __init__(self, scene, alignment):
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self.alignment = alignment
        self.wheels = [self.model.body(side + '_wheel').id for side in ('left', 'right')]
        self.joints = {prefix + key: self.model.joint(side + '_' + name).qposadr.item()
                       for side, prefix in [('left', 'l'), ('right', 'r')]
                       for name, key in [('hip', 'h'), ('knee', 'k'), ('wheel', 'w')]}
        self.obstacles = {i for i in range(self.model.ngeom)
                          if (self.model.geom_bodyid[i] == 0 or self.model.geom(i).name.startswith('npc_'))
                          and self.model.geom(i).name != 'ground' and self.model.geom_contype[i] != 0}

    def sample(self, view):
        self.data.qpos[:7] = [float(view[k]) for k in ('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz')]
        for key, address in self.joints.items():
            self.data.qpos[address] = float(view[key])
        apply_door_npcs(self.model, self.data, view)
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_collision(self.model, self.data)
        touches = {self.model.geom(i).name for c in self.data.contact[:self.data.ncon]
                   for i in (c.geom1, c.geom2) if i in self.obstacles}
        xy = self.data.xpos[self.wheels, :2].mean(axis=0)
        w, x, y, z = self.data.qpos[3:7]
        yaw = Rotation.from_quat([x, y, z, w]).as_euler('ZYX')[0]
        return np.r_[transform_xy(self.alignment, xy), _angle(yaw+self.alignment[2])], sorted(touches)


def load_lidar_map(directory):
    session = directory.parent
    route = json.loads((session/'scan_route.json').read_text())
    first, reference = map_reference(session/'lidar.log', directory/'loop.csv')
    stamp, hint = first[0], first[1:]
    with (session/'live_capture.jsonl').open() as stream:
        snapshot = min(map(json.loads, stream), key=lambda row: abs(float(row['t'])-stamp))
    if abs(float(snapshot['t'])-stamp) > .002:
        raise ValueError('LiDAR map is missing the synchronized simulator frame for its origin')
    # Used to display simulated NPCs and compare poses, independently of LiDAR localization.
    truth, _ = SimulationPose(ROOT/route['scene'], [0., 0., 0.]).sample(snapshot)
    yaw = _angle(hint[2]-truth[2])
    meta = dict(scene=route['scene'], sim_to_map=np.r_[hint[:2]-transform_xy([0., 0., yaw], truth[:2]), yaw])
    grid, meta = load_map(directory, meta, soft_margin_m=.10)
    return grid, meta, ScanLocalizer(reference, hint)


class NavigationNode(Node):
    def __init__(self, backend, scene, grid, metadata, controller='dwa', *, localizer=None):
        super().__init__('map2_mujoco_navigation')
        self.backend = backend
        self.grid = grid
        self.navigator = DWANavigator(grid, lidar_360=localizer is not None) if controller == 'dwa' else Navigator(grid)
        self.controller = controller
        self.localizer = localizer
        self.sensor = 'LiDAR' if localizer else 'ToF'
        self.sim = SimulationPose(scene, metadata['sim_to_map'])
        if localizer is None:
            self.mount, self.rays = tof_geometry(scene)
        self.pose = None
        self.reference_pose = None
        self.trail = []
        self.now = None
        self.ready = self.standup = self.lowered = False
        self.contacts = set()
        self.status = 'Waiting for MuJoCo to balance'
        self.last_publish = 0.
        self.obstacles = np.empty((0, 2))
        self.sensor_stamp = -math.inf
        self.last_scan = None
        self.previous_hits = np.zeros_like(grid.cells, dtype=bool)
        self.confirmed_hits = self.previous_hits.copy()
        self.static_edges = distance_transform_edt(grid.cells != 1)*grid.resolution <= .10
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        def publish_type(typ, topic):
            return self.create_publisher(typ, '/rb_navigation/'+topic, qos)
        self.map_pub = publish_type(OccupancyGrid, 'map')
        self.cost_pub = publish_type(OccupancyGrid, 'global_costmap')
        self.local_pub = publish_type(OccupancyGrid, 'local_costmap')
        self.clearance_pub = publish_type(MarkerArray, 'clearance_overlay')
        self.live_overlay_pub = publish_type(MarkerArray, 'lidar_overlay' if localizer else 'tof_overlay')
        if localizer:
            self.scan_pub = publish_type(LaserScan, 'scan')
        self.npc_pub = publish_type(MarkerArray, 'sim_door_npcs')
        self.plan_pub = publish_type(RosPath, 'plan')
        self.local_plan_pub = publish_type(RosPath, 'local_plan')
        self.detour_pub = publish_type(RosPath, 'local_detour')
        self.local_prediction_pub = publish_type(MarkerArray, 'local_prediction')
        self.candidates_pub = (publish_type(MarkerArray, 'local_candidates')
                               if localizer and controller == 'dwa' else None)
        self.trail_pub = publish_type(RosPath, 'trajectory')
        self.pose_pub = publish_type(PoseStamped, 'pose')
        self.state_pub = publish_type(String, 'state')
        self.tf = TransformBroadcaster(self)
        self.create_subscription(PoseStamped, '/rb_navigation/goal_pose', self.goal, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/rb_navigation/initialpose', self.initial, 10)
        self.create_subscription(PointStamped, '/rb_navigation/stop', lambda _: self.stop(), 10)
        stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(map_message(stamp, np.where(grid.cells == 1, 100, grid.cells), grid.origin, grid.resolution))
        self.cost_pub.publish(map_message(stamp, grid.costs, grid.origin, grid.resolution, .02))
        self.clearance_pub.publish(cost_markers(stamp, grid.costs, grid.origin, grid.resolution))
        self.create_timer(.025, self.tick)
        self.create_timer(.05, self.publish_local_preview)

    def stop(self):
        self.navigator.cancel()
        self.backend.command_stop()
        self.status = 'Stopped'

    def initial(self, msg):
        self.stop()
        try:
            pose = read_pose(msg)
            if self.localizer:
                self.localizer.reset(pose)
                self.pose, self.ready = None, False
                self.trail = []
                self.clear_scan()
                self.status = 'Waiting for LiDAR to confirm the pose estimate'
                return
            if self.pose is None or np.linalg.norm(pose[:2]-self.pose[:2])>.15 or abs(_angle(pose[2]-self.pose[2]))>.4:
                raise ValueError('Pose Estimate must match the current MuJoCo pose')
            self.trail = [self.pose.copy()]
            self.status = 'Simulation pose confirmed'
        except ValueError as exc:
            self.status = str(exc)

    def goal(self, msg):
        try:
            target = read_pose(msg)
            if not self.ready or self.pose is None:
                raise ValueError(f'Controller or {self.sensor} pose is not ready')
            self.backend.command_stop()
            result = self.navigator.set_goal(self.pose[:2], target[:2], float(target[2]))
            self.trail = [self.pose.copy()]
            self.status = result['reason'] or result['state']
        except ValueError as exc:
            self.stop()
            self.status = str(exc)
        self.get_logger().info(self.status)

    def read_tof(self):
        packet = self.backend.tof_sample
        if not packet or packet is self.last_scan:
            return
        self.last_scan = packet
        sample = np.fromstring(packet, sep=' ')
        if (sample.shape != (76,) or not np.isfinite(sample).all()
                or sample[1] != 1 or abs(sample[11])>.001):
            self.clear_scan()
            return
        pose = dict(zip(('pitch','roll','axle_body_x','axle_body_z','wheel_radius'), sample[5:10]))
        hits, *_ = project_scan(sample, pose, self.mount, self.rays, False)
        self.update_obstacles(sample[0], hits[(hits[:,2] >= .04) & (hits[:,2] <= .27), :2])

    def read_lidar(self):
        packet = self.backend.lidar_sample
        if not packet or packet is self.last_scan:
            return
        try:
            stamp, odometry, max_range, ranges = parse_scan(packet)
        except ValueError:
            self.last_scan = packet
            self.clear_scan()
            return
        if stamp > self.now + .09:
            return
        self.last_scan = packet
        if stamp <= self.sensor_stamp or stamp < self.now - .24:
            return
        endpoints, mask = project_lidar(ranges, max_range)
        hits = endpoints[mask]
        self.pose = self.localizer.update(stamp, odometry, hits)
        self.update_obstacles(stamp, hits)
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = 'base_link', self.get_clock().now().to_msg()
        scan.angle_min, scan.angle_max, scan.angle_increment = float(ANGLES[0]), float(ANGLES[-1]), float(ANGLES[1])
        scan.scan_time, scan.range_min, scan.range_max = .1, .05, float(max_range)
        scan.ranges = np.where(ranges == -1., np.inf, np.where(ranges == 0., np.nan, ranges)).tolist()
        self.scan_pub.publish(scan)

    def clear_scan(self):
        self.sensor_stamp = -math.inf
        self.obstacles = np.empty((0, 2))
        self.previous_hits.fill(False)
        self.confirmed_hits.fill(False)

    def update_obstacles(self, stamp, points):
        self.obstacles = points
        # Anchor each return in the map once, instead of moving old rays with the robot.
        current = np.zeros_like(self.previous_hits)
        if -.09 <= self.now-stamp <= .24:
            xy = transform_xy(self.pose, points)
            ij = np.floor((xy-self.grid.origin)/self.grid.resolution).astype(int)
            bounds = ((ij >= 0) & (ij < np.array(current.shape[::-1]))).all(axis=1)
            current[ij[bounds,1],ij[bounds,0]] = True
            current &= ~self.static_edges
        continuity = 0 < stamp-self.sensor_stamp <= .24
        neighbours = np.ones((3, 3), dtype=bool) if self.localizer else None
        self.confirmed_hits = (current & binary_dilation(self.previous_hits, structure=neighbours)
                               if continuity else np.zeros_like(current))
        self.previous_hits = current
        self.sensor_stamp = float(stamp)

    def tick(self):
        self.backend.drain()
        wall = time.monotonic()
        view = self.backend.view
        telemetry = self.backend.telemetry
        if not self.backend.running:
            raise RuntimeError('MuJoCo runner exited')
        if view:
            now = float(view['t'])
            if not self.standup and now>=9:
                self.backend.command_standup()
                self.standup = True
            settled = telemetry.get('mode')=='Balancing' and telemetry.get('height_settled')=='1'
            if settled and not self.lowered:
                self.backend.command_height(.14305)
                self.lowered = True
            live = wall-self.backend.view_received_monotonic_s<.3 and wall-self.backend.telemetry_received_monotonic_s<.3
            controller_ready = (live and settled and self.lowered and telemetry.get('drive_ready')=='1'
                                and abs(float(view['body_height'])-.14305)<.007)
            if self.now != now:
                dt = now-self.now if self.now is not None else .025
                self.now = now
                self.reference_pose, contacts = self.sim.sample(view)
                self.contacts.update(contacts)
                if self.localizer:
                    self.read_lidar()
                else:
                    self.pose = self.reference_pose
                    self.read_tof()
                self.ready = controller_ready and (not self.localizer or self.localizer.localized(now))
                if self.navigator.state in ACTIVE:
                    if contacts or not self.ready:
                        self.stop()
                        self.status = ('Simulator contact: '+', '.join(contacts) if contacts
                                       else 'LiDAR localization lost' if controller_ready else 'Controller not ready')
                    elif dt>0.:
                        self.follow(now,dt)
            if not controller_ready and self.navigator.state in ACTIVE:
                self.stop()
            if not controller_ready:
                self.ready = False
        if wall-self.last_publish>=.12:
            self.last_publish=wall
            self.publish_state()

    def follow(self, now, dt):
        fresh = -.09<=now-self.sensor_stamp<=.24
        if self.localizer and (dt > .3 or not fresh):
            self.backend.command_stop()
            reason = 'Waiting for a fresh LiDAR scan' if not fresh else 'Paused after a delayed control update'
            self.status = self.navigator.pause(reason)['reason']
            return
        ahead = self.obstacles
        danger = bool(((ahead[:,0]>.01)&(ahead[:,0]<.28)&(abs(ahead[:,1])<.19)).any())
        moving_forward = self.navigator.state == 'driving' or self.navigator.v > .005
        guard = dict(clear=fresh, stamp=now, reason=f'{self.sensor} stale sample')
        if self.controller == 'dwa':
            row, col = np.nonzero(self.previous_hits)
            points = self.grid.origin+(np.column_stack((col,row))+.5)*self.grid.resolution
            if self.localizer:
                # A hit within the stopping envelope takes effect on its first scan.
                speed = self.navigator.v
                stopping_range = self.grid.clearance_m + .10*speed + speed**2/(2*FORWARD_ACCEL_M_S2)
                near = np.linalg.norm(points-self.pose[:2], axis=1) <= stopping_range
                points = points[self.confirmed_hits[row,col] | near]
            guard.update(points=points, danger=danger)
        elif danger and moving_forward:
            guard.update(clear=False, reason=f'{self.sensor} obstacle')
        measured = dict(xy=self.pose[:2], yaw=self.pose[2], stamp=now, usable=True, uncertainty_m=0.)
        dt = .025 if self.navigator.state=='planning' else dt
        result = self.navigator.update(measured,now,guard,dt)
        if result['state']=='waiting':
            self.backend.command_stop()
        elif result['state'] in ACTIVE:
            self.backend.send(f"DRIVE {result['v']:.7g} {result['w']:.7g} .45")
        else:
            self.backend.command_stop()
            self.get_logger().info(result['reason'] or result['state'])
        if not self.trail or np.linalg.norm(self.pose[:2]-self.trail[-1][:2])>.015:
            self.trail.append(self.pose.copy())
        self.status=result['reason'] or result['state']

    def publish_state(self):
        pose = None if self.pose is None else self.pose.tolist()
        self.state_pub.publish(String(data=json.dumps(dict(
            state=self.navigator.state, status=self.status, ready=self.ready, pose=pose,
            goal=self.navigator.goal, contacts=sorted(self.contacts), sim_time=self.now,
            controller=self.controller, sensor=self.sensor, commanded_speed_m_s=self.navigator.v,
            lidar_localized=bool(self.localizer and self.localizer.localized(self.now)),
            pose_error_m=float(np.linalg.norm(self.pose[:2]-self.reference_pose[:2]))
            if pose is not None and self.localizer else None))))
        if pose is None:
            return
        stamp = self.get_clock().now().to_msg()
        current = pose_message(stamp, pose)
        self.pose_pub.publish(current)
        tf=TransformStamped()
        tf.header=current.header
        tf.child_frame_id='base_link'
        tf.transform.translation.x,tf.transform.translation.y=map(float,pose[:2])
        tf.transform.rotation=current.pose.orientation
        self.tf.sendTransform(tf)
        npcs = MarkerArray()
        for index, (name, color) in enumerate((
                ('npc_west', (.87, .44, .15)), ('npc_east', (.25, .50, .78)))):
            view = self.backend.view
            if name+'_x' not in view:
                continue
            xy = [float(view[name+'_x']), float(view[name+'_y'])]
            geom = self.sim.model.geom(name+'_collision')
            diameter = float(2*geom.size[0])
            height = float(2*(geom.size[0]+geom.size[1]))
            marker = Marker()
            marker.header = current.header
            marker.ns, marker.id, marker.type = 'door_npcs', index, Marker.CYLINDER
            marker.pose = pose_message(stamp, [*transform_xy(self.sim.alignment, xy), 0.]).pose
            marker.pose.position.z = float(geom.pos[2])
            marker.scale.x = marker.scale.y = diameter
            marker.scale.z = height
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = .95
            npcs.markers.append(marker)
        self.npc_pub.publish(npcs)
        rollout = getattr(self.navigator, 'rollout', [])
        detour = getattr(self.navigator, 'detour', [])
        for points,pub in [(self.navigator.path,self.plan_pub),
                           (rollout,self.local_plan_pub),
                           ([pose[:2], *detour] if detour else [],self.detour_pub),
                           (self.trail,self.trail_pub)]:
            path=RosPath()
            path.header=current.header
            path.poses=[pose_message(stamp, p if len(p)==3 else [*p,0.]) for p in points]
            for entry in path.poses:
                entry.pose.position.z=.12 if pub == self.detour_pub else .07
            pub.publish(path)
        self.publish_local(stamp)

    def publish_local_preview(self):
        stamp = self.get_clock().now().to_msg()
        self.local_prediction_pub.publish(local_prediction_markers(
            stamp, getattr(self.navigator, 'rollout', []), getattr(self.navigator, 'rollout_yaw', None)))
        if self.candidates_pub:
            self.candidates_pub.publish(local_candidate_markers(
                stamp, self.navigator.candidate_paths, self.navigator.candidate_valid))

    def publish_local(self,stamp):
        res=self.grid.resolution
        row,col=self.grid.world_to_cell(self.pose[:2])
        r=int(math.ceil(1.5/res))
        y0,y1=max(0,row-r),min(self.grid.cells.shape[0],row+r+1)
        x0,x1=max(0,col-r),min(self.grid.cells.shape[1],col+r+1)
        if not (x0<x1 and y0<y1):
            return
        window = np.s_[y0:y1,x0:x1]
        origin=self.grid.origin+res*np.array([x0,y0])
        fresh = -.09 <= self.now-self.sensor_stamp <= .24
        base = self.grid.costs[window]
        costs = self.grid.local_costs(window, self.confirmed_hits) if fresh else base
        self.local_pub.publish(map_message(stamp,costs,origin,res,.04))
        delta = np.where(costs > base, costs, 0)
        self.live_overlay_pub.publish(cost_markers(stamp, delta, origin, res, local=True))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map',type=Path,default=ROOT/'datasets/maps/map2')
    parser.add_argument('--lidar-2d', action='store_true', help='Use the saved LiDAR map and live LiDAR localization')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--no-npcs', action='store_true', help='Run navigation with both doorway NPCs parked')
    parser.add_argument('--controller', choices=('dwa', 'p'), default='dwa')
    parser.add_argument('--speed-factor',type=int,choices=(1,2,3),default=1)
    args=parser.parse_args()
    if args.lidar_2d:
        if args.map == ROOT/'datasets/maps/map2':
            parser.error('--lidar-2d requires --map pointing at a saved lidar_map')
        grid, meta, localizer = load_lidar_map(args.map)
    else:
        grid, meta = load_map(args.map)
        localizer = None
    scene=ROOT/meta['scene']
    with open('/tmp/rb-live-slam.lock','a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        os.environ.update(RB1_SIM_MODEL=str(scene),RB1_HEADLESS='1' if args.headless else '0',
                          RB1_SIM_SPEED_FACTOR=str(args.speed_factor),RB1_CAPTURE_SYNC='1',
                          RB1_LIVE_SLAM='0',RB1_SIM_PORT='37685',RB1_SIM_IMU_UNIT='648')
        if not args.no_npcs:
            os.environ['RB1_SIM_ARGS'] = (os.environ.get('RB1_SIM_ARGS', '') + ' --door-npcs').strip()
        backend=NativeBackend(root=ROOT, lidar_2d=args.lidar_2d)
        def shutdown(*_):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, shutdown)
        try:
            backend.start()
            print(f'SESSION {backend.map_session}',flush=True)
            rclpy.init()
            node=NavigationNode(backend,scene,grid,meta,args.controller,localizer=localizer)
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
        except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
            pass
        finally:
            backend.stop()
            if rclpy.ok():
                rclpy.shutdown()


if __name__=='__main__':
    main()
