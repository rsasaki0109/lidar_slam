# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""
ROS 2 node around lidarslam.live.Session: odometry, mapping and localization in a store.

It takes the place of the RKO-LIO and graph_based_slam nodes. See README.md for its topics,
parameters and how a run starts and ends.
"""

import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from lidarslam import _core
from lidarslam.backend import load_parameters as load_backend_parameters
from lidarslam.extension import load as load_extensions
from lidarslam.io import to_packed_cloud
from lidarslam.live import Session, write_trajectories
from lidarslam.params import load_parameters
from lidarslam.store import Store
from lidarslam_lifelong.memory import return_large_blocks
from lidarslam_lifelong.transforms import (level_scan, map_to_odom, matrix, near_points,
                                           pose_list, yaw)
from lidarslam_lifelong.worker import ImuBatches, Worker
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

STARTS = ('initial_pose', 'first_submap', 'anywhere')
TRIM_INTERVAL_S = 30.0
LEVEL_SCAN_NS = 450_000_000  # about twice a second with a 10 Hz sensor
FINISH_KEYS = ('store_session', 'store_nothing_new', 'store_refused', 'store_cover',
               'store_moving_voxels', 'store_removed_voxels', 'store_restored_voxels',
               'store_from_session', 'output_dir')


def transform_message(stamp, parent, child, pose):
    """Return the TransformStamped of a pose list."""
    message = TransformStamped()
    message.header.stamp = stamp
    message.header.frame_id = parent
    message.child_frame_id = child
    t, r = message.transform.translation, message.transform.rotation
    t.x, t.y, t.z, r.x, r.y, r.z, r.w = pose
    return message


def cloud_message(stamp, frame, points):
    """Return the PointCloud2 of an N x 3 float32 array."""
    cloud = PointCloud2(height=1, width=len(points), is_bigendian=False, point_step=12,
                        row_step=12 * len(points), is_dense=True)
    cloud.header.stamp = stamp
    cloud.header.frame_id = frame
    cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate('xyz')]
    cloud.data = points.tobytes()
    return cloud


class LifelongNode(Node):
    """The node; its session runs on a Worker thread."""

    def __init__(self):
        """Read the parameters, open the store and start the session."""
        super().__init__('lidarslam_lifelong')
        if (self.declare_parameter('save_memory', False).value and
                not return_large_blocks()):
            self.get_logger().warning('save_memory has no effect with this C library')
        text = {name: self.declare_parameter(name, default).value for name, default in (
            ('store', ''), ('out_dir', ''), ('odometry_params_file', ''),
            ('lidar_topic', '/livox/lidar'), ('imu_topic', '/livox/imu'),
            ('base_frame', 'base_link'), ('lidar_frame', ''), ('imu_frame', ''),
            ('odom_frame', 'odom'), ('map_frame', 'map'), ('start', 'initial_pose'),
            ('odometry_topic', '/rko_lio/odometry'), ('scan_topic', '/rko_lio/frame'),
            ('level_scan_topic', ''))}
        files = list(self.declare_parameter('backend_params_files', ['']).value)
        commit = self.declare_parameter('commit', True).value
        changes = self.declare_parameter('detect_changes', False).value
        drop_covered = self.declare_parameter('drop_covered', False).value
        drop_stored = self.declare_parameter('drop_stored', False).value
        drop_moving = self.declare_parameter('drop_moving', False).value
        ignore_walking = self.declare_parameter('ignore_walking', False).value
        heights = tuple(float(self.declare_parameter(f'walking.{name}', default).value)
                        for name, default in (('min_z', -0.45), ('max_z', 1.3)))
        compact = self.declare_parameter('compact_windows', False).value
        window_sessions = self.declare_parameter('window_sessions', 0).value
        reliable = self.declare_parameter('sensor_qos_reliable', False).value
        rate = self.declare_parameter('map_to_odom_tf_rate', 20.0).value
        threads = self.declare_parameter('odometry_threads', 0).value
        compact_map = self.declare_parameter('compact_local_map', False).value
        extensions = [name for name in self.declare_parameter('extensions', ['']).value if name]
        extension_params = [value for value in
                            self.declare_parameter('extension_params', ['']).value if value]
        self.events_executor = self.declare_parameter('events_executor', False).value
        self._closest = float(self.declare_parameter('scan_min_range', 0.0).value)
        self._grid_options = {name: self.declare_parameter(f'grid.{name}', default).value
                              for name, default in (
                                  ('resolution', 0.1), ('ground_max_z', -0.4),
                                  ('obstacle_min_z', -0.3), ('obstacle_max_z', 1.0),
                                  ('max_range', 20.0), ('robot_radius', 0.25), ('gap', 0.8))}
        for name in ('store', 'out_dir', 'odometry_params_file'):
            if not text[name]:
                raise ValueError(f'the parameter {name} is required')
        if not all(files):
            raise ValueError('the parameter backend_params_files is required')
        if text['start'] not in STARTS:
            raise ValueError(f"start must be one of {', '.join(STARTS)}")
        self._text = {**text, 'commit': commit}
        self._out = Path(text['out_dir'])
        store = Store.open_or_create(text['store'])
        self._localizes = bool(store.sessions)
        self._lock = threading.Lock()
        self._map_from_odom = None
        self._finished = False
        self._finishing = None
        self._last_trim = time.monotonic()
        self._reported_drops = 0
        self._lidar_frame = text['lidar_frame']

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status = self.create_publisher(String, '~/status', latched)
        self._grid = self.create_publisher(OccupancyGrid, '/map', latched)
        self._odometry = self.create_publisher(Odometry, text['odometry_topic'], 50)
        self._scan = self.create_publisher(PointCloud2, text['scan_topic'], 10)
        self._level_scan = (self.create_publisher(PointCloud2, text['level_scan_topic'], 5)
                            if text['level_scan_topic'] else None)
        self._level_scan_ns = -LEVEL_SCAN_NS
        self._tf = TransformBroadcaster(self)

        odometry = {'odom_frame': text['odom_frame'], 'lidar_frame': text['lidar_frame'],
                    'imu_frame': text['imu_frame'], 'deskew': True, 'voxel_size': 1.0,
                    'max_range': 100.0, 'min_range': 1.0,
                    **load_parameters(text['odometry_params_file']),
                    'base_frame': text['base_frame'], 'lidar_topic': text['lidar_topic'],
                    'imu_topic': text['imu_topic']}
        if threads > 0:
            odometry['max_num_threads'] = threads
        if compact_map:
            odometry['local_map_compact_points'] = True
        # lidar_only: true in the odometry file runs without an IMU.
        lidar_only = bool(odometry.get('lidar_only'))
        for sensor in ('lidar',) if lidar_only else ('lidar', 'imu'):
            name = f'extrinsic_{sensor}2base_quat_xyzw_xyz'
            if name not in odometry and text[f'{sensor}_frame'] != text['base_frame']:
                raise ValueError(f"{text['odometry_params_file']}: {name} is required (this "
                                 'node does not read the extrinsics from TF)')
        self._farthest = float(odometry['min_range'])
        self._near = np.zeros((0, 3), dtype='<f4')
        extrinsic = list(odometry.get('extrinsic_lidar2base_quat_xyzw_xyz', [0, 0, 0, 1, 0, 0, 0]))
        self._base_from_lidar = matrix(extrinsic[4:] + extrinsic[:4])
        start = {}
        if self._localizes:
            start = {'initial_pose': {'wait_for_initial_pose': True},
                     'first_submap': {'start_near_first_submap': True},
                     'anywhere': {'relocalize_anywhere': True}}[text['start']]
        # The offline refinement holds every point of the run at once, and its poses are not the
        # ones the store takes.
        backend = {'refine': False, **load_backend_parameters(*files)}
        loaded = load_extensions(extensions, extension_params)
        loaded.keep_going = True  # a broken extension must not cost the robot its position
        loaded.node = self
        self._session = Session(
            odometry, backend, self._out, on_pose=self._on_pose,
            on_scan=self._on_scan, log=self._on_log, store=store, background_search=True,
            commit='anchored' if commit else 'never', keep_poses=bool(commit),
            spill_clouds=True, detect_changes=changes,
            drop_covered=drop_covered, drop_stored=drop_stored, compact_windows=compact,
            window_sessions=window_sessions, drop_moving=drop_moving,
            ignore_walking=ignore_walking, walking_heights=heights, extensions=loaded,
            **start)
        self._worker = Worker(self._on_error)
        self._set_status('waiting_for_initial_pose' if 'wait_for_initial_pose' in start else
                         'searching' if start else 'mapping')

        sensor = QoSProfile(depth=400, reliability=ReliabilityPolicy.RELIABLE if reliable
                            else ReliabilityPolicy.BEST_EFFORT)
        self._imu = ImuBatches(lambda batch: self._worker.post(self._add_imu, batch))
        if not lidar_only:
            self.create_subscription(Imu, text['imu_topic'], self._imu.add, sensor, raw=True)
        self.create_subscription(PointCloud2, text['lidar_topic'], self._on_lidar, sensor)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self._on_initial_pose, 5)
        self.create_service(Trigger, '~/finish', self._on_finish)
        self.create_timer(1.0 / rate, self._broadcast_map)
        if self._localizes:
            threading.Thread(target=self._publish_grid, daemon=True).start()
        self.get_logger().info(
            f"store {text['store']}: {len(store.sessions)} sessions, "
            f"{'start ' + text['start'] if self._localizes else 'the first session'}")

    # ------------------------------------------------------------------ sensors in

    def _add_imu(self, messages):
        for data in messages:
            self._add('add_imu', _core.ImuSample.from_cdr(data))

    def _on_lidar(self, message):
        if not self._lidar_frame:
            self._lidar_frame = message.header.frame_id
        self._imu.scan(message.header.stamp.sec * 10**9 + message.header.stamp.nanosec)
        near = (near_points(message, self._closest, self._farthest)
                if 0.0 < self._closest < self._farthest else None)
        self._worker.scan(self._add, 'add_lidar', to_packed_cloud(message), near)

    def _add(self, method, message, near=None):
        """Give the session one message (worker thread)."""
        if self._finished:
            return
        if near is not None:
            self._near = near
        was_anchored = self._session.anchored
        getattr(self._session, method)(message)
        if self._session.anchored and not was_anchored:
            self._announce_anchor()
        if time.monotonic() - self._last_trim > TRIM_INTERVAL_S:
            self._last_trim = time.monotonic()
            _core.release_free_memory()  # glibc keeps the heap of processed scans otherwise
            if self._worker.dropped_scans > self._reported_drops:
                self._reported_drops = self._worker.dropped_scans
                self.get_logger().warning(
                    f'too slow for the sensor: {self._reported_drops} scans dropped so far')

    def _on_initial_pose(self, message):
        frame = message.header.frame_id.lstrip('/')
        if frame != self._text['map_frame']:
            self.get_logger().error(f"/initialpose is in '{frame}', not "
                                    f"'{self._text['map_frame']}': ignored")
            return
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self._worker.post(self._start_at, p.x, p.y, yaw([q.x, q.y, q.z, q.w]))

    def _start_at(self, x, y, heading):
        """Give the session the operator's pose (worker thread)."""
        if self._finished or not self._localizes or self._session.anchored:
            self.get_logger().warning('/initialpose ignored: nothing to locate (located already, '
                                      'a first run, or finishing)')
            return
        try:
            found = self._session.set_initial_pose(x, y, heading)
        except (RuntimeError, ValueError) as error:
            self.get_logger().error(f'/initialpose not used: {error}')
            return
        if found:
            self._announce_anchor()
        else:
            self._set_status('verifying_initial_pose')
            other = self._session.better_elsewhere
            if other is not None:
                self.get_logger().warning(
                    f'the pose ({x:.2f}, {y:.2f}, {heading:.2f}) is not used: the scan fits '
                    f'other places of the map better, one near ({other[0]:.2f}, {other[1]:.2f}, '
                    f'{other[2]:.2f}). That need not be the right one: check where the robot is '
                    'and give its pose again')
                return
            self.get_logger().warning(
                f'the scan does not confirm the pose ({x:.2f}, {y:.2f}, {heading:.2f}) yet; it '
                'is tried again at every new submap. Give a closer pose, or move the robot')

    def _announce_anchor(self):
        self._set_status('localized')
        self.get_logger().info('localized in the stored map')

    # ------------------------------------------------------------------ results out

    def _on_pose(self, pose):
        transform = map_to_odom(pose, self._localizes)
        if transform is not None:
            with self._lock:
                self._map_from_odom = pose_list(transform)

    def _on_scan(self, output):
        self._imu.registered(int(output['time_ns']))
        if not rclpy.ok():
            return
        stamp = rclpy.time.Time(nanoseconds=int(output['time_ns'])).to_msg()
        pose = [float(v) for v in output['pose']]
        text = self._text
        self._tf.sendTransform(
            transform_message(stamp, text['odom_frame'], text['base_frame'], pose))
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = text['odom_frame']
        message.child_frame_id = text['base_frame']
        p, q = message.pose.pose.position, message.pose.pose.orientation
        p.x, p.y, p.z, q.x, q.y, q.z, q.w = pose
        message.pose.covariance = [float(v) for v in output['pose_covariance']]
        v, w = message.twist.twist.linear, message.twist.twist.angular
        v.x, v.y, v.z = (float(x) for x in output['velocity'])
        w.x, w.y, w.z = (float(x) for x in output['angular_velocity'])
        message.twist.covariance = [float(v) for v in output['twist_covariance']]
        self._odometry.publish(message)
        points = np.asarray(output['deskewed_scan'], dtype='<f4').reshape(-1, 3)
        # For Nav2 only: the odometry and the map do not get these.
        extra = [part for part in (self._near, self._session.walking_points) if len(part)]
        if extra:
            points = np.concatenate([points, *extra])
        if self._scan.get_subscription_count() > 0:
            self._scan.publish(cloud_message(stamp, self._lidar_frame, points))
        if self._level_scan is None or self._level_scan.get_subscription_count() == 0:
            return
        with self._lock:
            transform = self._map_from_odom
        # Nav2's global costmap is updated about once a second.
        now = int(output['time_ns'])
        if transform is None or 0 <= now - self._level_scan_ns < LEVEL_SCAN_NS:
            return
        self._level_scan_ns = now
        points = level_scan(points, matrix(transform) @ matrix(pose), self._base_from_lidar)
        self._level_scan.publish(cloud_message(stamp, text['map_frame'], points))

    def _broadcast_map(self):
        with self._lock:
            pose = self._map_from_odom
        if pose is not None:
            self._tf.sendTransform(transform_message(
                self.get_clock().now().to_msg(), self._text['map_frame'],
                self._text['odom_frame'], pose))

    def _publish_grid(self):
        """Build the stored map's grid in a process of its own, so its memory is returned."""
        from lidarslam import nav_grid
        directory = self._out / 'nav_grid'
        command = [sys.executable, '-m', 'lidarslam.nav_grid', self._text['store'],
                   '--out', str(directory)]
        for name, value in self._grid_options.items():
            command.append(f"--{name.replace('_', '-')}={value}")
        result = subprocess.run(command, capture_output=True, text=True, check=False)
        if result.returncode != 0:
            self.get_logger().error(f'no /map: {result.stderr[-500:]}')
            return
        grid, origin, resolution = nav_grid.read(directory / 'map.yaml')
        message = OccupancyGrid()
        message.header.frame_id = self._text['map_frame']
        message.header.stamp = message.info.map_load_time = self.get_clock().now().to_msg()
        message.info.resolution = resolution
        message.info.height, message.info.width = grid.shape
        message.info.origin.position.x, message.info.origin.position.y = origin
        message.info.origin.orientation.w = 1.0
        message.data = grid.ravel().tolist()
        self._grid.publish(message)
        self.get_logger().info(result.stdout.strip())

    # ------------------------------------------------------------------ the end of a run

    def finish(self):
        """Finish the session once, adding it to the store; returns the future of its summary."""
        if self._finishing is None:
            self._imu.send()
            self._finishing = self._worker.request(self._finish_session)
        return self._finishing

    def _finish_session(self):
        self._finished = True
        if self._session.pose_count == 0:
            return {'store_refused': 'no odometry', 'output_dir': str(self._out)}
        summary = self._session.finish()
        if self._text['commit']:
            write_trajectories(self._session, summary)
        (self._out / 'summary.json').write_text(
            json.dumps(summary, indent=2, default=str) + '\n', encoding='utf-8')
        self._set_status('finished')
        return summary

    async def _on_finish(self, _, response):
        done = Future()
        self.finish().add_done_callback(lambda _: done.set_result(None))
        await done  # the executor goes on with map -> odom meanwhile
        try:
            summary = self.finish().result()
        except Exception as error:  # noqa: B902 (the caller gets the reason)
            response.success, response.message = False, str(error)
            return response
        response.success = 'store_session' in summary or 'store_nothing_new' in summary
        response.message = json.dumps({key: summary[key] for key in FINISH_KEYS
                                       if key in summary}, default=str)
        return response

    # ------------------------------------------------------------------ messages

    def _set_status(self, status):
        self._status.publish(String(data=status))

    def _on_log(self, level, text):
        if not rclpy.ok():
            print(f'[{level}] {text}', file=sys.stderr)
        elif level in ('WARN', 'ERROR'):
            self.get_logger().warning(text)
        else:
            self.get_logger().debug(text)

    def _on_error(self, error):
        if rclpy.ok():
            self.get_logger().error(f'{type(error).__name__}: {error}')
        else:
            print(f'{type(error).__name__}: {error}', file=sys.stderr)


def make_executor(events):
    """Return rclpy's C++ executor if asked for (rclpy calls it experimental), else the usual."""
    if events:
        try:
            from rclpy.experimental import EventsExecutor
            return EventsExecutor()
        except ImportError:
            print('this rclpy has no EventsExecutor: the usual executor is used', file=sys.stderr)
    return SingleThreadedExecutor()


def main(args=None):
    """
    Spin the node; on Ctrl-C (or SIGTERM) finish the session, then leave.

    ROS stays up while the session is finished: rclpy's own handlers would shut it down at once.
    Launch and the terminal may both send the signal, so repeated ones do not cut the saving short.
    """
    stop = threading.Event()
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())
    node = LifelongNode()
    executor = make_executor(node.events_executor)
    executor.add_node(node)
    while not stop.is_set():
        executor.spin_once(timeout_sec=0.2)
    node.get_logger().info('finishing the session')
    finished = node.finish()
    while not finished.done():
        executor.spin_once(timeout_sec=0.2)
    code = 0
    try:
        summary = finished.result()
        print('session finished: ' + json.dumps(
            {key: summary[key] for key in FINISH_KEYS if key in summary}, default=str), flush=True)
    except Exception as error:  # noqa: B902 (the exit code reports it)
        print(f'the session could not be finished: {type(error).__name__}: {error}',
              file=sys.stderr, flush=True)
        code = 1
    executor.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    return code
