"""Records when the live poses and the loop corrections arrive, and what the nodes use.

  rec.py OUT.json   (stops with SIGINT)
"""
import json
import os
from pathlib import Path
import sys
import time

from nav_msgs.msg import Odometry, Path as PathMsg
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

NAMES = ('online_node', 'graph_based_slam_node', 'player', 'ros2')
TICK = os.sysconf('SC_CLK_TCK')


def sec(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class Rec(Node):
    def __init__(self):
        super().__init__('rec')
        self.d = {k: [] for k in ('scan', 'odom', 'clock', 'loop', 'tf', 'use')}
        self.last_tf = None
        self.scans = 0
        q = QoSProfile(depth=1000)
        self.create_subscription(Odometry, '/rko_lio/odometry', self.odom, q)
        self.create_subscription(PathMsg, '/modified_path', self.loop, 10)
        self.create_subscription(TFMessage, '/tf', self.tf, q)
        self.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
        self.create_timer(10.0, self.use)

    def odom(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        self.d['odom'].append((time.monotonic(), sec(m.header.stamp),
                               p.x, p.y, p.z, o.x, o.y, o.z, o.w))

    def clock(self, m):
        if not self.d['clock'] or time.monotonic() - self.d['clock'][-1][0] > 0.5:
            self.d['clock'].append((time.monotonic(), sec(m.clock)))

    def loop(self, m):
        self.d['loop'].append((time.monotonic(), sec(m.poses[-1].header.stamp), len(m.poses)))

    def tf(self, m):
        for t in m.transforms:
            if t.header.frame_id != 'map':
                continue
            v, r = t.transform.translation, t.transform.rotation
            now = (v.x, v.y, v.z, r.x, r.y, r.z, r.w)
            if now != self.last_tf:
                self.last_tf = now
                self.d['tf'].append((time.monotonic(), sec(t.header.stamp), *now))

    def use(self):
        for p in Path('/proc').glob('[0-9]*'):
            try:
                name = os.path.basename((p / 'cmdline').read_bytes().split(b'\0')[0].decode())
                if name not in NAMES:
                    continue
                stat = (p / 'stat').read_text().rsplit(')', 1)[1].split()
            except (OSError, IndexError):
                continue
            self.d['use'].append((time.monotonic(), name, (int(stat[11]) + int(stat[12])) / TICK,
                                  int(stat[21]) * 4096 / 2**20))


rclpy.init()
node = Rec()
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
json.dump(node.d, open(sys.argv[1], 'w'))
