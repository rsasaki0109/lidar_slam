#!/usr/bin/env python3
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
Call lidarslam extensions beside graph_based_slam (docs/extensions.md, "In ROS 2").

It takes every submap from new_submap, lets the extensions propose loops, and asks add_loop to
check each one and put it into the graph. The extensions run in this process: a slow or broken one
does not hold up the mapping.
"""

import queue
import signal
import sys
import threading

from lidarslam_msgs.msg import NewSubMap
from lidarslam_msgs.srv import AddLoop
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions


def xyz(cloud):
    """Return the points of a PointCloud2 with float32 x, y and z as an N x 3 array."""
    offsets = {field.name: field.offset for field in cloud.fields}
    kind = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                     'offsets': [offsets[axis] for axis in 'xyz'], 'itemsize': cloud.point_step})
    points = np.frombuffer(cloud.data, dtype=kind, count=cloud.width * cloud.height)
    return np.column_stack([points[axis] for axis in 'xyz'])


class ExtensionNode(Node):
    """Feeds the extensions on a thread of its own, so that the node goes on receiving."""

    def __init__(self, extension):
        """``extension`` is the module lidarslam.extension."""
        super().__init__('extension_node')
        specs = [name for name in self.declare_parameter('extensions', ['']).value if name]
        values = [name for name in self.declare_parameter('extension_params', ['']).value if name]
        self._every = self.declare_parameter('every', 10).value
        self._idle_sec = self.declare_parameter('idle_sec', 5.0).value
        out = self.declare_parameter('out_dir', '.').value
        if not specs:
            raise ValueError('the parameter extensions is required: a list of FILE.py[:Class]')
        self._module = extension
        self._extensions = extension.load(specs, values)
        self._extensions.keep_going = True
        self._extensions.node = self
        self._extensions.start('extension_node', None, out, log=self._on_log)
        self._live = extension.LiveLoops(self._extensions)
        self._new = 0
        self._asked = self._accepted = 0
        self._queue = queue.Queue()
        self._stop = threading.Event()
        self._client = self.create_client(AddLoop, 'add_loop')
        self.create_subscription(
            NewSubMap, 'new_submap', self._queue.put,
            QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE))
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                message = self._queue.get(timeout=self._idle_sec)
            except queue.Empty:
                message = None  # the robot stands still, or the drive is over
            idle = message is None
            try:
                while message is not None:  # all that waits: after a slow answer, catch up first
                    self._add(message)
                    message = None if self._queue.empty() else self._queue.get()
                if self._new and (idle or self._new >= self._every):
                    self._new = 0
                    self._propose()
            except Exception as error:  # noqa: B902 (the next submap may be fine)
                self.get_logger().error(f'{type(error).__name__}: {error}')

    def _add(self, message):
        if message.index == 0 and len(self._live):
            self.get_logger().warning('graph_based_slam has started again: so do the loops')
            self._live = self._module.LiveLoops(self._extensions)
        if message.index != len(self._live):
            self.get_logger().warning(f'expected submap {len(self._live)}, got {message.index}')
        stamp = message.submap.header.stamp
        p, q = message.submap.pose.position, message.submap.pose.orientation
        self._live.add(message.index, stamp.sec + 1e-9 * stamp.nanosec,
                       [p.x, p.y, p.z, q.x, q.y, q.z, q.w], xyz(message.submap.cloud))
        self._live.add_loops(zip(message.loop_from, message.loop_to))
        self._new += 1

    def _propose(self):
        for loop in self._live.propose():
            request = AddLoop.Request(from_index=loop.from_, to_index=loop.to, firm=loop.firm,
                                      search_radius_m=float(loop.search_radius_m))
            p, q = request.pose.position, request.pose.orientation
            p.x, p.y, p.z, q.x, q.y, q.z, q.w = (float(v) for v in loop.pose)
            response = self._call(request)
            if response is None:
                return
            self._asked += 1
            if response.accepted:
                self._accepted += 1
                self._live.add_loops([(loop.from_, loop.to)])
            self.get_logger().info(f'loop {loop.from_}-{loop.to}: {response.message}')

    def _call(self, request):
        answered = threading.Event()
        future = self._client.call_async(request)
        future.add_done_callback(lambda _: answered.set())
        while not answered.wait(0.2):
            if self._stop.is_set():
                return None
        return future.result()

    def finish(self):
        """Stop calling the extensions, and let them finish."""
        self._stop.set()
        self._thread.join(timeout=10.0)
        if not self._queue.empty():
            print(f'{self._queue.qsize()} submaps were still waiting for the extensions',
                  file=sys.stderr, flush=True)
        summary = self._extensions.finish({
            'submaps': len(self._live), 'loops_proposed': self._asked,
            'loops_accepted': self._accepted})
        print(f'extensions finished: {summary}', flush=True)

    def _on_log(self, level, text):
        if not rclpy.ok():
            print(f'[{level}] {text}', file=sys.stderr)
        elif level == 'ERROR':
            self.get_logger().error(text)
        elif level == 'WARN':
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)


def main():
    """Spin the node until Ctrl-C or SIGTERM."""
    try:
        from lidarslam import extension
    except ImportError as error:
        print(f'extension_node needs the lidarslam Python package (pip install ./core): {error}',
              file=sys.stderr)
        return 1
    stop = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())
    node = ExtensionNode(extension)
    while not stop.is_set():
        rclpy.spin_once(node, timeout_sec=0.2)
    node.finish()
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
