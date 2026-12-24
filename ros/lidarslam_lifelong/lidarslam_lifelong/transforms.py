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

"""Rigid transforms as 4 x 4 matrices and [x, y, z, qx, qy, qz, qw] lists."""

import math

import numpy as np


def matrix(pose):
    """Return the matrix of a pose list."""
    x, y, z, w = np.asarray(pose[3:7], dtype=float) / np.linalg.norm(pose[3:7])
    result = np.eye(4)
    result[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    result[:3, 3] = pose[:3]
    return result


def pose_list(transform):
    """Return the pose list of a matrix."""
    r = np.asarray(transform)[:3, :3]
    # The largest of the four squared components is well away from zero.
    squares = [1 + r[0, 0] - r[1, 1] - r[2, 2], 1 - r[0, 0] + r[1, 1] - r[2, 2],
               1 - r[0, 0] - r[1, 1] + r[2, 2], 1 + r[0, 0] + r[1, 1] + r[2, 2]]
    k = int(np.argmax(squares))
    rows = [[squares[0], r[1, 0] + r[0, 1], r[0, 2] + r[2, 0], r[2, 1] - r[1, 2]],
            [r[1, 0] + r[0, 1], squares[1], r[2, 1] + r[1, 2], r[0, 2] - r[2, 0]],
            [r[0, 2] + r[2, 0], r[2, 1] + r[1, 2], squares[2], r[1, 0] - r[0, 1]],
            [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], squares[3]]]
    q = np.array(rows[k]) / np.linalg.norm(rows[k])
    return [*(float(v) for v in transform[:3, 3]), *(float(v) for v in q)]


def yaw(quaternion):
    """Return the heading of [qx, qy, qz, qw]."""
    x, y, z, w = quaternion
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def map_to_odom(pose, localized):
    """
    Return map <- odom from a live pose of lidarslam.live.Session, or None.

    In a store (``localized``) the map is the store's frame, and before the session is anchored
    there is no transform. Without one the map is the session's own.
    """
    in_map = pose.get('store_pose') if localized else pose['map']
    if in_map is None:
        return None
    return matrix(in_map) @ np.linalg.inv(matrix(pose['odometry']))


def level_scan(points, map_from_base, base_from_lidar):
    """
    Return a scan (N x 3, lidar frame) in the map, with heights relative to the base frame.

    The floor of a map is rarely at one height (slopes, and tilt of the map itself), and Nav2's
    obstacle layers cut at fixed heights of their global frame.
    """
    transform = np.asarray(map_from_base) @ np.asarray(base_from_lidar)
    result = np.asarray(points, dtype=float) @ transform[:3, :3].T + transform[:3, 3]
    result[:, 2] -= map_from_base[2, 3]
    return result.astype('<f4')


def near_points(message, closest, farthest):
    """Return the points (N x 3 float32) of a PointCloud2 between two ranges from its sensor."""
    types = {7: 'f4', 8: 'f8'}
    fields = {field.name: field for field in message.fields if field.name in ('x', 'y', 'z')}
    order = '>' if message.is_bigendian else '<'
    records = np.frombuffer(message.data, count=message.width * message.height, dtype=np.dtype({
        'names': ['x', 'y', 'z'], 'formats': [order + types[fields[n].datatype] for n in 'xyz'],
        'offsets': [fields[n].offset for n in 'xyz'], 'itemsize': message.point_step}))
    x, y, z = (records[name].astype('<f4') for name in 'xyz')
    squared = x * x + y * y + z * z
    keep = (squared > closest * closest) & (squared <= farthest * farthest)  # false for NaN
    return np.stack([x[keep], y[keep], z[keep]], axis=1)
