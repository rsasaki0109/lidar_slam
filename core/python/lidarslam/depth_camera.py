"""Depth images as LiDAR scans: ``sensor_msgs/msg/Image`` with its ``CameraInfo``, without ROS 2.

A ``lidar_topic`` of type Image is read as the depth image of an RGB-D or time-of-flight camera
(RealSense, Azure Kinect, Orbbec): 16UC1 or mono16 in millimetres, or 32FC1 in metres, the depth
along the optical axis (REP 118). Every pixel becomes a point in the camera's optical frame (z
forward, x right, y down), so ``extrinsic_lidar2base_quat_xyzw_xyz`` is where that frame is on the
base. All points of an image have its header stamp.

Parameters, beside the odometry's (all optional):

* ``depth_camera.camera_info_topic``: default ``camera_info`` beside the image topic.
* ``depth_camera.depth_scale``: metres per unit; default 0.001 for 16UC1 and 1 for 32FC1.
* ``depth_camera.stride``: every n-th pixel and row; default the one that leaves at most 320
  columns (the odometry thins the points further).
* ``depth_camera.min_depth`` / ``depth_camera.max_depth``: metres (default 0.1, and no limit).
* ``depth_camera.max_edge``: pixels whose depth differs from a neighbour's by more than this
  fraction are left out: at an object's edge the camera mixes the depths of both surfaces.
  Default 0.05; 0 keeps all.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from lidarslam import _core

IMAGE = 'sensor_msgs/msg/Image'
CAMERA_INFO = 'sensor_msgs/msg/CameraInfo'
_PREFIX = 'depth_camera.'
_DEFAULTS: dict[str, Any] = {'camera_info_topic': '', 'depth_scale': 0.0, 'stride': 0, 'min_depth': 0.1,
                             'max_depth': 0.0, 'max_edge': 0.05}
# Pixel type and metres per unit by encoding (REP 118; mono16 is what some drivers call 16UC1).
_ENCODINGS = {'16UC1': ('u2', 0.001), 'mono16': ('u2', 0.001), '32FC1': ('f4', 1.0)}
_MAX_COLUMNS = 320


def split_parameters(params: dict[str, Any]) -> tuple[dict[str, Any], dict[str, Any]]:
    """``params`` without its ``depth_camera.*`` entries, which come first, by their short names."""
    settings = {k[len(_PREFIX):]: v for k, v in params.items() if k.startswith(_PREFIX)}
    unknown = sorted(set(settings) - set(_DEFAULTS))
    if unknown:
        raise KeyError(f'unknown parameters: {", ".join(_PREFIX + name for name in unknown)}')
    return settings, {k: v for k, v in params.items() if not k.startswith(_PREFIX)}


def _undistort(x: np.ndarray, y: np.ndarray, model: str, d: list[float]) -> tuple[np.ndarray, np.ndarray]:
    """Undistorted normalized coordinates of distorted ones (OpenCV's models)."""
    if not any(d):
        return x, y
    if model in ('plumb_bob', 'rational_polynomial'):
        k1, k2, p1, p2, k3, k4, k5, k6 = (list(d) + [0.0] * 8)[:8]
        u, v = x, y
        for _ in range(20):
            r2 = u * u + v * v
            radial = (1 + r2 * (k1 + r2 * (k2 + r2 * k3))) / (1 + r2 * (k4 + r2 * (k5 + r2 * k6)))
            u, v = ((x - 2 * p1 * u * v - p2 * (r2 + 2 * u * u)) / radial,
                    (y - p1 * (r2 + 2 * v * v) - 2 * p2 * u * v) / radial)
        return u, v
    if model in ('equidistant', 'fisheye'):
        k1, k2, k3, k4 = (list(d) + [0.0] * 4)[:4]
        distorted = np.hypot(x, y)
        theta = distorted
        for _ in range(20):
            t2 = theta * theta
            theta = distorted / (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))))
        scale = np.tan(theta) / np.maximum(distorted, 1e-9)
        return np.where(distorted > 1e-9, x * scale, x), np.where(distorted > 1e-9, y * scale, y)
    raise ValueError(f'distortion model {model!r} is not supported (plumb_bob, rational_polynomial, equidistant)')


class DepthCamera:
    """Converts the depth images of one camera; ``info`` is its CameraInfo message."""

    def __init__(self, info: Any, settings: dict[str, Any] | None = None):
        settings = {**_DEFAULTS, **(settings or {})}
        self._size = int(info.width), int(info.height)
        k = [float(v) for v in getattr(info, 'k', getattr(info, 'K', None))]  # ROS 2, ROS 1
        self._f, self._c = (k[0], k[4]), (k[2], k[5])
        if not (k[0] > 0 and k[4] > 0):
            raise ValueError('the CameraInfo has no focal length: the camera is not calibrated')
        self._model = str(info.distortion_model)
        self._d = [float(v) for v in getattr(info, 'd', getattr(info, 'D', []))]
        self._scale = float(settings['depth_scale'])
        self._stride = int(settings['stride']) or max(1, math.ceil(self._size[0] / _MAX_COLUMNS))
        self._range = float(settings['min_depth']), float(settings['max_depth']) or math.inf
        self._edge = float(settings['max_edge'])
        if self._scale < 0 or self._stride < 1 or self._range[1] <= self._range[0] or self._edge < 0:
            raise ValueError('depth_camera.*: the scale, stride and max_edge must not be negative, '
                             'and max_depth must be above min_depth')
        rows = np.arange(0, self._size[1], self._stride, dtype=np.float64)
        columns = np.arange(0, self._size[0], self._stride, dtype=np.float64)
        x, y = np.meshgrid((columns - self._c[0]) / self._f[0], (rows - self._c[1]) / self._f[1])
        x, y = _undistort(x, y, self._model, self._d)
        self._rays = np.stack([x, y], axis=-1).astype(np.float32)

    def points(self, image: Any) -> np.ndarray:
        """The points (n x 3, float32) of a depth image in the camera's optical frame."""
        if str(image.encoding) not in _ENCODINGS:
            raise ValueError(f'{image.encoding}: not a depth image ({", ".join(_ENCODINGS)})')
        kind, unit = _ENCODINGS[str(image.encoding)]
        width, height = int(image.width), int(image.height)
        if (width, height) != self._size:
            raise ValueError(f'the depth image has {width} x {height} pixels, its CameraInfo '
                             f'{self._size[0]} x {self._size[1]}')
        dtype = np.dtype(('>' if image.is_bigendian else '<') + kind)
        data = np.frombuffer(memoryview(image.data).cast('B'), dtype=np.uint8)
        raw = np.ndarray((height, width), dtype, buffer=data, strides=(int(image.step), dtype.itemsize))
        depth = raw.astype(np.float32) * np.float32(self._scale or unit)
        depth[~np.isfinite(depth)] = 0.0
        good = (depth > self._range[0]) & (depth < self._range[1])
        if self._edge > 0:
            # Beside a pixel without depth nothing is compared: a hole is not an edge.
            for axis in (0, 1):
                near = np.take(depth, range(depth.shape[axis] - 1), axis)
                far = np.take(depth, range(1, depth.shape[axis]), axis)
                step = (np.abs(near - far) > self._edge * np.minimum(near, far)) & (near > 0) & (far > 0)
                before = [slice(None)] * 2
                after = [slice(None)] * 2
                before[axis], after[axis] = slice(None, -1), slice(1, None)
                good[tuple(before)] &= ~step
                good[tuple(after)] &= ~step
        depth, good = depth[::self._stride, ::self._stride], good[::self._stride, ::self._stride]
        z = depth[good]
        return np.column_stack([self._rays[good] * z[:, None], z])

    def cloud(self, image: Any) -> _core.PackedCloud:
        """The PointCloud2 of a depth image: x, y, z, with its header and without point times."""
        points = self.points(image)
        cloud = _core.PackedCloud()
        cloud.header.stamp.sec = int(image.header.stamp.sec)
        cloud.header.stamp.nanosec = int(image.header.stamp.nanosec)
        cloud.header.frame_id = str(image.header.frame_id)
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = [_core.PointField(name, 4 * i, 7, 1) for i, name in enumerate('xyz')]
        cloud.is_bigendian = False
        cloud.point_step, cloud.row_step = 12, 12 * len(points)
        cloud.data = memoryview(points.astype('<f4').tobytes())
        cloud.is_dense = True
        return cloud


def camera_info_topic(image_topic: str, settings: dict[str, Any]) -> str:
    return str(settings.get('camera_info_topic') or '') or image_topic.rsplit('/', 1)[0] + '/camera_info'
