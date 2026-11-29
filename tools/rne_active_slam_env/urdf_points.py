"""A URDF robot as shaded surface points, for drawing into a point-cloud view.

Reads a URDF whose visuals are binary STL meshes (``package://NAME/...`` resolved against a
directory), computes forward kinematics for given joint angles, and returns one point per
triangle (its centroid) with the triangle's normal and the link's colour. At the size a robot
takes in lidar_active_slam_gif.py, a triangle is about a pixel, so splatting the centroids with a
depth buffer is a rasterizer.
"""

from __future__ import annotations

import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np


def rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    a = axis / (np.linalg.norm(axis) or 1.0)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def transform(xyz, rpy) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(*rpy)
    t[:3, 3] = xyz
    return t


def read_stl(path: Path) -> np.ndarray:
    """Return (n, 3, 3) triangles of a binary STL."""
    data = path.read_bytes()
    n = struct.unpack('<I', data[80:84])[0]
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype(
        [('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    return rec['v'].astype(np.float64)


def _vec(text: str | None, default=(0.0, 0.0, 0.0)) -> list[float]:
    return [float(v) for v in text.split()] if text else list(default)


class UrdfPoints:
    """Forward kinematics and surface points of a URDF robot."""

    def __init__(self, urdf: Path, package_dir: Path, colours: dict[str, tuple] | None = None,
                 default_colour=(190, 192, 198)):
        root = ET.parse(urdf).getroot()
        self.joints = {}
        children = set()
        for j in root.findall('joint'):
            o = j.find('origin')
            axis = j.find('axis')
            self.joints[j.get('name')] = {
                'type': j.get('type'), 'parent': j.find('parent').get('link'),
                'child': j.find('child').get('link'),
                'origin': transform(_vec(o.get('xyz') if o is not None else None),
                                    _vec(o.get('rpy') if o is not None else None)),
                'axis': np.array(_vec(axis.get('xyz') if axis is not None else None,
                                      (1, 0, 0)))}
            children.add(j.find('child').get('link'))
        self.visuals: dict[str, list] = {}
        for link in root.findall('link'):
            for v in link.findall('visual'):
                mesh = v.find('geometry/mesh')
                if mesh is None:
                    continue
                name = mesh.get('filename')
                path = package_dir / name.split('://', 1)[1].split('/', 1)[1] \
                    if '://' in name else package_dir / name
                o = v.find('origin')
                tri = read_stl(path)
                scale = _vec(mesh.get('scale'), (1, 1, 1))
                tri = tri * np.array(scale)
                local = transform(_vec(o.get('xyz') if o is not None else None),
                                  _vec(o.get('rpy') if o is not None else None))
                centre = tri.mean(1)
                normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                normal /= np.linalg.norm(normal, axis=1, keepdims=True) + 1e-12
                centre = centre @ local[:3, :3].T + local[:3, 3]
                normal = normal @ local[:3, :3].T
                colour = default_colour
                for key, c in (colours or {}).items():
                    if key in link.get('name'):
                        colour = c
                self.visuals.setdefault(link.get('name'), []).append((centre, normal, colour))
        links = {link.get('name') for link in root.findall('link')}
        self.root = next(iter(links - children))

    def link_poses(self, angles: dict[str, float]) -> dict[str, np.ndarray]:
        poses = {self.root: np.eye(4)}
        pending = list(self.joints.values())
        while pending:
            rest = []
            for j in pending:
                if j['parent'] not in poses:
                    rest.append(j)
                    continue
                t = poses[j['parent']] @ j['origin']
                if j['type'] in ('revolute', 'continuous'):
                    name = next(k for k, v in self.joints.items() if v is j)
                    m = np.eye(4)
                    m[:3, :3] = axis_angle(j['axis'], angles.get(name, 0.0))
                    t = t @ m
                poses[j['child']] = t
            if len(rest) == len(pending):
                break
            pending = rest
        return poses

    def points(self, angles: dict[str, float], base: np.ndarray
               ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (points, normals, colours) in the frame ``base`` (4x4) maps the root to."""
        poses = self.link_poses(angles)
        p, n, c = [], [], []
        for link, items in self.visuals.items():
            if link not in poses:
                continue
            t = base @ poses[link]
            for centre, normal, colour in items:
                p.append(centre @ t[:3, :3].T + t[:3, 3])
                n.append(normal @ t[:3, :3].T)
                c.append(np.tile(np.array(colour, dtype=np.float64), (len(centre), 1)))
        return np.concatenate(p), np.concatenate(n), np.concatenate(c)


def go2_trot(phase: float, stride: float = 1.0) -> dict[str, float]:
    """Joint angles of a Go2 standing (stride 0) or trotting (stride 1) at gait phase [rad]."""
    angles = {}
    for leg, offset in (('FL', 0.0), ('RR', 0.0), ('FR', math.pi), ('RL', math.pi)):
        ph = phase + offset
        swing = max(0.0, math.sin(ph))
        angles[f'{leg}_hip_joint'] = 0.0
        angles[f'{leg}_thigh_joint'] = 0.8 + stride * 0.22 * math.cos(ph)
        angles[f'{leg}_calf_joint'] = -1.5 - stride * 0.35 * swing
    return angles


GO2_STAND_HEIGHT = 0.213 * math.cos(0.8) + 0.213 * math.cos(0.8 - 1.5) + 0.02  # base above floor
