#!/usr/bin/env python3
"""Check the browser demo's map files (written by web/map_export_check.mjs) with other readers.

PCD and PLY bodies must equal the finite input points; LAS (read with laspy) must be within half
its 1 mm quantum; the voxel-filtered PCD must be smaller; the TUM file must have the two poses.

  python3 web/map_export_verify.py DIR
"""

import sys
from pathlib import Path

import laspy
import numpy as np


def body(path: Path, marker: bytes) -> tuple[str, np.ndarray]:
    blob = path.read_bytes()
    end = blob.index(marker) + len(marker)
    return blob[:end].decode(), np.frombuffer(blob[end:], '<f4').reshape(-1, 3)


def main() -> int:
    d = Path(sys.argv[1])
    points = np.fromfile(d / 'points.f32', '<f4').reshape(-1, 3)
    points = points[np.isfinite(points).all(1)]
    header, pcd = body(d / 'map.pcd', b'DATA binary\n')
    assert f'POINTS {len(points)}' in header and np.array_equal(pcd, points), 'PCD'
    _, ply = body(d / 'map.ply', b'end_header\n')
    assert np.array_equal(ply, points), 'PLY'
    las = laspy.read(d / 'map.las')
    assert las.header.version.major == 1 and las.header.version.minor == 2, 'LAS version'
    xyz = np.stack([las.x, las.y, las.z], 1)
    assert len(xyz) == len(points) and np.abs(xyz - points).max() <= 0.0005 + 1e-9, 'LAS'
    _, voxel = body(d / 'map_voxel.pcd', b'DATA binary\n')
    assert 0 < len(voxel) < len(points), 'voxel filter'
    tum = np.loadtxt(d / 'trajectory.tum')
    assert tum.shape == (2, 8) and tum[1, 0] == 2.5, 'TUM'
    print(f'map files OK: {len(points)} points, {len(voxel)} after the voxel filter')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
