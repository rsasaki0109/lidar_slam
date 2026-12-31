"""Extension: take a box fixed to the sensor out of every scan, such as the robot's own body or its driver.

    python -m lidarslam map <log> ... --extension examples/extensions/crop_box.py \
        --extension-param 'CropBox.low:=[-0.8, -0.5, -1.0]' --extension-param 'CropBox.high:=[0.4, 0.5, 0.6]'

The corners are in the LiDAR's frame [m].
"""

import numpy as np

from lidarslam.extension import Extension, select, xyz


class CropBox(Extension):
    def __init__(self, low, high):
        self.low, self.high = np.asarray(low, float), np.asarray(high, float)
        if self.low.shape != (3,) or self.high.shape != (3,) or not (self.low < self.high).all():
            raise ValueError('CropBox: low and high are [x, y, z] with low < high')
        self.removed = self.seen = 0

    def on_scan(self, scan):
        points = xyz(scan)
        inside = ((points >= self.low) & (points <= self.high)).all(axis=1)
        self.seen += len(points)
        self.removed += int(inside.sum())
        return select(scan, ~inside) if inside.any() else None

    def finish(self, summary):
        return {'removed_points': self.removed, 'fraction': round(self.removed / max(self.seen, 1), 4)}
