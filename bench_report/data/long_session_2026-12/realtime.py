"""Plays a log at the speed of the sensor and says how late the live poses come.

  realtime.py BAG ODOMETRY_YAML BACKEND_YAML OUT_DIR [NAME=VALUE ...]   (backend parameters)

OUT_DIR/lags.json: per minute and over all poses, the time from when a pose's scan ended to when
the pose was there, less the smallest there was (the scan is handed over that much later). Takes as
long as the log.
"""
import json
from pathlib import Path
import sys
import time

import numpy as np
from soak import parameters
import yaml


def main():
    from lidarslam import live
    bag, odometry, backend, out = sys.argv[1:5]
    odometry = dict(parameters(odometry))
    odometry['lidar_timestamps.force_relative'] = True
    backend = dict(parameters(backend))
    backend.update({k: yaml.safe_load(v) for k, v in (a.split('=', 1) for a in sys.argv[5:])})
    arrived = []
    make = live.Session.__init__

    def init(self, *args, on_pose=None, **kwargs):
        def record(pose):
            arrived.append((pose['stamp_sec'], time.monotonic()))
            on_pose(pose)
        make(self, *args, on_pose=record, **kwargs)
    live.Session.__init__ = init
    live.replay(bag, odometry, backend, out, realtime=True)
    stamp, wall = np.array(arrived).T
    late = 1e3 * ((wall - wall[0]) - (stamp - stamp[0]))
    late -= late.min()
    minute = ((stamp - stamp[0]) // 60).astype(int)

    def row(values):
        return {'p50_ms': round(float(np.median(values)), 1),
                'p99_ms': round(float(np.percentile(values, 99)), 1),
                'max_ms': round(float(values.max()), 1),
                'under_100_ms': round(float((values < 100).mean()), 5)}
    result = {'all': row(late),
              'minutes': [{'minute': int(m), **row(late[minute == m])} for m in np.unique(minute)]}
    (Path(out) / 'lags.json').write_text(json.dumps(result, indent=1) + '\n')
    print(json.dumps(result['all']))


if __name__ == '__main__':
    main()
