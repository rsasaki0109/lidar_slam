"""Does a long session get slower or bigger? Processing time per scan and memory over a whole log.

  soak.py BAG ODOMETRY_YAML BACKEND_YAML OUT_DIR [--store STORE] [--drop-covered] [--spill]
          [--set NAME=VALUE ...]

Plays the log as fast as it goes. Per minute of data, OUT_DIR/soak.jsonl gets the CPU and wall
time per scan (a session is behind when that passes the scan period), the longest single
scan, the memory in use, and the submaps; the last line is what finishing took.
"""
import argparse
import json
from pathlib import Path
import time

import yaml

WINDOW_SEC = 60.0


def rss_mib():
    for line in open('/proc/self/status'):
        if line.startswith('VmRSS'):
            return int(line.split()[1]) / 1024


def parameters(path):
    data = yaml.safe_load(open(path))
    node = next(iter(data.values())) if len(data) == 1 else data
    return node.get('ros__parameters', node)


def main():
    from lidarslam.io import SensorLog
    from lidarslam.live import Session
    parser = argparse.ArgumentParser()
    for name in ('bag', 'odometry', 'backend', 'out'):
        parser.add_argument(name)
    parser.add_argument('--store')
    parser.add_argument('--drop-covered', action='store_true')
    parser.add_argument('--spill', action='store_true')
    parser.add_argument('--set', nargs='*', default=[])
    parser.add_argument('--odometry-set', nargs='*', default=[])
    parser.add_argument('--minutes', type=float, default=1e9)
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    backend = dict(parameters(args.backend))
    backend.update({k: yaml.safe_load(v) for k, v in (item.split('=', 1) for item in args.set)})
    odometry = dict(parameters(args.odometry))
    odometry.update({k: yaml.safe_load(v) for k, v in
                     (item.split('=', 1) for item in args.odometry_set)})
    session = Session(odometry, backend, out, store=args.store,
                      drop_covered=args.drop_covered, spill_clouds=args.spill)
    first = None
    window = {'scans': 0, 'cpu': 0.0, 'wall': 0.0, 'max': 0.0}
    began = time.monotonic()
    submaps = 0
    with SensorLog(args.bag) as log, (out / 'soak.jsonl').open('w') as rows:
        for record in log.records([session.lidar_topic, session.imu_topic]):
            now = record.log_time_ns * 1e-9
            first = now if first is None else first
            if now - first > args.minutes * 60:
                break
            cpu, wall = time.process_time(), time.monotonic()
            if record.topic == session.imu_topic:
                session.add_imu(record.message)
            else:
                session.add_lidar(record.message)
                window['scans'] += 1
            spent = time.monotonic() - wall
            window['cpu'] += time.process_time() - cpu
            window['wall'] += spent
            window['max'] = max(window['max'], spent)
            if now - first >= WINDOW_SEC * window.get('until', 1):
                scans = max(window['scans'], 1)
                if len(session.poses):
                    submaps = session.poses[-1].get('submaps', submaps)
                row = {'data_min': round((now - first) / 60, 1),
                       'cpu_ms_per_scan': round(1e3 * window['cpu'] / scans, 2),
                       'wall_ms_per_scan': round(1e3 * window['wall'] / scans, 2),
                       'max_ms': round(1e3 * window['max'], 1), 'rss_mib': round(rss_mib(), 1),
                       'submaps': submaps, 'wall_s': round(time.monotonic() - began, 1)}
                print(json.dumps(row), file=rows, flush=True)
                window = {'scans': 0, 'cpu': 0.0, 'wall': 0.0, 'max': 0.0,
                          'until': int((now - first) // WINDOW_SEC) + 1}
        cpu, wall = time.process_time(), time.monotonic()
        session.finish()
        print(json.dumps({'finish_cpu_s': round(time.process_time() - cpu, 1),
                          'finish_wall_s': round(time.monotonic() - wall, 1),
                          'rss_mib': round(rss_mib(), 1)}), file=rows, flush=True)


if __name__ == '__main__':
    main()
