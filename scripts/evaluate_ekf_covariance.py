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
#    copyright notice, this list of conditions and the following disclaimer
#    in the documentation and/or other materials provided with the distribution.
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
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
# WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
# OF SUCH DAMAGE.

r"""
Check RKO-LIO's twist covariance in a robot_localization EKF against ground truth.

Runs RKO-LIO over a bag once (cached), then replays its twist and simulated position fixes (the
ground truth plus white noise, 1 Hz) through ``ekf_node`` in lock-step: one scan at a time,
waiting for the filter's answer, so the result does not depend on the machine's speed. The fixes
stop for part of every period. During these outages the filter runs on the twist alone, and its
position covariance should describe the error it makes.

``--order live`` gives each fix a time inside a scan and delivers it before that scan's twist, as
on a robot, where the twist is known only once its scan has been registered. ``--order stamp``
delivers everything in the order of the stamps.

Per time since the last fix it reports the horizontal error, the filter's own standard
deviation, the normalized squared error (NEES / 2, 1 when consistent) and how often the ground
truth lies in the filter's 95 % ellipse.
The negative log-likelihood (NLL, lower is better) also counts against an ellipse that is larger
than the error calls for. ``--constant-from`` compares with one fixed covariance for every scan.
Each run's estimates are saved as ``ekf_SCALE_PHASE.npz``.

    source /opt/ros/jazzy/setup.bash    # with ros-jazzy-robot-localization
    ROS_DOMAIN_ID=77 python3 scripts/evaluate_ekf_covariance.py --bag ~/urbannav_dl/bag \
      --params ros/lidarslam/param/rko_lio_urbannav_hk.yaml --gt ~/urbannav_dl/gt_enu_tum.txt \
      --scale 1e-5 2.4e-5 --out /tmp/ekf_check

Use a ROS_DOMAIN_ID of its own: the script publishes /clock.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
BINS = ((0.0, 1.2), (4.0, 6.0), (9.0, 11.0), (28.0, 31.0))
WARM_UP_S = 60.0  # fixes without outages, and no evaluation


def run_odometry(bag, params_path, cache):
    """Run RKO-LIO with a twist covariance scale of 1 and save what the filter needs."""
    from lidarslam import odometry
    params = odometry.load_parameters(params_path)
    params.update(point_to_plane_diagnostics=True, twist_covariance_scale=1.0)
    rows = []
    odometry.drive(bag, params, lambda out, _state: rows.append(
        (out['time_ns'], out['pose'], [*out['velocity'], *out['angular_velocity']],
         out['twist_covariance'])))
    np.savez(cache, time_ns=np.array([r[0] for r in rows], np.int64),
             pose=np.array([r[1] for r in rows]), twist=np.array([r[2] for r in rows]),
             twist_covariance=np.array([r[3] for r in rows]))


def stamps(time_ns, mode):
    """Stamp of each scan's twist from the second on: its interval's start or its end."""
    return time_ns[:-1] if mode == 'start' else time_ns[1:]


def constant_covariance(twist_covariance):
    """Diagonal covariance with each axis's median variance, for a filter with one fixed value."""
    variances = np.diagonal(np.asarray(twist_covariance).reshape(-1, 6, 6), axis1=1, axis2=2)
    return np.diag(np.median(variances, axis=0))


def fix_due(previous_s, now_s, period, on, phase):
    """Whether a 1 Hz fix falls in this scan and outside an outage."""
    return int(now_s) != int(previous_s) and (
        now_s < WARM_UP_S or (now_s + phase) % period < on)


def start_yaw(time_s, positions, gt_s, gt_p, seconds=120.0):
    """Heading of the odometry frame in the ground truth's, from the first part of the drive."""
    sel = (gt_s > 0) & (gt_s < seconds)
    a = np.stack([np.interp(gt_s[sel], time_s, positions[:, k]) for k in (0, 1)], 1)
    b = gt_p[sel, :2]
    a, b = a - a.mean(0), b - b.mean(0)
    return float(np.arctan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a * b)))


def summarize(rows):
    """Statistics per time since the last fix; rows: since, ex, ey, cxx, cxy, cyy."""
    out = []
    for low, high in BINS:
        r = rows[(rows[:, 0] >= low) & (rows[:, 0] < high)]
        if len(r) < 3:
            continue
        cov = np.stack([r[:, [3, 4]], r[:, [4, 5]]], 1)
        d2 = np.einsum('ni,nij,nj->n', r[:, 1:3], np.linalg.inv(cov), r[:, 1:3])
        out.append({'since_fix_s': [low, high], 'samples': len(r),
                    'error_rms_m': float(np.sqrt(np.mean(np.sum(r[:, 1:3] ** 2, 1)))),
                    'sigma_m': float(np.sqrt(np.mean(r[:, 3] + r[:, 5]))),
                    'nees': float(d2.mean() / 2), 'in_95_percent': float(np.mean(d2 < 5.991)),
                    'nll': float(np.mean(d2 + np.log(np.linalg.det(cov))) / 2
                                 + np.log(2 * np.pi))})
    return out


def evaluate(stamp_s, position, covariance, fix_s, gt_s, gt_p):
    """Compare the filter's output with the ground truth: one row per ground-truth sample."""
    rows = []
    for s, p in zip(gt_s, gt_p):
        k = int(np.searchsorted(stamp_s, s))
        if s <= WARM_UP_S or k >= len(stamp_s) or stamp_s[k] - stamp_s[k - 1] > 0.5:
            continue
        w = (s - stamp_s[k - 1]) / (stamp_s[k] - stamp_s[k - 1])
        e = (1 - w) * position[k - 1] + w * position[k] - p
        c = covariance[k]
        rows.append((s - fix_s[fix_s <= s][-1], e[0], e[1], c[0, 0], c[0, 1], c[1, 1]))
    return np.array(rows)


class Filter:
    """An ekf_node fed one scan at a time under simulated time."""

    def __init__(self, params, out, start_ns):
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        self._types = TwistWithCovarianceStamped, PoseWithCovarianceStamped, Clock
        self._spin = rclpy.spin_once
        self._node = rclpy.create_node('ekf_covariance_check')
        self.answers = {}  # by stamp; a corrected answer replaces the earlier one
        self._received = 0
        self._newest_ns = 0
        self._node.create_subscription(Odometry, '/odometry/filtered', self._keep, 100)
        self._twist = self._node.create_publisher(
            TwistWithCovarianceStamped, params['twist0'], 50)
        self._fix = self._node.create_publisher(PoseWithCovarianceStamped, params['pose0'], 50)
        self._clock = self._node.create_publisher(Clock, '/clock', 10)
        path = Path(f'{out}.yaml')
        path.write_text(yaml.safe_dump({'ekf_filter_node': {'ros__parameters': params}}))
        prefix = subprocess.run(['ros2', 'pkg', 'prefix', 'robot_localization'], check=True,
                                capture_output=True, text=True).stdout.strip()
        with open(f'{out}.log', 'w', encoding='utf-8') as log:
            self._process = subprocess.Popen(
                [f'{prefix}/lib/robot_localization/ekf_node', '--ros-args',
                 '-r', '__node:=ekf_filter_node', '--params-file', str(path)],
                stdout=log, stderr=subprocess.STDOUT)
        end = time.monotonic() + 20.0
        while not (self._node.count_publishers('/odometry/filtered') and all(
                p.get_subscription_count() for p in (self._twist, self._fix, self._clock))):
            if time.monotonic() > end:
                self.close()
                raise RuntimeError(f'ekf_node did not start; see {out}.log')
            self.tick(start_ns)  # ekf_node waits for the clock before it subscribes
            self._spin(self._node, timeout_sec=0.05)

    def _keep(self, m):
        p = m.pose.pose.position
        self._received += 1
        self.answers[m.header.stamp.sec * 10**9 + m.header.stamp.nanosec] = (
            [p.x, p.y, p.z], np.array(m.pose.covariance).reshape(6, 6)[:3, :3])

    def tick(self, now_ns):
        """Publish the simulated time."""
        message = self._types[2]()
        message.clock.sec, message.clock.nanosec = divmod(int(now_ns), 10**9)
        self._clock.publish(message)

    def _stamped(self, kind, stamp_ns, frame):
        message = kind()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(int(stamp_ns), 10**9)
        message.header.frame_id = frame
        return message

    def fix(self, stamp_ns, position, sigma):
        """Publish a position fix."""
        self._newest_ns = max(self._newest_ns, int(stamp_ns))
        m = self._stamped(self._types[1], stamp_ns, 'odom')
        m.pose.pose.orientation.w = 1.0
        p = m.pose.pose.position
        p.x, p.y, p.z = (float(v) for v in position)
        m.pose.covariance = np.diag([sigma ** 2] * 3 + [0.0] * 3).ravel()
        self._fix.publish(m)

    def twist(self, stamp_ns, twist, covariance, now_ns):
        """Publish a twist and wait for the filter's answer to all it was sent."""
        self._newest_ns = max(self._newest_ns, int(stamp_ns))
        m = self._stamped(self._types[0], stamp_ns, 'base_link')
        v, w = m.twist.twist.linear, m.twist.twist.angular
        v.x, v.y, v.z, w.x, w.y, w.z = (float(x) for x in twist)
        m.twist.covariance = np.asarray(covariance, float).ravel()
        self._twist.publish(m)
        time.sleep(0.0004)
        end = time.monotonic() + 2.0
        step = 0
        # The third answer from now on was computed after the twist arrived.
        enough = self._received + 3
        while self._newest_ns not in self.answers or self._received < enough:
            if time.monotonic() > end:
                raise RuntimeError(f'ekf_node gave no output for stamp {self._newest_ns}')
            self.tick(now_ns + min(step, 9) * 10**7)
            step += 1
            self._spin(self._node, timeout_sec=0.004)

    def close(self):
        """Stop the filter."""
        self._process.terminate()
        self._process.wait()
        self._node.destroy_node()


def replay(odom, gt_s, gt_p, config, scale, phase, args, out):
    """Run the filter over the drive; return evaluation rows."""
    t = odom['time_ns']
    time_s = (t - t[0]) * 1e-9
    params = dict(config)
    first = [float(np.interp(0.0, gt_s, gt_p[:, k])) for k in range(3)]
    params.update(
        use_sim_time=True, frequency=100.0, permit_corrected_publication=True,
        twist0='/ekf_check/twist', pose0='/ekf_check/fix',
        initial_state=first + [0.0, 0.0, start_yaw(time_s, odom['pose'], gt_s, gt_p)] + [0.0] * 9,
        initial_estimate_covariance=[1.0] * 3 + [1e-3, 1e-3, 1e-2] + [1.0] * 9)
    if args.process_noise == 'default':
        params.pop('process_noise_covariance')
    rng = np.random.default_rng(int(phase) + 1)
    twist_stamps = stamps(t, args.stamp)
    fixes = []
    ekf = Filter(params, out, int(t[0]) - 10**9)
    try:
        for i, stamp in enumerate(twist_stamps, start=1):
            if fix_due(time_s[i - 1], time_s[i], args.period, args.on, phase):
                at = int(stamp)
                if args.order == 'live':
                    at = int(t[i - 1] + rng.uniform(0.1, 0.9) * (t[i] - t[i - 1]))
                s = (at - t[0]) * 1e-9
                truth = np.array([np.interp(s, gt_s, gt_p[:, k]) for k in range(3)])
                ekf.fix(at, truth + rng.normal(0.0, args.fix_sigma, 3), args.fix_sigma)
                fixes.append(s)
            ekf.twist(stamp, odom['twist'][i], odom['twist_covariance'][i] * scale, int(t[i]))
    finally:
        ekf.close()
    keys = sorted(ekf.answers)
    run = {'time_s': (np.array(keys) - t[0]) * 1e-9,
           'position': np.array([ekf.answers[k][0] for k in keys]),
           'covariance': np.array([ekf.answers[k][1] for k in keys]), 'fix_s': np.array(fixes)}
    np.savez(f'{out}.npz', **run)
    return evaluate(run['time_s'], run['position'], run['covariance'], run['fix_s'], gt_s, gt_p)


def markdown(results):
    """Render the results as a table."""
    lines = ['| Scale | Since the last fix | Samples | Error rms | Filter sigma | NEES / 2 | '
             'In the 95 % ellipse | NLL |', '|---|---|---|---|---|---|---|---|']
    for scale, rows in results.items():
        for r in rows:
            low, high = r['since_fix_s']
            lines.append(f'| {scale} | {low:g}-{high:g} s | {r["samples"]} | '
                         f'{r["error_rms_m"]:.2f} m | {r["sigma_m"]:.2f} m | {r["nees"]:.1f} | '
                         f'{100 * r["in_95_percent"]:.0f} % | {r["nll"]:.2f} |')
    return '\n'.join(lines) + '\n'


def main(argv=None):
    """Run the odometry, the filter runs and the evaluation."""
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n')[0])
    parser.add_argument('--bag', required=True, type=Path)
    parser.add_argument('--params', required=True, type=Path, help='RKO-LIO parameters')
    parser.add_argument('--gt', required=True, type=Path, help='TUM ground truth')
    parser.add_argument('--out', required=True, type=Path, help='output directory')
    parser.add_argument('--ekf-params', type=Path,
                        default=ROOT / 'ros/lidarslam/param/ekf_rko_lio.yaml')
    parser.add_argument('--scale', type=float, nargs='+', default=[1e-5, 2.4e-5],
                        help='twist_covariance_scale values; 0 sends an all-zero covariance')
    parser.add_argument('--constant-from', type=Path, metavar='NPZ',
                        help='send every scan the per-axis median covariance of this '
                             'odometry_twist.npz (times the scale) instead of its own')
    parser.add_argument('--stamp', choices=('start', 'end'), default='start',
                        help="stamp each twist with its interval's start, or its end as published")
    parser.add_argument('--order', choices=('stamp', 'live'), default='live',
                        help='delivery order of fixes and twists (see above)')
    parser.add_argument('--process-noise', choices=('file', 'default'), default='file',
                        help="the parameter file's process noise, or robot_localization's default")
    parser.add_argument('--fix-sigma', type=float, default=0.1, help='noise of the fixes (m)')
    parser.add_argument('--period', type=float, default=60.0, help='outage period (s)')
    parser.add_argument('--on', type=float, default=30.0, help='fixes in each period (s)')
    parser.add_argument('--phases', type=float, nargs='+', default=[0.0, 15.0, 30.0, 45.0],
                        help='shifts of the outages (s), pooled')
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    cache = args.out / 'odometry_twist.npz'
    if not cache.exists():
        run_odometry(args.bag, args.params, cache)
    with np.load(cache) as data:
        odom = {name: data[name] for name in data.files}
    odom['twist_covariance'] = odom['twist_covariance'].reshape(-1, 6, 6)
    if args.constant_from:
        with np.load(args.constant_from) as data:
            fixed = constant_covariance(data['twist_covariance'])
        odom['twist_covariance'] = np.broadcast_to(fixed, odom['twist_covariance'].shape)
    gt = np.loadtxt(args.gt, comments='#')
    gt_s = (np.round(gt[:, 0] * 1e9).astype(np.int64) - odom['time_ns'][0]) * 1e-9
    config = yaml.safe_load(args.ekf_params.read_text())['ekf_filter_node']['ros__parameters']
    import rclpy
    rclpy.init()
    results = {}
    for scale in args.scale:
        rows = [replay(odom, gt_s, gt[:, 1:4], config, scale, phase, args,
                       args.out / f'ekf_{scale:g}_{phase:g}') for phase in args.phases]
        results[f'{scale:g}'] = summarize(np.concatenate(rows))
    rclpy.shutdown()
    (args.out / 'ekf_covariance.json').write_text(json.dumps(results, indent=2) + '\n')
    text = markdown(results)
    (args.out / 'ekf_covariance.md').write_text(text)
    print(text, end='')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
