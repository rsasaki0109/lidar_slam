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

r"""Check an odometry's per-scan pose covariance against ground truth.

The RKO-LIO fork with ``point_to_plane_diagnostics=true`` reports each scan's pose
covariance as the inverse of the final point-to-plane Hessian, ``H^-1``: translation first,
then rotation, on world-aligned axes about the sensor. ``H`` is not divided by a measurement
noise variance, so the covariance has a shape but no metric scale. This tool measures that
scale and how far the covariance can be trusted, from errors that need no frame alignment:

* **Along-track.** Over windows of ``--horizons`` seconds between ground-truth samples, the
  error of the travelled 3D distance, ``|dp_odom| - |dp_gt|``, against the summed per-scan
  variance along the direction of travel, ``sum u^T Sigma_tt u``. A distance does not depend
  on the frame, so neither a heading nor a tilt of the odometry frame enters it.
* **Yaw** (when the ground truth carries orientations): the error of the yaw change over the
  window against the summed ``Sigma_yaw``.

Per horizon it reports the scale ``s = mean(e^2) / mean(predicted)`` that would make the
covariance consistent (mean NEES 1). If the per-scan errors were independent, ``s`` would be
the same at every horizon; it rises when they are correlated. A line fit of mean(e^2) on the
mean prediction gives the ground truth's own noise floor as its intercept. At the shortest
horizon the windows are split into thirds by their predicted variance: if the covariance's
size ranks the errors, the NEES (with that horizon's scale) is about the same in each third.

Input: ``odometry.npz`` as written by
``tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py`` (``time_ns``, ``pose``
as x y z qx qy qz qw, ``covariance`` 6x6 per scan) and a TUM ground truth. An identity
orientation (or a non-unit quaternion) on every TUM row means "no orientation"; the yaw check
is then skipped.

    python3 scripts/evaluate_covariance_consistency.py --odometry /tmp/urbannav_cov/odometry.npz \
      --gt ~/urbannav_dl/gt_enu_tum.txt --out-json cov.json --out-md cov.md
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def load_odometry(path):
    """Return times (s), positions, quaternions (x y z w) and 6x6 covariances."""
    data = np.load(path)
    pose = np.asarray(data['pose'], float)
    cov = np.asarray(data['covariance'], float).reshape(-1, 6, 6)
    return np.asarray(data['time_ns'], np.int64) * 1e-9, pose[:, :3], pose[:, 3:7], cov


def load_tum(path):
    """Return times, positions and quaternions (None when every row is the identity)."""
    rows = np.loadtxt(path, comments='#', ndmin=2)
    quat = rows[:, 4:8] if rows.shape[1] >= 8 else None
    if quat is not None and (np.allclose(np.abs(quat), [0.0, 0.0, 0.0, 1.0])
                             or not np.allclose(np.linalg.norm(quat, axis=1), 1.0, atol=1e-3)):
        quat = None  # identity on every row, or not unit quaternions (e.g. all zeros)
    return rows[:, 0], rows[:, 1:4], quat


def yaw_of(quat):
    """Unwrapped yaw (rad) of quaternions given as x y z w."""
    x, y, z, w = np.asarray(quat, float).T
    return np.unwrap(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def window_pairs(gt_t, horizon, tolerance=0.2):
    """Non-overlapping pairs of ground-truth indices about ``horizon`` seconds apart."""
    pairs, a = [], 0
    while a < len(gt_t):
        b = int(np.searchsorted(gt_t, gt_t[a] + horizon - 1e-6))
        if b >= len(gt_t):
            break
        if abs(gt_t[b] - gt_t[a] - horizon) <= tolerance:
            pairs.append((a, b))
        a = b
    return pairs


def along_track(odom, gt, horizon, min_distance):
    """Return (error, predicted variance, distance) per window."""
    t, pos, _quat, cov = odom
    gt_t, gt_p, _gt_q = gt

    def at(time):
        return np.array([np.interp(time, t, pos[:, k]) for k in range(3)])

    out = []
    for a, b in window_pairs(gt_t, horizon):
        dg = gt_p[b] - gt_p[a]
        if np.linalg.norm(dg) < min_distance:
            continue
        do = at(gt_t[b]) - at(gt_t[a])
        u = do / np.linalg.norm(do)
        sel = (t > gt_t[a]) & (t <= gt_t[b])
        if not sel.any():
            continue
        pred = float(np.einsum('i,nij,j->', u, cov[sel, :3, :3], u))
        out.append((np.linalg.norm(do) - np.linalg.norm(dg), pred, np.linalg.norm(dg)))
    return np.array(out).reshape(-1, 3)


def yaw_change(odom, gt, horizon):
    """Return (error, predicted variance) of the yaw change per window."""
    t, _pos, quat, cov = odom
    gt_t, _gt_p, gt_q = gt
    yaw, gt_yaw = yaw_of(quat), yaw_of(gt_q)
    out = []
    for a, b in window_pairs(gt_t, horizon):
        sel = (t > gt_t[a]) & (t <= gt_t[b])
        if not sel.any():
            continue
        do = np.interp(gt_t[b], t, yaw) - np.interp(gt_t[a], t, yaw)
        out.append((do - (gt_yaw[b] - gt_yaw[a]), float(cov[sel, 5, 5].sum())))
    return np.array(out).reshape(-1, 2)


def horizon_rows(windows):
    """Per-horizon statistics of (error, predicted) windows."""
    rows = []
    for horizon, w in windows.items():
        if len(w) < 3:
            continue
        err, pred = w[:, 0], w[:, 1]
        rows.append({'horizon_s': horizon, 'windows': int(len(w)),
                     'error_mean': float(err.mean()),
                     'error_rms': float(np.sqrt(np.mean(err ** 2))),
                     'predicted_mean': float(pred.mean()),
                     'scale': float(np.mean(err ** 2) / pred.mean())})
    return rows


def noise_floor_fit(rows):
    """Fit mean(e^2) = s * predicted + floor over the horizons."""
    if len(rows) < 2:
        return None
    a = np.array([[r['predicted_mean'], 1.0] for r in rows])
    y = np.array([r['error_rms'] ** 2 for r in rows])
    scale, floor = np.linalg.lstsq(a, y, rcond=None)[0]
    return {'scale': float(scale), 'floor': float(floor)}


def growth_exponent(rows):
    """Exponent of error rms against horizon (0.5: independent increments, 1: a rate error)."""
    if len(rows) < 2:
        return None
    h = np.log([r['horizon_s'] for r in rows])
    e = np.log([max(r['error_rms'], 1e-12) for r in rows])
    return float(np.polyfit(h, e, 1)[0])


def terciles(window, scale):
    """NEES (with ``scale``) in each third of the windows by predicted variance."""
    err, pred = window[:, 0], window[:, 1]
    edges = np.quantile(pred, [0.0, 1 / 3, 2 / 3, 1.0])
    out = []
    for k, name in enumerate(('low', 'middle', 'high')):
        sel = (pred >= edges[k]) & (pred <= edges[k + 1]) if k == 2 else \
            (pred >= edges[k]) & (pred < edges[k + 1])
        if sel.sum() < 2:
            continue
        out.append({'third': name, 'windows': int(sel.sum()),
                    'predicted_mean': float(pred[sel].mean()),
                    'error_rms': float(np.sqrt(np.mean(err[sel] ** 2))),
                    'nees': float(np.mean(err[sel] ** 2 / (scale * pred[sel])))})
    return out


def evaluate(odom, gt, horizons, min_distance):
    """Return the report dictionary."""
    t = odom[0]
    keep = (gt[0] > t[0]) & (gt[0] < t[-1])
    gt = (gt[0][keep], gt[1][keep], None if gt[2] is None else gt[2][keep])
    report = {'scans': int(len(t)), 'ground_truth_samples': int(keep.sum())}
    along = {h: along_track(odom, gt, h, min_distance) for h in horizons}
    rows = horizon_rows(along)
    report['along_track'] = {
        'horizons': rows, 'noise_floor_fit': noise_floor_fit(rows),
        'growth_exponent': growth_exponent(rows),
        'terciles': terciles(along[rows[0]['horizon_s']], rows[0]['scale']) if rows else []}
    if gt[2] is not None:
        yaw = {h: yaw_change(odom, gt, h) for h in horizons}
        yrows = horizon_rows(yaw)
        report['yaw'] = {'horizons': yrows, 'growth_exponent': growth_exponent(yrows)}
    return report


def markdown(report):
    """Render the report as Markdown tables."""
    lines = [f'Scans: {report["scans"]}, ground-truth samples: {report["ground_truth_samples"]}',
             '', '### Along-track distance', '',
             '| Horizon (s) | Windows | Error mean (m) | Error rms (m) | Predicted (H^-1) | '
             'Scale s |', '|---|---|---|---|---|---|']
    for r in report['along_track']['horizons']:
        lines.append(f'| {r["horizon_s"]:g} | {r["windows"]} | {r["error_mean"]:.4f} | '
                     f'{r["error_rms"]:.4f} | {r["predicted_mean"]:.4g} | {r["scale"]:.3g} |')
    fit = report['along_track']['noise_floor_fit']
    if fit:
        floor = np.sqrt(max(fit['floor'], 0.0))
        lines += ['', f'Fit over horizons: s = {fit["scale"]:.3g}, ground-truth noise floor '
                  f'{floor:.3f} m rms; error growth exponent '
                  f'{report["along_track"]["growth_exponent"]:.2f} (0.5: independent scans).']
    if report['along_track']['terciles']:
        lines += ['', '| Third by predicted variance | Windows | Predicted | Error rms (m) '
                  '| NEES |',
                  '|---|---|---|---|---|']
        for r in report['along_track']['terciles']:
            lines.append(f'| {r["third"]} | {r["windows"]} | {r["predicted_mean"]:.4g} | '
                         f'{r["error_rms"]:.4f} | {r["nees"]:.2f} |')
    if 'yaw' in report:
        lines += ['', '### Yaw change', '',
                  '| Horizon (s) | Windows | Error rms (deg) | Predicted (H^-1) | Scale s |',
                  '|---|---|---|---|---|']
        for r in report['yaw']['horizons']:
            lines.append(f'| {r["horizon_s"]:g} | {r["windows"]} | '
                         f'{np.degrees(r["error_rms"]):.3f} | {r["predicted_mean"]:.4g} | '
                         f'{r["scale"]:.3g} |')
    return '\n'.join(lines) + '\n'


def main(argv=None):
    """Evaluate and write JSON and Markdown."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--odometry', required=True, type=Path, help='odometry.npz')
    parser.add_argument('--gt', required=True, type=Path, help='TUM ground truth')
    parser.add_argument('--horizons', default='1,2,3,5,10', help='window lengths (s)')
    parser.add_argument('--min-distance', type=float, default=1.0,
                        help='skip windows shorter than this (m): no direction of travel')
    parser.add_argument('--out-json', type=Path)
    parser.add_argument('--out-md', type=Path)
    args = parser.parse_args(argv)
    horizons = [float(v) for v in args.horizons.split(',')]
    report = evaluate(load_odometry(args.odometry), load_tum(args.gt), horizons,
                      args.min_distance)
    text = markdown(report)
    if args.out_json:
        args.out_json.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    if args.out_md:
        args.out_md.write_text(text, encoding='utf-8')
    print(text, end='')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
