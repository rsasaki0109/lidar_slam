#!/usr/bin/env python3
"""Height drift of an odometry run against a reference height (bench_report/data/height_drift_2026-12-15/plan.txt).

  p17_height_drift.py EST_tum.txt --ref REF --kind boreas|tum|xyz|flat [--json OUT]

Both the estimate's odom frame and the reference are gravity-aligned (z up), so the height needs no alignment: only
the time match. A rotation about the vertical does not change z.
  kind boreas: applanix lidar_poses.csv (GPSTime us, easting, northing, altitude)
  kind tum:    t x y z ... (FoMo gt.txt)
  kind xyz:    t x y z (SubSurfaceGeoRobo score.reftraj.txt)
  kind flat:   no file; the reference height is constant (a boat on water; the tide is ignored)
Height error e(t) = (z_est(t) - z_est(t0)) - (z_ref(t) - z_ref(t0)). Path s = horizontal path of the reference
(of the estimate for flat). Reported:
  end_pct        e at the end / s at the end, in %
  slope_pct      least-squares fit e = a x_est + b y_est + c s (x, y: the estimate's own horizontal position,
                 relative to its start): c in % = height drift per distance travelled; a, b = a constant tilt of the
                 odom frame (deg), which only moves the height with where the vehicle is, not with how far it went
  tilt_deg       the tilt of that fit, sqrt(a^2 + b^2) as an angle
  seg100_pct     mean over 100-m segments (every pose a start) of (dz_est - dz_ref) / 100 m, signed
  max_abs_m      largest |e|
  resid_m        RMS of the fit residual
"""
import argparse
import json

import numpy as np


def load_ref(path, kind):
    if kind == 'boreas':
        a = np.loadtxt(path, delimiter=',', skiprows=1, usecols=(0, 1, 2, 3))
        return a[:, 0] * 1e-6, a[:, 1:4]
    a = np.loadtxt(path, usecols=(0, 1, 2, 3))
    return a[:, 0], a[:, 1:4]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('est')
    ap.add_argument('--ref')
    ap.add_argument('--kind', required=True, choices=['boreas', 'tum', 'xyz', 'flat'])
    ap.add_argument('--t-min', type=float, help='use only estimate stamps from this time on (seconds of its own clock)')
    ap.add_argument('--t-max', type=float)
    ap.add_argument('--json')
    a = ap.parse_args()
    est = np.loadtxt(a.est, usecols=(0, 1, 2, 3))
    if a.t_min is not None:
        est = est[est[:, 0] >= a.t_min]
    if a.t_max is not None:
        est = est[est[:, 0] <= a.t_max]
    t, pe = est[:, 0], est[:, 1:4]
    if a.kind == 'flat':
        pr = np.column_stack([pe[:, 0], pe[:, 1], np.zeros(len(t))])
    else:
        tr, p = load_ref(a.ref, a.kind)
        ok = (t >= tr[0]) & (t <= tr[-1])
        t, pe = t[ok], pe[ok]
        pr = np.column_stack([np.interp(t, tr, p[:, k]) for k in range(3)])
    e = (pe[:, 2] - pe[0, 2]) - (pr[:, 2] - pr[0, 2])
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pr[:, :2], axis=0), axis=1))])
    X = np.column_stack([pe[:, 0] - pe[0, 0], pe[:, 1] - pe[0, 1], s])
    coef, *_ = np.linalg.lstsq(X, e, rcond=None)
    resid = e - X @ coef
    seg = []
    j = 0
    for i in range(len(s)):
        while j < len(s) and s[j] - s[i] < 100:
            j += 1
        if j >= len(s):
            break
        seg.append(((pe[j, 2] - pe[i, 2]) - (pr[j, 2] - pr[i, 2])) / (s[j] - s[i]) * 100)
    out = dict(est=a.est, kind=a.kind, n=int(len(t)), path_m=float(s[-1]), duration_s=float(t[-1] - t[0]),
               end_m=float(e[-1]), end_pct=float(e[-1] / s[-1] * 100) if s[-1] > 0 else None,
               slope_pct=float(coef[2] * 100), tilt_deg=float(np.degrees(np.arctan(np.hypot(coef[0], coef[1])))),
               seg100_pct=float(np.mean(seg)) if seg else None, max_abs_m=float(np.abs(e).max()),
               resid_m=float(np.sqrt(np.mean(resid ** 2))))
    if a.json:
        json.dump(out, open(a.json, 'w'), indent=1)
    print(json.dumps(out))


if __name__ == '__main__':
    main()
