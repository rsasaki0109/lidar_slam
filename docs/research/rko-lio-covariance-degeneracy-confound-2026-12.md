# RKO-LIO's pose covariance does not carry corridor degeneracy (2026-12)

## Finding

The backend classifies degeneracy from RKO-LIO's odometry pose covariance
(`odometry_covariance_localizability.hpp`, used by `use_odom_input` and the
offline runner). That covariance is the inverse of the final ICP Hessian `H`.
This `H` cannot show the degeneracy of a corridor. On HILTI 2022 exp07, what
it flags is mostly how far the sensor is from where the odometry started.

**Why.** RKO-LIO's ICP is point-to-point. `build_icp_linear_system` in
`Thirdparty/rko_lio/rko_lio/core/lio.cpp` sets each correspondence's residual
to `source - target` (a 3D vector) and its Jacobian to `[I, -hat(p)]`, where
`p` is the point in the world frame:

- **The translation block is always isotropic.** `H` is averaged over the
  correspondences, so `H_tt = I` exactly. The inverted covariances of exp07
  confirm it: the diagonal of the translation block is `[1, 1, 1]` and its
  off-diagonal terms are 0.
- **The rotation block grows with distance from the origin.** It is the mean
  of `|p|^2 I - p p^T` over world points. As the sensor moves away from the
  odometry origin, it grows with the square of that distance.
- **So the share falls with distance.** The share of `trace(H)` held by the
  weakest direction falls the farther the sensor walks, whatever the scene.
- **The weak direction is not the corridor.** Its eigenvector is a rotation
  about the world origin, which near the sensor looks like a translation
  across the line to the origin.

The research note on [degeneracy classification (Phase 1)](hilti-degeneracy-classification-phase1.md)
found that exp07's degenerate direction did not line up with the direction of
travel. It attributed this to a tangent-space convention. The cause is the
one above.

## Measurement

HILTI 2022 exp07 (long corridor, PandarXT-32), RKO-LIO with
`configs/hilti2022/rko_lio_hilti2022_pandar.yaml`. The run has 1321 scans and
1320 ICP solves. The path is 123 m long and ends 103 m from its start.

Two Hessians are classified by the same `analyzeLocalizability` (threshold
1.5e-5):

1. **RKO-LIO's covariance, inverted**, as the backend reads it.
2. **Point-to-plane against the local map.** Each scan is matched against the
   previous 40 scans, placed by the same odometry. A point keeps its match
   when its 10 nearest map points lie within 1 m and are flat (smallest PCA
   eigenvalue under 2 % of the sum). The Jacobian rows are `[n, p x n]`,
   with `p` relative to the sensor, as in X-ICP and Zhang et al.

| | RKO-LIO covariance | point-to-plane |
|---|---:|---:|
| Weakest share, 0–20 m from the start (median) | 4.3e-4 | 2.7e-4 |
| Weakest share, 20–50 m (median) | 4.5e-5 | 4.4e-4 |
| Weakest share, 50–103 m (median) | 1.2e-6 | 3.2e-4 |
| Scans below 1.5e-5: 0–20 / 20–50 / 50–103 m | 0 % / 31 % / 89 % | 0 % / 0 % / 0 % |
| Correlation of log share with log(1 + distance) | −0.88 | −0.04 |
| Weak direction vs. direction of travel, median \|cos\| | 0.03 | 0.89 |

- **The covariance path tracks distance.** Its weak rate rises with distance
  from the start. Its weak direction is perpendicular to the walk.
- **The point-to-plane path tracks the corridor.** Its weakest direction is
  along the corridor (median \|cos\| 0.89 with the direction of travel). Its
  share does not depend on distance.
- **Point-to-plane flags nothing on exp07.** Its lowest share is 3.5e-5,
  above the 1.5e-5 threshold. That threshold was calibrated on the
  covariance path (exp01 against exp07) and does not carry over.

## What it changes

- **Backend features fed by RKO-LIO's covariance.** These are the
  classification report (`degeneracy_diagnostics_csv_path`,
  `save_degeneracy_report`) and the covariance-weighted adjacent edges. They do
  not detect corridor degeneracy. They react to the distance from the
  odometry origin.
- **RKO-LIO's own degeneracy gates** (`degeneracy_aware_solve`,
  `degeneracy_persistence_gate`) read the same point-to-point `H`. They
  probably share the problem, but this note does not measure them.
- **The 1.5e-5 threshold.** It comes from that signal and needs a new
  calibration on a Hessian that carries the scene's geometry.
- **The synthetic fixtures and their tests are not affected.** They build a
  point-to-plane `H` (`synthetic_degeneracy_fixtures.hpp`).

## The fix in RKO-LIO: `point_to_plane_diagnostics`

RKO-LIO now has an option for this (`point_to_plane_diagnostics`, default
off), in `rko_lio/core/point_to_plane_diagnostics.hpp`. Set to `true`:

- **Normals.** The local map maintains per-voxel normals.
- **The Hessian.** After each registration, every keypoint whose nearest map
  point lies within `max_correspondence_distance`, in a voxel with a normal,
  adds `J^T J` with `J = [n, (p - c) x n]`. Here `c` is the sensor position,
  and the twist is about the sensor on world-aligned axes.
- **The covariance.** The pose covariance is filled from this Hessian
  instead of the ICP's.
- **The estimate does not change.** On exp07 the poses are byte-identical
  with and without the option.
- **The cost.** The ICP stage took 4.05 ms a scan instead of 2.70 ms.

The same exp07 run with the option on, classified by the backend's
`analyzeOdometryCovariance` unchanged:

| | covariance, option off | covariance, option on |
|---|---:|---:|
| Weakest share, 0–20 / 20–50 / 50–103 m (median) | 4.3e-4 / 4.5e-5 / 1.2e-6 | 4.5e-4 / 6.8e-4 / 4.6e-4 |
| Lowest weakest share | 5.0e-7 | 1.0e-4 |
| Scans below 1.5e-5 | 778 of 1320 | 0 |
| Correlation of log share with log(1 + distance) | −0.88 | −0.31 |
| Weak direction vs. direction of travel, median \|cos\| | 0.03 | 0.84 |

- **The weak direction is now the corridor's.** It lines up with the
  direction of travel.
- **The share no longer collapses with distance.** It stays between 1e-4
  and 6e-3.
- **The threshold has to be calibrated anew.** exp07's lowest share is
  1.0e-4, seven times the 1.5e-5 threshold, so nothing is flagged. A new
  threshold needs this signal on sequences with and without degeneracy,
  such as exp01 against a long tunnel.

## Reproduce

```bash
bash scripts/download_hilti2022.sh --sequence exp07 --no-convert --dest datasets/hilti2022
pip install ./lidarslam_core
g++ -std=c++14 -O2 -Igraph_based_slam/include -I/usr/include/eigen3 \
  tools/readme_media/degeneracy_demo/localizability_frames.cpp -o /tmp/localizability_frames
python3 tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py \
  --bag datasets/hilti2022/exp07_long_corridor.bag --tool /tmp/localizability_frames \
  --out /tmp/exp07_demo --compare-covariance
python3 tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py \
  --bag datasets/hilti2022/exp07_long_corridor.bag --tool /tmp/localizability_frames \
  --out /tmp/exp07_demo --source covariance --summary-only
```

- **The first command** writes `odometry.npz` (poses, covariances, deskewed
  scans), `localizability.csv` (point-to-plane), `covariance/localizability.csv`
  and a video.
- **The second command** reuses `odometry.npz` and prints the covariance
  path's summary.
- **With the option on.** Add `--rko-param point_to_plane_diagnostics=true`
  and use another `--out`, since `odometry.npz` is cached per directory.
- **The table** was computed from those two CSVs and the poses.
- **The odometry** takes about 50 s on 4 cores, and the point-to-plane
  analysis about 70 s.
