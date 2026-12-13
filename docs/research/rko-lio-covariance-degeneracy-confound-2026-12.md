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
- **A new threshold on the same share is not enough.** exp07's lowest share
  is 1.0e-4, seven times the 1.5e-5 threshold, so nothing is flagged. The
  next section shows that the share overlaps between exp01 and exp07 at any
  threshold, and replaces it with a translation-only metric.

## A translation-only metric, calibrated on exp01 and exp07

`lambda_i / trace(H)` mixes two units. The translation block of a
point-to-plane `H` comes from unit normals; the rotation block comes from
moment arms in metres. The rotation block dominates the trace, and by an
amount that depends on how far the walls are. So the share moves with the
size of the scene as well as with its geometry.

`analyzeTranslationObservability` (`localizability_analysis.hpp`) keeps the
units apart:

- **Marginalize the rotation.** It takes the Schur complement
  `S = H_tt - H_tr H_rr^-1 H_rt`: the information left on the translation
  once the rotation absorbs what it can. `S` does not change when the
  rotation is measured in other units.
- **Normalize by the translation block.** The metric is
  `lambda_min(S) / trace(H_tt)`. For unit normals, that is the share of the
  normals' weight that still constrains the weakest translation direction:
  1/3 at most (a closed room), near 0 along an ideal corridor.
- **Flag it.** The scan is translation-weak below
  `LocalizabilityThresholds::translation_weak_ratio`.

The backend computes it next to the six-direction classification, in
`analyzeOdometryCovariance`. The CSV gains six columns (`translation_valid`,
`translation_weakest_ratio`, `translation_weak` and the direction), and the
report gains `translation_valid_scans`, `translation_weak_scans` and
`translation_weak_ratio`. `scripts/summarize_degeneracy_csv.py` reads both
the old 54-column and the new 60-column CSV.

**Calibration.** RKO-LIO with `point_to_plane_diagnostics` on, on two HILTI
2022 sequences:

- **exp01:** construction site, 2276 scans, 168 m, the feature-rich control.
- **exp07:** the long corridor, 1321 scans, 123 m.

| | exp01 | exp07 | exp07, middle third of the path |
|---|---:|---:|---:|
| `lambda / trace(H)`: lowest / 1 % / median | 1.95e-4 / 2.23e-4 / 6.24e-4 | 1.02e-4 / 1.30e-4 / 4.88e-4 | median 2.23e-4 |
| translation metric: lowest / 1 % / median | 0.079 / 0.094 / 0.20 | 0.0036 / 0.0064 / 0.052 | — |

- **The six-direction share overlaps.** Half of exp07 lies above exp01's
  lowest value. The best cut, 2.0e-4, flags 0.04 % of exp01 but only 14 % of
  exp07 (43 % of its middle third).
- **The translation metric separates the two.** exp01 never goes below
  0.079.

| `translation_weak_ratio` | exp01 flagged | exp07 flagged | exp07 middle third |
|---:|---:|---:|---:|
| 0.03 | 0 % | 24 % | 31 % |
| 0.05 | 0 % | 49 % | 79 % |
| **0.06 (default)** | **0 %** | **56 %** | **90 %** |
| 0.07 | 0 % | 61 % | 95 % |
| 0.08 | 0.04 % | 66 % | 96 % |
| 0.10 | 2.3 % | 78 % | 97 % |

- **The default is 0.06.** It leaves a factor of 1.3 below exp01's lowest
  value and flags 90 % of exp07's middle third.
- **The weak direction is the corridor's.** On the moving scans flagged
  weak, the median `|cos|` between the weak direction and the direction of
  travel is 0.77 (world axes). Some spans of exp07 are weak along `z`
  instead: the floor or ceiling then gives little support.
- **It needs the option.** With RKO-LIO's default point-to-point
  covariance, the metric again follows the distance from the origin
  (correlation with distance −0.79, against −0.16 with the option on).
- **Checked afterwards on a tunnel and another LiDAR.** See the next
  section: GEODE Metro Tunneling `tunnel4_beta`, Ouster OS1-64.

**Enabling it.** `rko_lio_slam.launch.py` has a `point_to_plane_diagnostics`
argument (`auto` by default). `auto` turns the option on only when
`main_param_dir` asks `graph_based_slam` for `save_degeneracy_report` or a
`degeneracy_diagnostics_csv_path`, because the diagnostics cost ICP time:

| | ICP time a scan, option off | option on (serial) | option on (parallel) |
|---|---:|---:|---:|
| exp07 | 2.70 ms | 4.05 ms | not measured |
| exp01 | 10.1 ms | 21.0 ms | 12.4 ms (off: 10.0 ms) |

- **Parallel since the first version.** The Hessian's nearest-neighbour
  search first ran serially after the ICP. It now runs in parallel over fixed
  chunks of 256 points, summed in chunk order, so the result does not depend
  on the thread count.
- **Poses unchanged.** They are byte-identical with and without the option
  on both sequences.
- **Covariance nearly unchanged.** It differs from the serial version by at
  most 8.7e-9 (relative), and the calibration numbers above are unchanged.

## Check on a tunnel: GEODE `tunnel4_beta` and `tunnel4_gamma`

The threshold was set on two HILTI sequences, both recorded with one LiDAR.
To test it on another sensor and another kind of scene, it was run on GEODE's
Metro Tunneling `tunnel4_beta`:

- **The sequence.** 232 s, 2317 scans, an Ouster OS1-64 on a UGV. The UGV
  drives about 100 m into a metro tunnel under construction, turns at the
  far end, and drives back.
- **The setup.** RKO-LIO with `point_to_plane_diagnostics` on, and the
  plain configuration `configs/geode/rko_lio_beta_degeneracy_diagnostics.yaml`
  (the HILTI setup with the β extrinsics). The threshold stays at 0.06, as
  calibrated on HILTI.
- **The odometry tracks.** ATE 0.38 m RMSE (0.78 m at most) over 207 m
  against `Tunneling_tunnel4.txt`, after an SE(3) alignment without scale.
  A metric measured on a diverged run would say little.

| span | what the LiDAR sees | translation metric: 10 % / median / 90 % | flagged at 0.06 |
|---|---|---:|---:|
| 0–87 s | the tunnel, driving in | 0.034 / 0.046 / 0.051 | nearly all |
| 87–137 s | the far end of the tunnel: the turn | 0.069 / 0.112 / 0.146 | none confirmed |
| 137–232 s | the tunnel, driving back, then standing at the start | 0.033 / 0.038 / 0.044 | nearly all |

- **The whole run.** 1808 of 2316 scans are flagged (78 %), and 1789 of
  them stay flagged for at least 3 scans in a row. The confirmed spans are
  2.2–86.8 s and 138.3–231.6 s, plus two short ones of 2 and 6 scans.
- **The direction is the tunnel's.** On the 1703 scans that move faster than
  0.3 m/s, the median `|cos|` between the weak direction and the direction of
  travel is 0.99; it exceeds 0.9 on 94 % of them. On exp07 the median was
  0.77.
- **The far end clears it.** Where the end of the tunnel is in view, the
  metric rises to 0.07–0.15 and the scans are not flagged. On the way back
  it falls below 0.06 again from 137.4 s, about 81 m from the start.
- **Margin.** The tunnel's 90 % quantile, 0.051, is below the threshold, and
  exp01's lowest value, 0.079, is above it. The same 0.06 serves both
  LiDARs.

| `translation_weak_ratio` | `tunnel4_beta` flagged |
|---:|---:|
| 0.03 | 3 % |
| 0.04 | 37 % |
| 0.05 | 71 % |
| **0.06 (default)** | **78 %** |

**The same tunnel with a Livox AVIA (`tunnel4_gamma`).** GEODE's γ device
drove the same route (224 s, 2237 scans). The AVIA has a non-repetitive scan
pattern and a 70° forward field of view instead of the Ouster's 360°. Setup:
`configs/geode/rko_lio_gamma_degeneracy_diagnostics.yaml` (base = the Livox
internal IMU), the bag converted with `scripts/convert_geode_bag.py`.

- **The odometry tracks.** ATE 0.35 m RMSE (0.67 m at most) over 207 m.
- **About the same share is flagged.** 1738 of 2236 scans (78 %), 1660
  confirmed. The weak direction follows the direction of travel (median
  `|cos|` 0.99 on the 1746 moving scans; above 0.9 on 85 %).
- **But the metric follows what is ahead.** Each 8 s window's median:

  | where | translation metric (median) |
  |---|---:|
  | standing at the start, facing down the tunnel (0–32 s) | 0.012–0.019 |
  | driving in, 10–40 m from the start | 0.031–0.058 |
  | driving in, 50–90 m (the far end 10–50 m ahead) | 0.063–0.090 |
  | turning at the far end | 0.044–0.075 |
  | driving back, facing the open tunnel | 0.020–0.061 |

  The Ouster's metric stays flat at 0.03–0.05 along the tunnel. The AVIA
  puts all its points into its forward cone, so the end wall gives a larger
  share of them once it is within about 50 m. The axis is then observed, and
  the scans are correctly not flagged.
- **Threshold.** 0.06 still lies between the tunnel's driving spans and
  exp01's lowest value (0.079). With a forward-looking LiDAR the threshold
  flags "nothing ahead along the axis", which is the case that slides.

| `translation_weak_ratio` | `tunnel4_gamma` flagged |
|---:|---:|
| 0.03 | 28 % |
| 0.04 | 40 % |
| 0.05 | 60 % |
| **0.06 (default)** | **78 %** |

- **Not checked:** outdoor scenes that are open rather than enclosed.
- **Data.** GEODE is not redistributed here. The numbers above come from the
  `localizability.csv` and `odometry.npz` that the command below writes.

```bash
python3 tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py \
  --bag Tunneling_tunnel4_beta.bag --tool /tmp/localizability_frames --out /tmp/t4b \
  --params configs/geode/rko_lio_beta_degeneracy_diagnostics.yaml \
  --lidar-topic /ouster/points --imu-topic /imu/data \
  --rko-param point_to_plane_diagnostics=true --source covariance --summary-only
python3 scripts/convert_geode_bag.py Tunneling_tunnel4_gamma.bag /tmp/t4g_ros2
python3 tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py \
  --bag /tmp/t4g_ros2 --tool /tmp/localizability_frames --out /tmp/t4g \
  --params configs/geode/rko_lio_gamma_degeneracy_diagnostics.yaml \
  --lidar-topic /livox/lidar --imu-topic /livox/imu \
  --rko-param point_to_plane_diagnostics=true --source covariance --summary-only
```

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
  With `--source covariance` the summary and the video then show the
  translation-only metric (`--metric full` for the six-direction one).
- **exp01.** `--sequence exp01` in the download, the same commands on
  `exp01_construction_ground_level.bag`.
- **The table** was computed from those two CSVs and the poses.
- **The odometry** takes about 50 s on 4 cores, and the point-to-plane
  analysis about 70 s.
