# Degeneracy Resilience Guide

RKO-LIO's degeneracy-resilience feature set is ~30 expert-tuned parameters
spread across several files. This page turns that into five presets under
[`ros/lidarslam/param/presets/`](https://github.com/rsasaki0109/lidar_slam_ros2/tree/develop/ros/lidarslam/param/presets) plus a symptom
lookup so you don't have to read the research notes to pick a config.

Everything here is opt-in and default-off; unmodified `rko_lio` behavior is
unchanged unless you layer one of these preset files in. The validated
numbers below come from
[`docs/research/lidar-degeneracy-radar-intensity-ab-2026-07.md`](research/lidar-degeneracy-radar-intensity-ab-2026-07.md)
(NTNU LiDAR Degeneracy Datasets fog/tunnel sequences, plus a HILTI 2022
exp07 negative-result check). Read that page for the full methodology.

![NTNU tunnel SLAM map: top view and gravity-alignment before/after side view](assets/images/tunnel_degeneracy_map.png)

On the ~500 m self-similar Fyllingsdalen tunnel, the plain frontend covers
98.7 m before along-axis degeneracy freezes it. The opt-in presets map the
whole tunnel — reach **504.5 m**, transverse RMS 1.34 m — and cut fog
clutter-lock drift 35.6 → 9.6 m, with defaults unchanged.

## Is your odometry degenerating?

| Symptom | Root cause | Preset | Sensors needed |
| --- | --- | --- | --- |
| Trajectory reach is much shorter than the true traveled distance in a long, straight, self-similar corridor/tunnel | ICP can enter a confident zero-motion attractor: nearest-neighbour wall correspondences confirm "no motion" even while the platform moves | [`tunnel_radar.ros.yaml`](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/param/presets/tunnel_radar.ros.yaml) if you have radar; [`tunnel_imu_no_radar.ros.yaml`](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/param/presets/tunnel_imu_no_radar.ros.yaml) for a mostly-straight, known-speed LiDAR+IMU traverse; the older [`tunnel_intensity_no_radar.ros.yaml`](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/param/presets/tunnel_intensity_no_radar.ros.yaml) only when reflectivity is distinctive | LiDAR + IMU (+ radar, strongly preferred) |
| An Ouster LiDAR without radar: the trajectory slides along a tunnel, or drifts and turns on open, flat ground (grass, runways) | Point-to-point ICP sees a tunnel wall or a ground plane and cannot fix the motion along it; the intensity image and the centimetre relief of the ground still can | [`photometric_bump_no_radar.ros.yaml`](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/param/presets/photometric_bump_no_radar.ros.yaml): photometric patch residuals on the intensity image plus BIEVR-LIO-style bump image registration, which falls back to point-to-point when the bump images keep slipping. Set `photometric_model.*` from your Ouster metadata (see the file). As ENWIDE v10 it holds all ten ENWIDE sequences (median ATE 0.29 m, no failure, the best of five reproduced methods; [research](research/enwide-photometric-registration-2026-10.md)). On GEODE's Hard sequences it fails almost everywhere ([research](research/geode-hard-evaluation-2026-10.md)) | LiDAR (organized Ouster cloud with metadata) + IMU |
| Pose freezes in fog/dust/smoke despite real motion: point count drops, IMU still shows walking/driving vibration, reported velocity goes to ~0 | "Clutter lock" -- aerosol returns travel with the sensor, so ICP sees a **healthy, well-conditioned** Hessian and confidently reports near-zero motion. Eigenvalue-based weak-direction gates never fire in this mode -- only a second, disagreeing sensor can catch it | [`corridor_fog_radar.ros.yaml`](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/param/presets/corridor_fog_radar.ros.yaml) | LiDAR + IMU + radar (required -- no radar-less fix is validated for this failure mode) |
| The whole traverse bends smoothly downward (or upward): a long, actually-level tunnel maps as a parabola-in-z (tens of meters of height sag over a few hundred meters) even though reach and lateral tracking look fine | Slow pitch/roll drift relative to gravity. The built-in `min_beta` orientation regularization cannot correct this by construction: its reference comes from a body-acceleration Kalman filter whose measurement is built with the *current* rotation estimate, so the reference drifts along with the estimate (measured on the NTNU tunnel: a 0.5 -> 6.3 deg monotonic gravity tilt that survives a 40x stronger `min_beta` weight) | `gravity_window_alignment: true` (included in [`tunnel_radar.ros.yaml`](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/param/presets/tunnel_radar.ros.yaml) and [`corridor_fog_radar.ros.yaml`](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/param/presets/corridor_fog_radar.ros.yaml)): the ~20 s window mean of raw accelerometer samples, rotated into the world frame, is an absolute up reference; the residual tilt is fed back as a small, capped, roll/pitch-only correction. Verify with `gravity_alignment_summary.json` (`dump_results: true`) -- `last_tilt_deg` should stay small. Preset-scoped on purpose: on a general handheld walk with frequent turns (HILTI exp07) it slightly *worsened* control-point APE (0.208 -> 0.264 m), and on a driving robot (MID-360) the magnitude gate kept it fully dormant (byte-identical trajectory). On a boat (Pohang Canal, Ouster 64 + an AHRS whose gyro is ~0.1 deg/s off, nothing below but water) it is what makes the odometry work at all: horizontal drift 21.6-24.7 % -> 0.39-0.90 % on two held-out runs, with the boat's own returns cropped; after a LiDAR-blind stretch at sea, `reset_on_registration_failure` with `relevel_on_reset` (a reset re-levels roll/pitch from the body-frame accelerometer window) lets the odometry go on levelled instead of stopping ([record](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/pohang_2026-12-02/plan.txt)) | LiDAR + IMU (accelerometer only -- no extra sensor) |
| Otherwise-good tracking but consistent drift along just one axis (e.g. lateral creep down a flat-walled corridor, or vertical creep under a low, featureless ceiling) | A single Hessian eigenvalue is persistently weak along that one world-frame axis. Confirm with `degeneracy_persistence.csv` (dumped when `dump_results: true`; columns include `confirmed`, `axis_tx..axis_rz`) before reaching for a preset -- it tells you which axis and how often it's confirmed | Same as the corridor/tunnel row if an external sensor (radar or a distinctively textured surface) observes that axis; otherwise `degeneracy_aware_solve` alone (in `tunnel_radar.ros.yaml` / `tunnel_intensity_no_radar.ros.yaml`, minus the radar/intensity gates) still blends a geometric/IMU prior into the confirmed weak direction, with no cross-sensor validation behind it | LiDAR + IMU, cross-sensor gate only if the weak axis is externally observable |
| A land vehicle loses the LiDAR for 10-60 s (a blocked or wet sensor, a driver dropout) and the odometry either stops giving poses or comes back as if standing while the vehicle drives on at speed | Every scan in the blind stretch is dropped; without `reset_on_registration_failure` the odometry never restarts. With it, the local map restarts from the last registered pose with **zero velocity**, and on a road whose travel direction is weakly constrained the first scans then register as 'no motion' and can stay there (Boreas-RT, 20 m/s: 40-55 % drift after the blind stretch on six of 16 held-out cases) | `reset_on_registration_failure: true`, `relevel_on_reset: true`, `dead_reckon_dropped_scans: true`: dropped scans carry the pose and the velocity on the IMU, and the reset keeps that velocity. On 16 held-out Boreas-RT cases (eight drives, 10- and 20-s blind stretches ending at 15 m/s or faster) it beat the same without dead reckoning on all 16 (whole-drive ATE geometric-mean ratio 0.10) and restarted normally after every blind stretch ([record](https://github.com/rsasaki0109/lidar_slam/blob/develop/bench_report/data/dr_cap_2026-12-15/plan.txt)). Byte-identical when no scan is dropped. **Not for a poor IMU or an intermittent blind stretch**: on a boat (Pohang Canal, an AHRS, scans coming and going at sea for 15 min) it made the part after the sea worse (13.0 -> 210 %), and capping the dead-reckoned time (`dead_reckon_max_sec`) did not fix that | LiDAR + a good (tactical-grade) IMU |
| A car with a LiDAR and no radar: the odometry stops at a road tunnel's entrance and stays at zero speed while the car drives on | The strongest pattern between smooth walls travels with the sensor (scan lines, per-beam bias), and the registration locks on it | No preset; set `wall_speed_correction: true` in your RKO-LIO settings (off by default; 733.7 -> 8.6 m on the tunnel it was tuned on, 5.7 -> 0.6 m and 3.3 -> 1.3 m in two others; stop-and-go traffic needs an IMU quiet enough to show a standstill; see [the note](research/tunnel-wall-speed-2026-12.md)) | LiDAR + IMU, per-point intensity |

If none of these match -- registration is failing outright, or you were
"kidnapped" (jumped/lost track) -- see
[Honest limitations](#honest-limitations) below; this guide is about
graceful *degradation*, not recovery from a lost track.

## What the eigenvalue detector sees

![A simulated LiDAR drives from a room through a 70 m corridor: the smallest eigenvalue of the scan's Hessian drops below the threshold along the corridor axis and the weak axis is confirmed](assets/images/degeneracy_eigen_demo.gif)

A simulated 32-beam LiDAR drives from a furnished room through a
featureless 70 m corridor into a second room ([MP4](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/images/degeneracy_eigen_demo.mp4)).
Each scan becomes point-to-plane correspondences, and the detector the
Hessian gates are built on runs on them unchanged:

- `synthetic_degeneracy_fixtures.hpp` sums the 6x6 Gauss-Newton Hessian `H`
  (Jacobian rows `[n, p x n]`).
- `localizability_analysis.hpp` eigen-decomposes `H` (Zhang, Kaess & Singh,
  ICRA 2016) and divides each eigenvalue by `trace(H)`. Below 1.5e-5 (the
  threshold calibrated on HILTI 2022 exp01 / exp07, from RKO-LIO's
  covariance; see the first item under
  [Honest limitations](#honest-limitations)) a direction is *degenerate*.
  Two or more equally weak directions are *non-observable* (X-ICP's
  categories).
- `persistent_weak_direction.hpp` confirms a weak translation axis only
  after it holds for 3 scans in a row.

While an end wall is in range, every direction carries at least 5e-5 of the
trace, three times the threshold. About 18 m into the corridor both end
walls are beyond the LiDAR's 30 m range. The walls, floor and ceiling then
say nothing about motion along the corridor: the `tx` eigenvalue drops to
about 2e-6 of the trace and stays there until the far room comes into
range, 17 m before the corridor ends. The gate confirms the axis on the
third scan.

In the top view, the darker a scan point is, the more it constrains the
weakest direction. In the corridor every point is pale. The scene, the
scans and a 0.3° normal-estimation error are simulated; every number comes
from the headers above. To render it, see
[`tools/readme_media/degeneracy_demo/`](https://github.com/rsasaki0109/lidar_slam_ros2/tree/develop/tools/readme_media/degeneracy_demo)
and [README media](readme-media.md).

## The pose covariance on a real recording

[![Real recordings: a 1-sigma ellipse of the pose covariance follows the sensor; nearly round and green on a Hong Kong street, stretched and red along a metro tunnel](assets/images/covariance_estimation_real.gif)](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/images/covariance_estimation_real.mp4)

With `point_to_plane_diagnostics: true`, RKO-LIO fills each scan's pose
covariance from its final point-to-plane Hessian, `Σ = H⁻¹`, on world-aligned
axes about the sensor. The video
([MP4](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/images/covariance_estimation_real.mp4),
38 s) draws the translation block of that covariance, top view, as a 1σ ellipse at every
pose, first on a city street, then in a metro tunnel, on one colour scale. Medians over the
scans where the sensor moves (more than 0.5 m over ±10 scans):

| Recording | Ellipse long : short | Scans confirmed translation-weak | Long axis vs motion |
|---|---|---|---|
| UrbanNav-HK TST, car, whole 13 min drive | 1.2 : 1 (max 2.2) | 0 / 7,847 | 7° |
| GEODE `tunnel4_beta`, first 130 s (the video's part) | 2.7 : 1 | 849 / 1,300 | 4° (confirmed scans) |
| HILTI 2022 exp07, whole walk | 2.9 : 1 confirmed, 1.9 : 1 other | 700 / 1,321 | 3° (confirmed scans) |

Buildings on every side constrain a car in every direction. Where the walls of a tube or a
corridor say nothing about motion along it, the ellipse stretches along that axis. The scale is
relative: `H` is not divided by a measurement noise variance, so the ellipses compare scans
with each other, not with metres of error. Checked against ground truth, `s · H⁻¹` with
`s ≈ 1e-5` (translation and rotation) matches UrbanNav's errors over 1–2 s, but the
size does not rank the errors within the street, and the scale depends on the configuration;
see [the covariance-scale note](research/odometry-covariance-scale-2026-12.md) and
`scripts/evaluate_covariance_consistency.py`. A filter gets a covariance in metric units from
the odometry's twist: `twist_covariance_scale` is that `s` (default 1e-4, cautious)
([how to use it](research/odometry-covariance-scale-2026-12.md#using-it-in-a-filter)).
With `use_degeneracy_covariance_weighting: true`
(offline pipeline, off by default) the backend uses the same covariance to weaken odometry
edges along the weak axis.

## How to enable

Preset files under `ros/lidarslam/param/presets/` contain **only** the
degeneracy-feature parameters (Hessian gates, radar fusion, intensity
gates). They deliberately do not set extrinsics, `voxel_size`,
`min_range`/`max_range`, or other base sensor parameters -- those stay in
your own sensor config. Layer a preset as a **second** `--params-file`,
after your sensor config, so its values win:

```bash
# Offline (rosbag) -- fog / clutter-lock example
ros2 run rko_lio offline_node --ros-args \
  --params-file <your_sensor_config>.ros.yaml \
  --params-file ros/lidarslam/param/presets/corridor_fog_radar.ros.yaml \
  -p bag_path:=/path/to/bag \
  -p imu_topic:=/imu -p lidar_topic:=/lidar/points -p base_frame:=base_link \
  -p radar_topic:=/radar/cloud \
  -p dump_results:=true -p results_dir:=results -p run_name:=fog_run
```

```bash
# Online (live topics) -- tunnel example
ros2 run rko_lio online_node --ros-args \
  --params-file <your_sensor_config>.ros.yaml \
  --params-file ros/lidarslam/param/presets/tunnel_radar.ros.yaml \
  -p imu_topic:=/imu -p lidar_topic:=/lidar/points -p base_frame:=base_link \
  -p radar_topic:=/radar/cloud
```

You can also drive this through
[`ros/lidarslam/launch/rko_lio_slam.launch.py`](https://github.com/rsasaki0109/lidar_slam_ros2/blob/develop/ros/lidarslam/launch/rko_lio_slam.launch.py)
by passing `rko_param_file:=<merged_yaml>` (that launch file accepts only
one RKO-LIO param file argument, so merge your sensor config and the chosen
preset into one file first if you use it instead of `ros2 run`).

Every preset (including `degeneracy_off.ros.yaml`, the documented no-op
baseline) has TODO-USER-marked knobs where the value is placeholder or
rig-specific -- search each file for `TODO-USER` before running it.

`offline_node` hangs at end-of-bag by design (it waits forever for a scan
past the last IMU sample); stop it with `timeout -s INT <seconds> ros2 run
...` so `dump_results` still fires on shutdown.

## How to verify it's working

With `dump_results: true`, `rko_lio` writes summary JSON files to
`<results_dir>/<run_name>_<index>/` on shutdown:

- **`radar_velocity_fusion_summary.json`** (written whenever
  `radar_velocity_fusion: true`):
  - `prior_attempt_count` -- scans where a radar ego-velocity estimate was
    computed and offered as a prior.
  - `fused_scan_count` -- scans where the Hessian-weak-direction prior
    actually got blended in. In the tunnel run this fired on 1981 scans; in
    fog it fired on only 84 scans and did not help by itself (fog's
    degeneracy isn't a Hessian weak-direction problem -- see the symptom
    table).
  - `disagreement_corrected_scan_count` -- scans where
    `radar_disagreement_gate` overrode ICP's translation. This is the
    number that matters for fog/clutter-lock and for the tunnel's
    remaining gap: healthy runs show hundreds of corrected scans over a
    fog/tunnel-length sequence, not a handful.
- **`intensity_constraint_summary.json`** (written whenever
  `intensity_constraint: true` or `intensity_disagreement_gate: true`):
  - `prior_attempt_count` / `prior_applied_count` -- persistence-gated
    profile-prior activity (`intensity_constraint`).
  - `disagreement_attempt_count` / `disagreement_valid_shift_count` --
    expect roughly 40% of attempts to yield a valid shift correlation; this
    is the normal hit rate for scan-to-scan reflectivity correlation, not a
    fault.
  - `disagreement_corrected_scan_count` -- scans where the gate overrode
    ICP. The validated radar-less tunnel recovery corrected 635 scans.
  - `disagreement_exceeded_threshold_count` -- **a high count here is not
    automatically good news.** On HILTI exp07's self-similar corridor, 52%
    of attempts exceeded the disagreement threshold and were "corrected" --
    and every one of those corrections made the trajectory worse (APE
    0.318 m -> 0.94-2.39 m). A busy counter means the gate is firing, not
    that it's helping; you still need to A/B the actual trajectory error or
    reach distance against `degeneracy_off.ros.yaml` before trusting a new
    environment.
- **`kinematic_velocity_blend_summary.json`** (written whenever
  `kinematic_velocity_blend: true`):
  - `anchor_refresh_count` -- scans where 3D ICP velocity agreed closely
    enough with independent IMU propagation to refresh trust.
  - `corrected_scan_count` and `mean_correction_m` -- how often and how far
    the optimized translation was moved.
  - `mean_propagation_weight`, `max_propagation_weight`, and
    `max_anchor_age_sec` -- whether the run spent long periods bridged by an
    old prior. These are diagnostics, not a universal pass threshold.
- `degeneracy_persistence.csv` -- per-scan diagnostics for the
  Hessian-eigenvalue gates (`confirmed`, `consecutive_scans`,
  `matched_absolute_cosine`, `intervention_count`, and the weak-axis
  vector). Use it to check *which* axis is degenerate before picking a
  preset, per the third symptom-table row.

There is no single "PASS" threshold -- these counters tell you the gates
are engaging, not that engagement is correct for your data. Always compare
against a ground truth or a known-good baseline run when moving to a new
environment.

## Honest limitations

- **RKO-LIO's pose covariance does not show corridor degeneracy.** RKO-LIO's
  ICP is point-to-point, so the translation block of its Hessian is always
  the identity. Its rotation block grows with the distance from the
  odometry origin. The backend's classification of that covariance (the
  degeneracy report and the covariance-weighted adjacent edges) therefore
  follows the distance from the start, not the scene. On HILTI exp07 its
  weak direction is perpendicular to the corridor. The 1.5e-5 threshold was
  calibrated on this signal. Set `point_to_plane_diagnostics: true` in
  RKO-LIO to fill the covariance from a point-to-plane Hessian instead (no
  estimate changes; ICP takes about a quarter longer).
  `rko_lio_slam.launch.py` does this by itself (`point_to_plane_diagnostics:=auto`)
  when the backend is asked for a degeneracy report or CSV. Then read the
  report's `translation_weak_*` fields, not the six-direction categories:
  the translation-only metric (`analyzeTranslationObservability`,
  threshold 0.06) flags 90 % of exp07's mid-corridor scans and none of
  exp01, while the six-direction share overlaps between the two. It was
  calibrated on those two sequences and then checked, unchanged, on a metro
  tunnel with an Ouster OS1-64 and a Livox AVIA (GEODE `tunnel4_beta`,
  `tunnel4_gamma`): 78 % of scans flagged on both, along the tunnel axis,
  and none at the tunnel's far end. See
  [the research note](research/rko-lio-covariance-degeneracy-confound-2026-12.md).
- **Intensity gate applicability is narrow and unforgiving.** It only helps
  when geometry is self-similar but reflectivity texture is distinctive
  (the NTNU tunnel). It is *harmful* when the texture is also
  self-similar/periodic (HILTI exp07: 2.9-7.5x worse APE, at every
  threshold tried) and harmful when the texture is fake/sensor-coupled
  (fog aerosol: worse than baseline). There is no automatic detector for
  which case you're in yet -- you have to look at the data and A/B it.
- **Radar speed is systematically underestimated** by narrow-FOV
  single-chip radar hardware (observed ~0.62 speed ratio vs. LIO in the fog
  cross-check). `radar_velocity_scale` corrects this, but the correct value
  is a rig/geometry-specific calibration (1.05 for the NTNU tunnel radar,
  1.10 already overshoots), not a constant you can copy between rigs or
  even between environments on the same rig -- the same 1.05 that helps the
  tunnel makes fog slightly *worse*. Only tune it against a sequence with
  trustworthy distance ground truth.
- **Radar-less IMU velocity blending is straight-motion and speed-envelope
  specific.** `tunnel_imu_no_radar.ros.yaml` improves the radar-less NTNU
  tunnel reach from 102.3 m to 415.6 m; its maximum time-aligned pseudo-GT
  reach ratio is 0.983. Its 2.0 m/s propagated-speed cap is calibrated for a
  1.7 m/s walk, not a universal value. Sustained-yaw, walking-speed, and
  near/far range-distribution gates clear the anchor when the scene leaves the
  validated envelope. Sixty-second speed and scene cooldowns prevent isolated
  scans from rearming it. Paired runs on fog, HILTI exp07, and MID-360 were
  byte-identical to default-off controls, but the feature remains
  preset-scoped and default-off. There is still no validated radar-less fix
  for fog-style clutter lock.
- **Kidnap/registration-failure handling is stop-and-split, not
  relocalize, for mapping workflows.** All presets in this repo ship with
  `enable_kidnap_relocalization` and `reset_on_registration_failure` left
  at their defaults (off) in your own sensor config -- these presets don't
  touch them. Automatic global relocalization after a lost track has been
  observed to converge to a plausible-looking but wrong global pose in
  earlier sweeps on this codebase; treat a registration failure or long
  scan gap as a hard segment break to review and stitch manually (e.g. in
  the pose graph) rather than trusting an automatic global relocalization
  to silently recover the right pose.
