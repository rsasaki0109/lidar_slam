# Is the odometry covariance metric? A check against ground truth (2026-12)

The RKO-LIO fork with `point_to_plane_diagnostics: true` reports each scan's pose covariance
as `H⁻¹`, the inverse of its final point-to-plane Hessian (translation, then rotation, on
world-aligned axes about the sensor). Its shape follows the scene: round on a city street,
long along a tunnel ([the degeneracy guide](../degeneracy-guide.md#the-pose-covariance-on-a-real-recording)).
`H` is not divided by a measurement noise variance, so the size has no unit. This note
measures what scale `s` would make `s · H⁻¹` a covariance in metres and radians, and how far
it can be trusted. Tool: `scripts/evaluate_covariance_consistency.py`.

## Method

Two errors that do not depend on how the odometry frame is placed against the ground truth:

- **Along-track.** Over windows of 1–10 s between ground-truth samples, the error of the
  travelled 3D distance, `|Δp_odom| − |Δp_gt|`, against `Σᵢ uᵀ Σᵢ,tt u`: the per-scan
  translation variances along the direction of travel, summed over the window's scans.
- **Yaw.** The error of the yaw change over the window against `Σᵢ Σᵢ,yaw`.

`s = mean(e²) / mean(predicted)` makes the mean NEES 1. With independent per-scan errors `s`
is the same at every horizon. The windows of the shortest horizon are also split into thirds
by their predicted variance: if the covariance's size ranks the errors, the NEES is about the
same in each third. A synthetic odometry with independent errors drawn from `s · H⁻¹`
gives back `s` at every horizon, a growth exponent of 0.5 and a NEES near 1 in each third
(`ros/graph_based_slam/test/test_covariance_consistency.py`).

## Data

- **UrbanNav-HK TST** (car, Velodyne HDL-32E, 13 min, 3.6 km): RKO-LIO with
  `rko_lio_urbannav_hk.yaml`, `--voxel 0.4` and `point_to_plane_diagnostics=true`. Ground
  truth: NovAtel SPAN-CPT at 1 Hz, with the yaw from SPAN's heading
  (`download_urbannav_hk.py` writes it into the TUM orientation).
- **GEODE Metro Tunneling `tunnel4_beta`** (handheld, Ouster OS1-64, 230 s): the run from
  [the RKO-LIO covariance note](rko-lio-covariance-degeneracy-confound-2026-12.md). Ground
  truth: `Tunneling_tunnel4_gt.txt`, positions at about 3 Hz, no orientation.

## Results

UrbanNav, along-track (the 3D distance; see the tilt finding below for why not 2D):

| Horizon | Windows | Error rms | Scale `s` |
|---|---|---|---|
| 1 s | 499 | 2.0 cm | 1.1e-5 |
| 2 s | 258 | 2.9 cm | 1.0e-5 |
| 5 s | 109 | 5.9 cm | 1.7e-5 |
| 10 s | 60 | 9.8 cm | 2.4e-5 |

The error grows with the horizon to the power 0.70, not 0.5, so the per-scan errors are
correlated and `s` doubles from 1 s to 10 s. By predicted variance, the NEES in the three
thirds of the 1 s windows is 1.70, 0.87 and 0.73: the windows the covariance calls most
certain have the largest errors. The error does not follow the speed either (1.8, 2.4 and
1.6 cm rms at 4, 7.5 and 10 m/s). On this street the covariance's size varies by about ±20 %
and does not rank the errors.

UrbanNav, yaw: 0.03° rms over 1 s, 0.11° over 10 s; `s` = 0.9–1.4e-5 at every horizon from 1
to 10 s, the same as the translation block's at 1–2 s, so one noise variance makes both
consistent over short horizons. (Before the configuration re-levelled the frame, the yaw read
from the tilted odometry frame was off by 0.16° rms over 1 s and needed a scale 20 times the
translation's; see the side finding.) At 1 Hz, SPAN's own heading noise may be a large part
of the 0.03°.

GEODE `tunnel4_beta`: the along-track error is 17–21 cm rms at every horizon from 1 to 10 s
(fit: a floor of 19 cm and no growth). That is the ground truth's own noise; the odometry's
error in the tunnel is below it and cannot be measured with this ground truth.

## What this means

- As a metric covariance for a consumer such as an EKF, `s · H⁻¹` with `s ≈ 1e-5` (both
  blocks) matches the error over 1–2 s for this LiDAR and configuration; for the translation
  over 10 s, double it. Since 1 Hz SPAN differences carry the reference's own noise, these
  are upper bounds. Per scan that is about 6 mm along the track and 0.01° of yaw on UrbanNav.
- The scale depends on the configuration: `H` sums over the correspondences, so the voxel
  size and the number of points change it. Calibrate per sensor and configuration with the
  tool; do not reuse these numbers.
- Trust the covariance's shape (which direction is weak; see the degeneracy guide), not its
  size within a well-constrained scene. No ground truth here is accurate enough to check the
  size in a degenerate tunnel.
- The backend's `use_degeneracy_covariance_weighting` uses only the shape (normalized
  eigenvalues), so none of this changes it.

## Using it in a filter

With `point_to_plane_diagnostics: true`, the twist covariance of `/rko_lio/odometry` is
`twist_covariance_scale` (`s`, default 1e-4) times `H⁻¹`:

```yaml
point_to_plane_diagnostics: true
twist_covariance_scale: 1.0e-4     # the default; measure your own, see below
```

Without the diagnostics, which make the ICP take 25–40 % longer, it is one fixed value
(`twist_stddev_linear`, `twist_stddev_angular`; [below](#the-default-without-the-diagnostics)).
Both were all zero until this was changed; "all zero" in the tables here is that old default.

The value belongs in the twist, not the pose: `s · H⁻¹` is the error of one scan's motion, while
the error of the odometry's pose keeps growing along the drive. The driver divides it by the
squared scan interval and moves it from the sensor to the base frame's origin and axes, as
`nav_msgs/Odometry` defines the twist. The pose covariance stays the unscaled `H⁻¹` that the
backend's degeneracy checks read, so a filter such as `robot_localization` should fuse the
twist and not the pose.

On UrbanNav (all 7,847 scans, the shipped configuration with the diagnostics and `s` = 1e-5):

- The poses and velocities are identical with and without it.
- The scale measured again from the published twist covariance alone is 1.06e-5 over 1 s and
  1.04e-5 over 2 s, so with `s = 1e-5` the mean NEES of the travelled distance is about 1.05.
- The median standard deviation is 5–6 cm/s per axis in translation and 0.10–0.21°/s in rotation.

Limits:

- A filter treats the scans' errors as independent. They are not: over 10 s the error is that
  of a scale of 2.4e-5 on this drive and about 1e-4 on two others. Use 1e-4 where drift between
  fixes matters more than smoothness ([On other drives](#on-other-drives)).
- A scan that saw no plane reports a variance of 1e6 (the first scan here); a filter then
  ignores it.
- With `velocity_window_sec` or `gait_speed_prior` the velocity is no longer one scan's motion,
  and the covariance does not describe it.
- `online_imu_rate_node`'s extra IMU-rate odometry is a prediction, not a registered scan;
  use the scan-rate topic.

### Checked in robot_localization

`scripts/evaluate_ekf_covariance.py` replays UrbanNav's odometry through `robot_localization`'s
`ekf_node` (3.8.4, Jazzy) with `ros/lidarslam/param/ekf_rko_lio.yaml`: the twist, plus simulated
position fixes (the ground truth with 0.1 m of white noise per axis, 1 Hz) that stop for 30 s in
every minute. During an outage the filter runs on the twist alone. Four runs with the outages
shifted by 15 s are pooled. Horizontal position 28–31 s after the last fix (141 samples, about
12 outages per run):

| Twist covariance | Error rms | Filter's σ | NEES / 2 | Ground truth in the 95 % ellipse |
|---|---|---|---|---|
| all zero (as before) | 1.07 m | 0.49 m | 5.9 | 35 % |
| `s` = 1e-7 | 1.06 m | 0.49 m | 5.9 | 36 % |
| `s` = 1e-5 (the 1–2 s scale) | 1.02 m | 0.67 m | 2.9 | 63 % |
| `s` = 2.4e-5 (the 10 s scale) | 0.99 m | 0.85 m | 1.8 | 85 % |
| `s` = 1e-3 | 1.01 m | 4.35 m | 0.1 | 100 % |

A consistent filter has a NEES / 2 of 1 and 95 % in the ellipse. The scale hardly changes the
error, but it decides whether the filter knows its error. Of the two measured values, the
10 s one suits a filter better: at every time since the fix it is the closer to consistent (71–85 % in the
ellipse against 61–74 %). It is still somewhat overconfident.

The fixes get times inside a scan and arrive before that scan's twist, as on a robot
(`--order live`). Two settings matter as much as the scale:

- **The stamp.** RKO-LIO's twist is the mean velocity since the previous scan. In
  `/rko_lio/odometry` it has the scan's time, but `ekf_node` applies a velocity from its stamp
  onwards, so the filter runs one scan late whenever the speed or heading changes. The fork's
  `interval_twist_topic` publishes the same twist and covariance stamped with the previous scan's
  time (`geometry_msgs/TwistWithCovarianceStamped`); the parameter file reads that topic. With
  `s` = 2.4e-5:

  | Twist stamped with | Error 4–6 s after a fix | Error 28–31 s | In the ellipse, 28–31 s |
  |---|---|---|---|
  | the scan's time (`/rko_lio/odometry`) | 0.43 m | 1.85 m | 57 % |
  | the previous scan's time (`interval_twist_topic`) | 0.23 m | 0.99 m | 85 % |

- **Process noise.** `robot_localization`'s default (0.05 m²/s on the position, 0.06 rad²/s on
  the yaw) is far above the twist's own noise. With it this filter diverged, by hundreds of
  metres. The parameter file sets the position's and orientation's to 1e-9, the linear
  velocities' to 0.3 and the angular ones' to 0.01. A fix taken during a scan splits the
  prediction in two, and the second part turns the velocities' noise into position and heading
  noise: with 1.0 for all six, which is as good when every fix falls on a scan's time (1.09 m),
  the error is 1.64 m and the filter's σ 2.84 m. The two values were chosen on this drive.

`smooth_lagged_data` (going back in time for the late twist) made no difference.

Limits: simulated fixes, and the four runs share the same odometry. The starting heading comes
from the ground truth. The scale and the process noise were chosen on this same drive; the next
section takes them to two others.

### On other drives

The same filter settings on two recordings they were not chosen on:

- **UrbanNav-HK Mongkok** (`UrbanNav-HK-Harsh-Urban-1`, the part with ground truth): the same car
  and LiDAR on another day, the first 20 min, 1.6 km through dense traffic.
- **GEODE `tunnel4_gamma`**: handheld, Livox Avia, 224 s in a metro tunnel, with
  `rko_lio_gamma_degeneracy_diagnostics.yaml`. The ground truth's noise is of the order of the
  errors here, so this is a coarse check.

28–31 s after the last fix:

| Drive | Twist covariance | Error rms | Filter's σ | In the 95 % ellipse |
|---|---|---|---|---|
| TST (above) | all zero | 1.07 m | 0.49 m | 35 % |
| | `s` = 2.4e-5 | 0.99 m | 0.85 m | 85 % |
| | `s` = 1e-4 | 0.97 m | 1.48 m | 100 % |
| Mongkok | all zero | 0.62 m | 0.29 m | 53 % |
| | `s` = 2.4e-5 | 0.61 m | 0.50 m | 68 % |
| | `s` = 1e-4 | 0.62 m | 0.86 m | 81 % |
| GEODE tunnel | all zero | 0.50 m | 0.26 m | 57 % |
| | `s` = 2.4e-5 | 0.41 m | 0.69 m | 99 % |
| | `s` = 1e-4 | 0.52 m | 1.30 m | 99 % |

The previous scan's stamp helps on both, by less than on TST: 0.61 m against 0.70 m in Mongkok
and 0.41 m against 0.50 m in the tunnel (`s` = 2.4e-5).

**The scale does not carry over, even with the same car and LiDAR.** Measured as above, Mongkok
gives 4.5e-5 at 1 s and 3.3e-4 at 10 s, against 1.1e-5 and 2.4e-5 on TST. Most of that is the
ground truth: there its positions disagree with its own velocities by 0.26 m rms over 10 s. In
one window its positions move 1.3 m in 5 s while its velocities (2 cm/s) and the odometry say the
car stands still, with a good quality flag throughout, so the flag does not help. Comparing all three (odometry, reference positions,
reference velocities) and taking their errors as independent leaves this for the odometry alone:

| Drive | `s` at 1 s | `s` at 10 s (90 % interval) |
|---|---|---|
| TST | 1.3e-5 | 2.2e-5 (1.0–3.6e-5) |
| Mongkok | 2.2e-5 | 9.3e-5 (6.4e-5–1.3e-4) |
| Whampoa (below) | 3.8e-5 | 1.2e-4 (3.8e-5–1.9e-4) |

So Mongkok's drift over 10 s is about twice TST's (four times the variance) for the same
`H⁻¹`.

**For a filter that must bridge gaps, use `s` = 1e-4** unless you have measured your own drives.
The position error is about the same as with 2.4e-5, and the filter is overconfident on none of
the three but Mongkok, where the reference's own errors count against it. The value was picked
after seeing these three drives, so it was then checked on a fourth.

**Check on a fourth drive.** UrbanNav-HK Whampoa (`UrbanNav-HK-Deep-Urban-1`; same car and LiDAR,
a third day and district; the first 20 min, 3.3 km), with the settings, the scale and the runs
fixed before the data was read, run once:

| Since the last fix | `s` = 1e-4: error, σ | In the 95 % ellipse: 1e-4 | 2.4e-5 | all zero |
|---|---|---|---|---|
| 0–1.2 s | 0.12 m, 0.13 m | 97 % | 87 % | 71 % |
| 4–6 s | 0.24 m, 0.28 m | 95 % | 80 % | 64 % |
| 9–11 s | 0.37 m, 0.44 m | 96 % | 82 % | 60 % |
| 28–31 s | 0.73 m, 1.10 m | 97 % | 87 % | 58 % |

The filter is close to consistent at every time since the fix. With the scan's own stamp instead
of the previous scan's, the error is 0.37 m at 4–6 s and 0.91 m at 28–31 s. This confirms 1e-4 for
this car and LiDAR; for other sensors there is only the coarse check in the GEODE tunnel.

### Against one fixed covariance

All zero is what the odometry published by default, but it is a weak baseline: whoever tunes a
filter gives it one fixed covariance. So the same runs were made with `--constant-from`: every
scan gets the per-axis median of TST's twist covariance, times `s`. Measured on TST as above, the
fixed one needs the same scale as the ICP's (2.4e-5 at 10 s), so the two start equal there. The
rule was set before the runs: compare at that scale on the other three drives, by the negative
log-likelihood (NLL, lower is better), because a larger ellipse always covers more. 28–31 s after
the last fix:

| Drive | `s` | Error: ICP, fixed | In the 95 % ellipse: ICP, fixed | NLL: ICP, fixed | NLL difference (95 % interval) |
|---|---|---|---|---|---|
| TST (tuned here) | 2.4e-5 | 1.00, 1.02 m | 83 %, 82 % | 1.75, 1.77 | −0.03 (−0.10 to 0.07) |
| Mongkok | 2.4e-5 | 0.61, 0.60 m | 68 %, 69 % | 4.88, 4.83 | +0.06 (−0.09 to 0.22) |
| Whampoa | 2.4e-5 | 0.73, 0.73 m | 87 %, 82 % | 1.52, 2.94 | −1.42 (−4.22 to −0.00) |
| GEODE tunnel | 2.4e-5 | 0.41, 0.46 m | 99 %, 88 % | 0.71, 0.70 | +0.01 (−0.53 to 0.89) |
| Mongkok | 1e-4 | 0.62, 0.61 m | 81 %, 81 % | 4.09, 3.99 | +0.11 (−0.07 to 0.30) |
| Whampoa | 1e-4 | 0.73, 0.74 m | 97 %, 95 % | 1.27, 1.79 | −0.52 (−1.59 to 0.03) |
| GEODE tunnel | 1e-4 | 0.49, 0.44 m | 99 %, 99 % | 1.66, 0.69 | +0.97 (0.79 to 1.40) |

The intervals resample whole minutes of the drive (19 in Mongkok and Whampoa; only 3 in the tunnel,
too few to trust its interval).

**A tuned fixed covariance does as well on almost all of these drives.** The gain over all zero
comes from having a covariance of about the right size, not from its following the scene:

- Whampoa's difference is one minute, 240–300 s. There the ICP's variance in the direction of
  travel (the y axis of this car's LiDAR frame) rose to 5–12 times the median for about 25 s, on a
  road between two long walls, and the odometry fell 2.9 m short of the distance driven. Over 5 s
  windows the distance error is 0.58 m rms where that variance is more than 5 times the median and
  0.14 m elsewhere. In the other
  18 minutes the two are equal (mean NLL difference −0.04 at 2.4e-5 and +0.01 at 1e-4, from 2 s
  after a fix on). It is the behaviour one wants, seen once.
- In the tunnel, where the shape should matter most, it gave no measurable gain in the filter. Each
  does best at a different scale, with the same NLL (0.71 at 2.4e-5, 0.69 at 1e-4). That recording's
  forward axis is x; with the fixed value's axes swapped to match, its NLL is 0.83 and 0.78. This is a
  short recording with a coarse ground truth.

What the ICP's covariance offers in a filter is a shape without tuning per axis, and a warning
when a direction is lost; its scale still has to be measured.

### The default without the diagnostics

After this comparison the odometry no longer publishes zeros. Without the diagnostics every
registered scan gets 0.2 m/s and 0.01 rad/s, the same for all axes, because the forward axis
differs between recordings (y on the car, x in the tunnel). The values are TST's per-axis medians
at `s` = 1e-4 (0.16–0.20 m/s, 0.006–0.011 rad/s), rounded up. 28–31 s after the last fix:

| Drive | Error rms | Filter's σ | In the 95 % ellipse (all zero) | NLL (all zero) |
|---|---|---|---|---|
| TST | 1.06 m | 2.33 m | 100 % (35 %) | 1.98 (4.87) |
| Mongkok | 0.66 m | 1.23 m | 83 % (53 %) | 4.74 (7.99) |
| Whampoa | 0.79 m | 1.61 m | 95 % (58 %) | 2.10 (7.06) |
| GEODE tunnel | 0.44 m | 0.80 m | 99 % (57 %) | 0.87 (2.29) |

It is rough: a little too large on the car, whose yaw is known better than 0.01 rad/s, and not
measured for walking robots, drones or LiDARs far from 10 Hz. Set your own for those.

## Side finding: the UrbanNav odometry frame tilts

Compared in 2D, the odometry's travelled distance was 1.2 % shorter than the ground truth's;
in 3D the two agree within 0.03 %. The odometry frame tilts: its roll and pitch reach
±13–17° (95th percentile) over the drive while the car stays near level (the LiDAR's ground
plane is within about 1° of its x-y plane, and the IMU sees gravity on its z axis). The
gyro-to-LiDAR rotation fitted from the data is within 1° of identity, so the extrinsic is
not the cause; RKO-LIO's per-scan gravity regularization tracks the slow drift instead of
removing it. The fork's `gravity_window_alignment` fixes most of it:

| UrbanNav run (voxel 0.5, no elevation offset) | Roll / pitch, 95th pct | 2D APE RMSE |
|---|---|---|
| without either | 16.7° / 15.2° | 5.18 m |
| `gravity_window_alignment: true` | 6.0° / 4.8° | 2.78 m |
| + `gravity_alignment_relevel_map: true` (now in `rko_lio_urbannav_hk.yaml`) | 4.7° / 2.9° | 2.34 m |

The height still drifted (75 m range with re-levelling, 182 m without): the HDL-32E's beams
read about 0.7° high, which `lidar_elevation_offset_deg: 0.7` corrects
([height-drift note](urbannav-height-drift-2026-12.md); 3D APE 20.0 → 4.3 m). The shipped
UrbanNav configuration now sets all three, and the numbers published with it (sector check,
truck ray cast, the videos, the results above) were measured again with it; the translation
results barely moved, the yaw results did (above).

## Reproduce

```bash
python3 tools/readme_media/degeneracy_demo/render_degeneracy_real_demo.py \
  --bag ~/urbannav_dl/bag --tool /tmp/localizability_frames --out /tmp/urbannav_cov \
  --params ros/lidarslam/param/rko_lio_urbannav_hk.yaml \
  --lidar-topic /velodyne_points --imu-topic /imu/data --voxel 0.4 \
  --rko-param point_to_plane_diagnostics=true --source covariance --summary-only
python3 scripts/evaluate_covariance_consistency.py --odometry /tmp/urbannav_cov/odometry.npz \
  --gt ~/urbannav_dl/gt_enu_tum.txt
# the filter check; --stamp end and --process-noise default for the two settings, --order stamp
# for fixes on the scans' times
ROS_DOMAIN_ID=77 python3 scripts/evaluate_ekf_covariance.py --bag ~/urbannav_dl/bag \
  --params ros/lidarslam/param/rko_lio_urbannav_hk.yaml --gt ~/urbannav_dl/gt_enu_tum.txt \
  --scale 0 1e-7 1e-5 2.4e-5 1e-3 --out /tmp/ekf_check
# one fixed covariance: the same with another drive's bag and ground truth, and
# --constant-from /tmp/ekf_check/odometry_twist.npz --scale 2.4e-5 1e-4
# Mongkok: the part with ground truth, 105 GB streamed, 3 GB kept
python3 scripts/download_urbannav_hk.py ~/urbannav_mk --max-seconds 1200 \
  --bag-url 'https://www.dropbox.com/s/ee4fw96cdewebd0/UrbanNav-HK_Mongkok-20210518_sensors_part.bag?dl=1' \
  --gt-url 'https://www.dropbox.com/s/zqmxgf59bp7en6c/UrbanNav_mongkok_GT_part_raw.txt?dl=1'
# Whampoa: the dataset's Deep-Urban-1 folder holds a split zip (38 GB); unpack the bag and pass it
# with --bag-url file:///...
python3 scripts/evaluate_covariance_consistency.py --odometry /tmp/t4b/odometry.npz \
  --gt Tunneling_tunnel4_gt.txt
# the tilt table: run_urbannav_odometry.py with --set lidar_elevation_offset_deg=0 and
# --set gravity_window_alignment=false --set gravity_alignment_relevel_map=false
# (and with only the second false)
```
