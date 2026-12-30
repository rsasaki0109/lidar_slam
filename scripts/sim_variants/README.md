# Simulated variants: regression tests with an exact ground truth

A recorded drive replays one path. Simulated variants add the same place driven 1 m to either side, with the
LiDAR scans rendered from a Gaussian splat of the place, so every variant's ground truth is known exactly (the
simulator chose the poses). `check_variants.py` maps each variant with the ROS-free `python3 -m lidarslam map` and
judges its odometry ATE against that truth; `.github/workflows/sim-variants.yml` runs it nightly.

## What it catches, and what it does not

KITTI 0018 segment e (about 300 m, 190 scans at 5 Hz), RobotNativeEngine example 165 with `--planar-depth --ground
--ground-snap 0.5`, packed at azimuth stride 2 (0.4 deg; contract `configs/sim_variants/kitti0018_e_v2.json`),
odometry `bench_report/data/long_term_2026-11/rko_lio_kitti_raw.yaml`:

| variant | odometry ATE, stride 2 (CI baseline) | stride 2, another machine | full resolution |
|---|---:|---:|---:|
| recorded path (d0) | 0.358 m | 0.347 m | 0.317 m |
| 1 m left (d+1) | 0.328 m | 0.340 m | 0.315 m |
| 1 m right (d-1) | 0.372 m | 0.372 m | 0.346 m |

Runs are deterministic on one machine (a repeat gives the same ATE to the millimetre; two CI runs agree), so any
change shows; another machine can differ by about 1 cm, so the baselines are the CI runner's. Regressions
injected on d0, on the CI runner (baseline 0.358 m): ICP `max_iterations` 50 -> 2 gives 1.553 m, a 2-degree yaw error
in the LiDAR extrinsic 0.318 m, and `voxel_size` 0.25 -> 1.0 gives 0.246 m. The last two lower the ATE, so an upper
limit cannot catch them; CI therefore passes `--fail-on-change`, which fails a variant whose ATE is 1 cm or more
(contract `tolerance.change_m`) away from its baseline in either direction, and all three fail. The splat's
own geometry error (scans land 0.13 m off the real place; `bench_report/data/kitti_splat_lidar_2026-12/`) sets a
floor of about 0.3 m, so a lower ATE is not proof of a better SLAM: a failure says that the behaviour changed, and a
human judges whether for the better.

The ATE only sees positions: with the LiDAR yaw wrong by 0.5 degrees it moves by 2 mm (0.356 m). So the mean heading
error (yaw of the estimated base against the truth, after the same alignment) is judged too, and must stay within 0.2
degrees (contract `tolerance.max_mean_heading_error_deg`; 10 cm at 30 m) whether or not `--fail-on-change` is given. The
three variants give -0.02, +0.03 and -0.03 degrees; a yaw error of 2, 0.5 and -0.5 degrees gives -2.02, -0.53 and +0.48.
It is a mean over the drive, so it finds a constant offset, not a heading that wanders and comes back; roll and pitch
are not judged.

When a change is intended, update the baselines in the same pull request: run the `sim-variants` workflow on the
branch, copy the ATEs it prints into the contract's `baseline_odometry_ate_m` values and the table above, and say why they moved. Take
them from CI, not from your machine; without `--fail-on-change` (the default, for local use) only the upper limit fails.

## Files

- `shift_poses.py IN.tum OUT.tum D`: the poses moved D m sideways (the truth).
- `variant_bag.py SRC_BAG SIM_DIR OUT_BAG`: a rosbag2 of the simulated scans plus the source bag's IMU. The IMU is the
  recorded one: 1 m sideways it misses the lever-arm term of the turns (about 0.1 m/s^2 at 0.3 rad/s).
- `ate_exact.py TRUTH_LIDAR.tum EST_BASE.tum [extrinsic]`: SE(3)-aligned ATE and mean heading error against the truth.
- `compact_variant.py pack BAG OUT.npz.xz [--stride S]` / `unpack IN.npz.xz OUT_BAG`: a variant bag as one small file
  (each scan a 64-ring range image in 2 mm units, every S-th 0.2-degree column; the IMU as raw messages) and back.
- `check_variants.py CONTRACT.json OUT_DIR [--bags BAG_ROOT] [--fail-on-change]`: the test; it unpacks the contract's packed
  variants (contract `configs/sim_variants/kitti0018_e_v2.json`).
- `make_variants.sh SPLAT GROUND POSES SOURCE_BAG OUT_DIR [D ...]`: builds the variants (needs RobotNativeEngine example
  165, visloc-rs `gsplat_render_server` and a Vulkan device; lavapipe on a CPU takes about 2.5 min per variant).

## Data and license

The KITTI variants are derived from KITTI raw data (CC BY-NC-SA 3.0, Geiger et al., "Vision meets Robotics: The
KITTI Dataset", IJRR 2013): non-commercial use only, with attribution, and shared alike. The packed variants live in
`configs/sim_variants/kitti0018_e/` (25 MB, with `NOTICE.txt`). For commercial use, build variants from your own
recordings with `make_variants.sh`.
