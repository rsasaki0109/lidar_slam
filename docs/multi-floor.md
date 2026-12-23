# Multi-Floor Mapping

Buildings repeat themselves: the corridor on the third floor looks like the one on the
second. A place-recognition descriptor (ScanContext, BEV, triangle) cannot tell the two
apart, and a loop closure between them folds the storeys of the map onto each other.

After the floor manager of [StrataSLAM](https://github.com/EasyNavigation/StrataSLAM), the
graph-based backend can segment the submap trajectory into floors and

- refuse every loop candidate on another floor than the query (`multi_floor_loop_gate`),
  before any registration is run (relocalization after an odometry failure takes its target
  submaps from the query's floor only, too), and
- save one map per floor next to `map.pcd` (`save_floor_maps`).

Both are off by default. The segmentation lives in
`core/include/graph_based_slam/floor_segmentation.hpp` (ROS-free, header-only) and is a pure
function of the submap positions, so the backend recomputes it on every loop search from the
current optimized poses and offline runs stay byte-for-byte repeatable.

## Ready-made settings

For a building with an elevator and a barometer on the robot, everything recommended on this page is
in two files in `ros/lidarslam/param/`, written for the StrataSLAM Summit XL recordings:

```bash
python3 -m lidarslam map BAG \
  --odometry-params ros/lidarslam/param/rko_lio_summit_xl.yaml \
  --backend-params ros/lidarslam/param/lidarslam_summit_xl_multi_floor.yaml --out OUT
```

They are the runs with `loop_max_drift_ratio` 0.01 in [Ramps](#ramps): floors 3.92 m apart come out
3.8 to 4.2 m apart after an elevator and 4.6 m after ramps. For another robot, change

- in the odometry file: the topics, the extrinsics, the ranges, and `lidar_elevation_offset_deg`
  (`scripts/calibrate_lidar_elevation.py`);
- in the backend file: `barometer_topic` and `floor_height_prior`.

## How floors are found

The map frame's z is taken as up.

- A submap stays on the current floor while its height is within `floor_min_vertical_change`
  (1.5 m) of the floor's reference height (the mean of the submaps of the current stay that are
  close to it).
- A larger climb opens a **transition**. It becomes a floor only once the robot travels
  `floor_plateau_travel_m` (10 m) horizontally on a plateau — the landing halfway up a stair
  flight is not a floor. A climb that comes back down is cancelled.
- A new plateau joins an already visited floor within 0.4 × `floor_min_vertical_change`
  (0.4 × `floor_height_prior` when a storey height prior is set), so going back down returns to
  the ground floor and its loop closures are allowed again. The heights compared first are
  the height changes across the transitions (each plateau against the last 10 m before its
  climb), so slow drift while the robot stays on a floor does not count; the floors' mean
  heights decide when that matches none.
- A "climb" flatter than `floor_min_transition_slope` (0.02, height change over horizontal
  travel) is odometry z-drift, not a floor change: the floor is re-anchored instead.
- Transitions are classified by their geometry: `elevator` (≤ 1.5 m horizontal travel),
  `stairs` (slope ≥ 0.35), `ramp` (gentler).

A submap in a transition (on stairs, a ramp, in an elevator) may close a loop only with
submaps less than `floor_min_vertical_change` away in height. Two submaps on different floors
may still close a loop when their current heights are within the level tolerance (0.4 ×
`floor_min_vertical_change`, or 0.4 × `floor_height_prior`): height drift on one flat floor can
read as a ramp and split that floor in two (see the HILTI check below).

## Using it

```yaml
graph_based_slam:
  ros__parameters:
    multi_floor_loop_gate: true
    save_floor_maps: true
    floor_min_vertical_change: 1.5
    floor_height_prior: 3.0      # optional storey height; 0 disables it
    floor_plateau_travel_m: 10.0
```

The same parameters are read by `graph_slam_offline_runner` (`save_floor_maps` with
`offline_map_bundle`), and the gate's (all but `save_floor_maps`) by the browser backend
(`web/slam_backend_web.cpp`). Each refused candidate is logged as
`Multi-floor gate rejects loop candidate …`.

With `save_floor_maps`, a map save writes

| File | Content |
| --- | --- |
| `floors.yaml` | floors (id, mean height, submap count), transitions (type, submaps, Δz, horizontal travel) and the file of each floor |
| `floors/floor_NNN.pcd` | the submaps of floor NNN, downsampled at `map_leaf_size` |

Submaps on stairs, ramps and in elevators belong to no floor map; `map.pcd` keeps everything.

## Barometer

A ride the LiDAR odometry hardly sees (a closed elevator cabin) still changes the air pressure
by about 12 Pa per metre. With `barometer_topic` (`sensor_msgs/FluidPressure`), the backend
filters the pressure into a height (`core/include/graph_based_slam/barometric_height.hpp`) and,
once every submap has one, segments floors on it instead of on the pose height, for the loop
gate, relocalization and `save_floor_maps` alike:

- hypsometric conversion at `barometer_temperature_k` (288.15 K);
- `barometer_reference_topic`: a static reference barometer; heights are taken against it,
  which cancels the weather (about 1 hPa, 8 m, over a day);
- a jump beyond `barometer_max_vertical_speed` × dt + `barometer_jump_margin_m` (5 m/s,
  0.6 m) is held back as a spike (dt is the longer of the last two sample intervals: a driver
  that stalls can stamp its old reading late); if it persists `barometer_step_confirm_s` (0.5 s) it is an
  air-pressure step (a door, ventilation) and is absorbed instead of moving the height;
- a first-order low-pass that settles within 1 % in `barometer_settle_time_s` (2 s).

Set `floor_height_prior` (3.0 for ordinary storeys) with a barometer: rides measured by
pressure alone can miss by most of a metre, more than the 0.6 m level tolerance without a prior
(see the real recordings below).

The barometer must publish from the first submap on (without a height for the first submap the
gate falls back to pose heights). If it stalls or stops later, a submap that has no height when it
is searched closes no loop: its floor is unknown. E3 below has a 5.8 s stall.

The live node subscribes to the topics. `python -m lidarslam map`, `backend` and `live` and
`graph_slam_offline_runner` read them from the log. The offline run logs how many submaps got a
height and warns when some did not; the Python commands stop when a configured topic is missing.
`map --backend-input` records the pressures with the backend input. `record_backend_input.sh`
does not, so a capture made with it has no barometer to replay.

```yaml
    multi_floor_loop_gate: true
    barometer_topic: /barometer/pressure
    barometer_reference_topic: ""   # optional base station
```

### Height correction

With `barometer_height_correction: true` (off by default, needs `barometer_topic`), a floor change
the odometry missed is also added to the odometry poses the pose graph is built from
(`core/include/graph_based_slam/floor_height_correction.hpp`), so the floors are no longer on top
of each other in `map.pcd`:

- only floor changes are corrected, and only when the odometry's height change is off by
  `floor_min_vertical_change` (1.5 m) or more. Stairs the odometry followed and heights within a
  floor stay the odometry's, so the barometer's noise and drift do not enter the map;
- a new floor is placed by the measured height change, averaged over `floor_plateau_travel_m` of
  travel on both sides of the ride;
- a floor visited before is placed on its earlier submaps, so the errors of the rides do not add
  up: by the median height difference over the whole stay, each submap against the nearest earlier
  one within `floor_plateau_travel_m`. Without such a pair the measured change is used.

The correction is taken anew in each pose-graph optimization. The live node optimizes when a loop
closes and when the map is saved, so its map → odom transform shows a ride's height only then.

`barometer_climb_correction: true` (off by default, needs `barometer_height_correction`) first takes
out the height the odometry gains per metre travelled, as a LiDAR mounted a fraction of a degree off
gives it. Within each stay on a floor, every submap is paired with the nearest earlier one of the
same stay within 2 m that lies at least 20 m of travel back; the climb per metre is the
least-squares fit of the height differences over the travel between them. A stay with fewer than 10
pairs is left alone, and a ramp driven up and down again keeps its height. The barometer only
tells the stays apart, and pairs whose barometric heights differ by half of
`floor_min_vertical_change` or more are dropped: its own slope over a stay is as noisy as the climb.

## Synthetic check

`core/test/gtest/test_multi_floor_scenario.cpp` builds a two-storey building whose storeys are
identical (a 40 × 20 m ring corridor with the same irregular pillars on both, 3 m storey height)
and drives the backend (`GraphSlamApplication`: ScanContext and distance candidates, NDT, the
loop gates and g2o, with the loop settings of `lidarslam_mid360_rko_graph.yaml`) through it:
ground floor, elevator up, upper floor, elevator down, ground floor (163 submaps). The odometry
has a 1 % scale error, 0.6 mrad/m heading drift and 2 mm/m climb drift. Loops are counted by
the ground-truth storey of their two submaps.

| run | cross-storey loops | same-storey loops | elevator loops | RMSE [m] | max abs(dz) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| odometry only | - | - | - | 1.829 | - |
| `multi_floor_loop_gate: false` | 2 | 2 | 0 | 1.499 | 3.252 |
| `multi_floor_loop_gate: true` | 0 | 2 | 1 | 0.478 | 0.373 |

Without the gate, ScanContext (which keeps no absolute height) matches upper-floor submaps
with the ones below, registration aligns the identical storeys, and the accepted loops pull
part of the upper floor down by a full storey. With the gate those candidates are dropped
before registration, and the loops within each storey still close. This is one synthetic
building, not an accuracy claim for real data.

```bash
MULTI_FLOOR_SCENARIO_LOG=1 ./test_multi_floor_scenario   # also prints every loop-search line
```

## HILTI 2022 exp03 (construction stairs)

`exp03_construction_stairs` walks down two storeys of a building site by the stairs and back
up. Its 17 ground-truth control points lie at three heights: +2.03, −1.03 and −4.08 m. Setup:

- `python -m lidarslam map` on the raw ROS 1 bag;
- `configs/hilti2022/rko_lio_hilti2022_pandar.yaml` odometry, with `base_frame: base_link`
  added, which the pip package requires;
- `ros/lidarslam/param/lidarslam.yaml` backend, `save_floor_maps: true`.

The run has 134 submaps over 208 m, and odometry is byte-identical across runs. APE is
SE(3)-aligned RMSE at the control points: `scripts/ape_from_tum.py --interpolate`, scored on
the odometry poses carried by their submap's optimized correction.

| `multi_floor_loop_gate` | loop edges | candidates dropped by the gate | APE RMSE [m] |
| --- | ---: | ---: | ---: |
| false | 1 (26 → 114) | 0 | 0.784 |
| true, labels only (before this change) | 0 | 92 | 0.790 |
| true (same-height rule) | 1 (26 → 114) | 76 | 0.784 |

Odometry alone scores 0.790 m. The one loop edge joins two submaps at the same spot on the
bottom floor: for both submaps the nearest control point, 7 s away, is the same point at
−4.08 m.

The segmentation from pose heights is wrong on this run:

- It found 3 levels at +0.28, −3.73 and −2.01 m, against the 3 storeys 3.05 m apart in the
  ground truth.
- The odometry height drifts on the flat bottom floor, up to ±1.7 m after alignment. A
  1.6 m rise over 27 m (slope 0.06) was taken as a ramp, splitting that floor into levels 1
  and 2.
- Gating by label alone therefore dropped the only true loop, at an estimated dz of
  −0.09 m. With the same-height rule the loop closes again, and the optimized trajectory is
  byte-identical to the gate-off run.

The gate removed 76 candidates before registration. With the gate off, NDT fitness rejected
those candidates anyway, so on this sequence the gate saves registrations but does not change
the map. The floor maps (`floors/floor_NNN.pcd`) follow the wrong levels. On this odometry,
`save_floor_maps` needs barometer heights or a more stable height estimate.

HILTI 2022 has no barometer. To test the barometer path on this run, a **simulated** pressure
was added to its backend input: the odometry height, corrected to the control points (so it
uses the ground truth), with 1.5 Pa (0.13 m) of white noise. This shows what the segmentation
does with good heights, not how a real barometer performs.

| Floor heights | levels [m] | loop edges |
| --- | --- | ---: |
| pose | +0.28, −3.73, −2.01 | 1 (26 → 114) |
| simulated barometer | +0.30, −5.08 | 1 (26 → 114) |

The bottom floor is one level again (107 submaps) and the true loop stays; the optimized
trajectory is unchanged. The middle storey is not a level: the segmentation found no
plateau of `floor_plateau_travel_m` (10 m) there, so it counts as part of the
stairs. The climb back up stays an open transition, because the walk ends right after it.

## Real barometer: StrataSLAM's Summit XL recordings

[Eight recordings](https://doi.org/10.5281/zenodo.24899584) (CC BY 4.0) of a Robotnik Summit XL
in a building whose floors share their layout, 3.92 m apart (measured on the stairs) and joined
by an elevator: 32-beam LiDAR, IMU and the barometer of a ZED 2, without a base station. E1 and
E3 go floor 1 → 2 → 1, E4 goes 1 → 2 → 3 → 1.

```yaml
# rko_summit.yaml: the IMU is mounted with x and y reversed (its TF does not say so)
base_frame: base_link
odom_frame: odom
extrinsic_imu2base_quat_xyzw_xyz: [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0]
extrinsic_lidar2base_quat_xyzw_xyz: [0.0, 0.0, 0.0, 1.0, -0.1181, 0.0, 0.4486]
initialization_phase: true
deskew: true
voxel_size: 0.25
min_range: 0.8
max_range: 60.0
double_downsample: true
```

```bash
python -m lidarslam map summit_20261203_120119_E3 --odometry-params rko_summit.yaml \
  --backend-params ros/lidarslam/param/lidarslam.yaml \
  --lidar-topic /front_laser/points --imu-topic /imu/data --out e3 \
  -p multi_floor_loop_gate:=true -p save_floor_maps:=true -p floor_height_prior:=3.0 \
  -p barometer_topic:=/zed2/zed_node/atm_press
```

There is no reference trajectory. A loop edge counts as wrong when its submaps lie on different
sides of an elevator ride, with the rides timed on the raw pressure, so the floor labels are not
independent of the barometer. "Gate off" is the same setup with `multi_floor_loop_gate: false`.
E3 and E4 were replayed from their recorded backend input (`map --backend-input`, `backend`).

| Recording | submaps | loops, gate off | wrong | loops, gate on + barometer | wrong | floors found |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| E1 | 442 | 13 | 10 | 3 | 0 | 2 of 2 |
| E3 | 500 | 22 | 15 | 7 | 0 | 2 of 2 |
| E4 | 578 | 17 | 14 | 4 | 0 | 3 of 3 |

- **Pose heights do not help here.** The odometry does not see the rides: on E3 the gate on pose
  heights dropped no candidate and kept all 15 wrong loops.
- **A sensor stall was taken for a pressure step.** In E3's ride down the driver stalled for
  0.9 s, stamped its old reading late, and the next sample was 1.4 m lower. The filter used to
  absorb that as a step, so floor 1 came back as a third floor, the gate dropped 199 candidates
  on the right floor and no loop joined the first and last visit. Now none is dropped and 3
  loops join the two visits.
- **The prior is needed on E4.** Its rides read +4.2, +4.2 and −7.6 m, so the return to floor 1
  misses by 0.8 m. Without `floor_height_prior` it opens a fourth floor. E1 and E3 come out the
  same with and without the prior.
- **Matching on height changes** (instead of mean heights) did not decide any of the three
  recordings; a synthetic test covers the longer drift it is meant for.

In those runs `map.pcd` has the floors on top of each other: the barometer only labels submaps.
The same runs with `barometer_height_correction: true` keep the same loop edges and separate them.
Median height difference of the optimized submaps, each against the horizontally nearest one of
the other visit within 2 m (RMS error against the expected value in brackets):

| Recording | visits | expected [m] | correction off [m] | correction on [m] |
| --- | --- | ---: | ---: | ---: |
| E1 | floor 1 → 2 | +3.92 | 0.00 (3.82) | +3.85 (0.28) |
| E1 | floor 1, last − first | 0 | 0.00 (0.64) | +0.01 (0.64) |
| E3 | floor 1 → 2 | +3.92 | −0.34 (4.22) | +3.53 (0.39) |
| E3 | floor 1, last − first | 0 | −0.11 (0.11) | −0.11 (0.11) |
| E4 | floor 1 → 2 | +3.92 | +0.07 (3.75) | +4.05 (0.37) |
| E4 | floor 2 → 3 | +3.92 | +0.05 (3.86) | +4.30 (0.38) |
| E4 | floor 1, last − first | 0 | −0.97 (0.85) | +0.03 (0.86) |

- In the points themselves, the ground of E1's floor maps goes from 0.12 m to 3.97 m apart
  (median over 1 m cells seen on both floors).
- What stays is the odometry's drift within a visit, up to about a metre along the corridor. On E1
  and E4 the last visit to floor 1 fits the first over the corridor but is 1.0 and 1.5 m above it at
  the elevator door, and no loop joins those two visits.
- Placing a known floor by its entrance alone was tried first and fitted worse: the last visit to
  floor 1 was 0.9 m (E1) and 1.5 m (E4) too low over the corridor. The choice was made on these
  recordings, so they are not an independent check of it.

### The tilt within a floor

The heights above still climb by up to 7.6 m along a 100 m corridor. The barometer has the corridors
level (0.004 m/m or less against the distance from the elevator, odometry up to 0.068), and the
odometry's pitch changes sign when the robot turns back, so the odometry's world frame is tilted.
Loops cannot remove it: every visit is bent alike. Two existing RKO-LIO settings do most of it, added
to `rko_summit.yaml`:

```yaml
gravity_window_alignment: true        # re-level the frame on a 20 s accelerometer window
gravity_alignment_relevel_map: true
lidar_elevation_offset_deg: 0.7       # beams that read high (see the UrbanNav height-drift note)
```

Same backend parameters, `barometer_height_correction: true`:

| Recording | odometry | height range per visit [m] | loops (wrong floor) | floor 1, last − first, RMS [m] | ground of floor 2 − floor 1 [m] |
| --- | --- | --- | ---: | ---: | ---: |
| E1 | as above | 2.34 / 2.18 / 0.87 | 3 (0) | 0.64 | 3.97 |
| E1 | levelled | 0.44 / 0.43 / 0.61 | 8 (0) | 0.22 | 3.54 |
| E3 | as above | 3.87 / 3.34 / 3.73 | 7 (0) | 0.11 | 3.64 |
| E3 | levelled | 0.72 / 1.75 / 0.52 | 2 (0) | 0.15 | 4.77 |

- The gravity alignment takes out the tilt. What is left climbs with the distance travelled, 0.6 m
  (E1) and 1.6 m (E3) per 100 m, which the elevation offset lowers. 0.7° was extrapolated from E1
  (0 and 0.3°) and then used on E3 unchanged. It is not a calibration: E1 would need about 0.6°, E3
  about 0.9°, and E3 still climbs 0.3 to 0.55 m per 100 m.
- That remaining climb costs E3 its loops between the first and last visit (corrections of about
  2.5 m against the 0.5 m `loop_max_translation_delta`) and widens its floor gap.
- Loosen that limit only together with `gravity_prior_info` (next section).
- E1's floor gap now follows the barometer, which reads 3.5 m for that ride.

### Loops between the visits

On the levelled odometry, limits that grow with the distance travelled let the visits close loops:

```yaml
loop_max_translation_delta: 15.0
loop_max_rotation_delta_deg: 15.0
loop_max_drift_ratio: 0.005           # and loop_max_drift_offset_m 0.5
loop_max_drift_rotation_deg_per_m: 0.02
loop_max_drift_rotation_offset_deg: 2.0
gravity_prior_info: 10000.0           # needed: keeps the graph level
```

| Recording | loop limits | `gravity_prior_info` | loops (first to last visit) | height range per visit [m] | floor 1, last − first, RMS [m] |
| --- | --- | ---: | ---: | --- | ---: |
| E1 | default | 0 | 8 (3) | 0.44 / 0.43 / 0.61 | 0.22 |
| E1 | by travel | 0 | 20 (9) | 1.69 / 2.42 / 2.22 | 0.17 |
| E1 | by travel | 10000 | 20 (9) | 0.29 / 0.32 / 0.19 | 0.10 |
| E3 | default | 0 | 2 (0) | 0.72 / 1.75 / 0.52 | 0.15 |
| E3 | by travel | 0 | 12 (3) | 1.82 / 6.70 / 13.75 | 4.58 |
| E3 | by travel | 10000 | 12 (3) | 0.44 / 1.00 / 0.48 | 0.49 |

- No loop joins two floors in any of these runs.
- Without the prior the graph takes up the 1 to 2 m height corrections of the loops by tilting: on E3
  by 13°, although no loop measures more than 2° of tilt against the levelled odometry.
- The prior holds every submap to the odometry's roll and pitch, so use it only on an odometry that
  is level (the settings above); on a tilted one it would hold the tilt.
- The gain is clear on E1. On E3 the visits are joined, but no flatter than with the default limits
  by more than a few decimetres, and floor 2 is 5.05 m above floor 1 (true 3.92 m).
- The prior was tried at 10⁴ and 10⁶ on E3, and 10⁴ then used on E1 unchanged.
- `registration_method: NDT_SMALL_GICP` (`gicp_max_correspondence_distance` 0.5,
  `gicp_transformation_epsilon` 0.0001) gave much the same maps as NDT with the prior (E1 0.24 / 0.32
  / 0.15 m and 0.06 m RMS, E3 0.42 / 0.99 / 0.72 m and 0.42 m), and tilted E3 as badly without it.

### The remaining climb

`barometer_climb_correction: true` on the same levelled odometry:

| Recording | loop limits and prior | climb correction | height range per visit [m] | floor 1, last − first, RMS [m] | ground of floor 2 − floor 1 [m] |
| --- | --- | --- | --- | ---: | ---: |
| E1 | default | off | 0.44 / 0.43 / 0.61 | 0.22 | 3.54 |
| E1 | default | on | 0.35 / 0.21 / 0.56 | 0.21 | 3.86 |
| E1 | by travel, 10000 | off | 0.29 / 0.32 / 0.19 | 0.10 | 3.51 |
| E1 | by travel, 10000 | on | 0.14 / 0.22 / 0.24 | 0.09 | 3.81 |
| E3 | default | off | 0.72 / 1.75 / 0.52 | 0.15 | 4.77 |
| E3 | default | on | 0.71 / 0.65 / 0.70 | 0.15 | 3.99 |
| E3 | by travel, 10000 | off | 0.44 / 1.00 / 0.48 | 0.49 | 5.05 |
| E3 | by travel, 10000 | on | 0.13 / 0.23 / 0.24 | 0.08 | 4.00 |

- The floors are 3.92 m apart. The loops are the same with the correction on and off.
- The climb removed is −0.12 to −0.19 m per 100 m on E1 and 0.24 to 0.52 on E3.
- It does not replace the levelling. On E4 with the tilted odometry of the first table it changes
  little: height range 7.53 / 4.46 / 4.70 / 7.82 → 7.41 / 4.20 / 4.44 / 6.96 m, floor gaps 3.24 and
  4.35 → 3.18 and 4.34 m.

The method and all settings were worked out on E1 and E3. They were then run unchanged on three
other recordings: E2 and RR for the first time, E4 seen before only with the tilted odometry.

| Recording | loop limits and prior | climb correction | height range per visit [m] | floor 1, last − first, RMS [m] | ground of the next floor up [m] |
| --- | --- | --- | --- | ---: | ---: |
| E2 | default | off | 0.60 / 1.90 / 2.58 | 0.95 | 4.88 |
| E2 | default | on | 0.74 / 1.79 / 2.80 | 0.92 | 4.28 |
| E2 | by travel, 10000 | off | 0.29 / 0.50 / 0.22 | 0.09 | 4.51 |
| E2 | by travel, 10000 | on | 0.14 / 0.28 / 0.16 | 0.12 | 4.18 |
| E4 | default | off | 1.70 / 0.92 / 0.76 / 1.43 | 0.61 | 5.57, 4.71 |
| E4 | default | on | 0.52 / 0.28 / 0.31 / 0.41 | 0.11 | 4.35, 3.95 |
| E4 | by travel, 10000 | off | 0.74 / 0.25 / 0.20 / 0.41 | 2.57 | 6.92, 4.04 |
| E4 | by travel, 10000 | on | 0.61 / 0.27 / 0.20 / 0.40 | 0.28 | 4.28, 4.03 |

- The floor gaps come closer to 3.92 m on both, and no loop joins two floors.
- With the default limits, E2 gets no flatter: two of its three visits lose 0.14 and 0.22 m.
- Use the three together: the climb correction, the limits by travel and the prior. Without the climb
  correction, E4's last visit to floor 1 ends 2.6 m off the first and its first gap grows to 6.9 m.
- **Ramps need more** (see [Ramps](#ramps)). RR drives from P2 down a ramp to P1 and back up, 3.92 m each way. The
  correction does not flatten the ramps, but it leaves most of the error, because the ramps
  themselves are driven without coming back to the same place: down 0.57 → 2.62 m, up 7.75 → 6.70 m,
  and the end is 4.1 m above the start instead of 6.3 m (default limits; the same by travel within
  0.2 m with the correction on). No floor change counts as missed there, so
  `barometer_height_correction` adds nothing, and no loop joins the two visits to P2.

### The elevation offset

`scripts/calibrate_lidar_elevation.py` (probes 0 and 0.7°, its defaults) on the levelled odometry:

| Recording | date | offset without climb [°] | quarters of the revisits [°] |
| --- | --- | ---: | --- |
| E1 | 30 Nov | 0.58 | 0.55 to 0.66 |
| E2 | 1 Dec | 0.82 | 0.79 to 0.88 |
| E3 | 3 Dec | 0.91 | 0.86 to 0.98 |
| E4 | 3 Dec | 1.10 | 0.92 to 1.33 |

One robot and one LiDAR, but no single value: E1's range does not meet the others, so something
besides a fixed mounting angle climbs too. The cause is not known. The mean, 0.85°, was fixed as the
value to try before any run with it, with RR kept out of it as the check. All with the climb
correction, the limits by travel and the prior:

| Recording | measure (true value) | 0.7° | 0.85° |
| --- | --- | ---: | ---: |
| RR | ramp down (3.92 m) | 2.49 | 3.29 |
| RR | ramp up (3.92 m) | 6.69 | 5.96 |
| RR | end above the start (0 m) | 4.15 | 2.67 |
| E1 | floor 1 → 2 (3.92 m) | 3.81 | 3.77 |
| E2 | floor 1 → 2 (3.92 m) | 4.18 | 4.20 |
| E3 | floor 1 → 2 (3.92 m) | 4.00 | 3.93 |
| E4 | floors 1 → 2, 2 → 3 (3.92 m each) | 4.28, 4.03 | 4.20, 4.05 |

- On RR, where the climb correction cannot reach the ramps, the offset matters, and 2.7 m remain.
- On the elevator recordings the climb correction makes up for the offset: the gaps move by at most
  0.08 m, and the height range per visit stays below 0.5 m.
- On another robot, calibrate on a drive that returns to its places instead of taking 0.7 or 0.85.

### Ramps

RR's 2.7 m were loops refused by a narrow margin. On its way back it passes the same places as on the
way out, and dozens of candidates agreed on a correction of 2.4 m, but `loop_max_drift_ratio` 0.005
allows 2.1 to 2.3 m there. The odometry drifts by 0.7 to 1 % of the travel in height on that course.
With 0.01 and everything else as before (0.85°, climb correction, prior):

| Recording | measure (true value) | 0.005 | 0.01 |
| --- | --- | ---: | ---: |
| RR | loops | 11 | 17 |
| RR | ramp down (3.92 m) | 3.29 | 4.63 |
| RR | ramp up (3.92 m) | 5.96 | 4.66 |
| RR | end above the start (0 m) | 2.67 | 0.01 |
| E1 | floor 1 → 2 (3.92 m) | 3.77 | 3.77 |
| E2 | floor 1 → 2 (3.92 m) | 4.20 | 4.20 |
| E3 | floor 1 → 2 (3.92 m) | 3.93 | 3.93 |
| E4 | floors 1 → 2, 2 → 3 (3.92 m each) | 4.20, 4.05 | 4.20, 4.05 |

- All 17 loops of RR join places less than 4 m apart horizontally and 0.8 m on the barometer.
- E1 to E4 keep their height ranges per visit, and no loop joins two floors.
- The value was chosen on RR, so RR is no independent check of it. E1 to E4 only show that it does
  no harm. The lower floor is still 0.7 m too low: nothing measures the ramp itself again.
- The barometer alone reads 4.15 m down and 3.72 m up. Blending it into the heights was tried and
  dropped: it carries the weather into the map (E3's way down 3.0 m instead of 3.95 m).

## Limits

- Without `barometer_height_correction`, both floors have the same z in `map.pcd` after an elevator
  ride the odometry missed. With it, the odometry's height drift within a floor stays;
  `barometer_climb_correction` takes out only the part that grows with the distance travelled, and
  only where a stay comes back to the same places. Between floors, on ramps, it does nothing;
  there the height rests on the loops.
- An elevator ride can be reported as `stairs`: the horizontal travel is taken between two
  submaps, whose spacing (1.5 m) is at the 1.5 m limit for `elevator`.
- The floor change must show up in the pose height. A ride the odometry does not see (an
  elevator without IMU or barometer evidence, a LiDAR-degenerate shaft) leaves two floors in one.
- Long, slow ramps (car parks) whose slope is below `floor_min_transition_slope` are treated as
  drift; lower the threshold if a ramp should split floors.
- Slow height drift on a flat floor at a ramp-like slope (above `floor_min_transition_slope`)
  splits one floor into two levels, as on HILTI exp03. The same-height rule keeps such a split
  from blocking loops, but the floor report and floor maps follow it.
