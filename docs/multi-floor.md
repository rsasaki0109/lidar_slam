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
  the ground floor and its loop closures are allowed again.
- A "climb" flatter than `floor_min_transition_slope` (0.02, height change over horizontal
  travel) is odometry z-drift, not a floor change: the floor is re-anchored instead.
- Transitions are classified by their geometry: `elevator` (≤ 1.5 m horizontal travel),
  `stairs` (slope ≥ 0.35), `ramp` (gentler).

A submap in a transition (on stairs, a ramp, in an elevator) may close a loop only with
submaps less than `floor_min_vertical_change` away in height.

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
`offline_map_bundle`). Each refused candidate is logged as
`Multi-floor gate rejects loop candidate …`.

With `save_floor_maps`, a map save writes

| File | Content |
| --- | --- |
| `floors.yaml` | floors (id, mean height, submap count), transitions (type, submaps, Δz, horizontal travel) and the file of each floor |
| `floors/floor_NNN.pcd` | the submaps of floor NNN, downsampled at `map_leaf_size` |

Submaps on stairs, ramps and in elevators belong to no floor map; `map.pcd` keeps everything.

## Barometer

A ride the LiDAR odometry hardly sees (a closed elevator cabin) still changes the air pressure
by about 12 Pa per metre. With `barometer_topic` (`sensor_msgs/FluidPressure`), the live node
filters the pressure into a height (`core/include/graph_based_slam/barometric_height.hpp`) and,
once every submap has one, segments floors on it instead of on the pose height, for the loop
gate, relocalization and `save_floor_maps` alike:

- hypsometric conversion at `barometer_temperature_k` (288.15 K);
- `barometer_reference_topic`: a static reference barometer; heights are taken against it,
  which cancels the weather (about 1 hPa, 8 m, over a day);
- a jump beyond `barometer_max_vertical_speed` × dt + `barometer_jump_margin_m` (5 m/s,
  0.6 m) is held back as a spike; if it persists `barometer_step_confirm_s` (0.5 s) it is an
  air-pressure step (a door, ventilation) and is absorbed instead of moving the height;
- a first-order low-pass that settles within 1 % in `barometer_settle_time_s` (2 s).

The barometer must publish from the first submap on (a submap without a height makes the gate
fall back to pose heights). The offline runner does not read barometer messages.

```yaml
    multi_floor_loop_gate: true
    barometer_topic: /barometer/pressure
    barometer_reference_topic: ""   # optional base station
```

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

## Limits

- The floor change must show up in the pose height. A ride the odometry does not see (an
  elevator without IMU or barometer evidence, a LiDAR-degenerate shaft) leaves two floors in one.
- Long, slow ramps (car parks) whose slope is below `floor_min_transition_slope` are treated as
  drift; lower the threshold if a ramp should split floors.
