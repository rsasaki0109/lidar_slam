# Multi-Floor Mapping

Buildings repeat themselves: the corridor on the third floor looks like the one on the
second. A place-recognition descriptor (ScanContext, BEV, triangle) cannot tell the two
apart, and a loop closure between them folds the storeys of the map onto each other.

After the floor manager of [StrataSLAM](https://github.com/EasyNavigation/StrataSLAM), the
graph-based backend can segment the submap trajectory into floors and

- refuse every loop candidate on another floor than the query (`multi_floor_loop_gate`),
  before any registration is run, and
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

## Limits

- The floor change must show up in the pose height. A ride the odometry does not see (an
  elevator without IMU or barometer evidence, a LiDAR-degenerate shaft) leaves two floors in one.
- Long, slow ramps (car parks) whose slope is below `floor_min_transition_slope` are treated as
  drift; lower the threshold if a ramp should split floors.
- Relocalization after an odometry failure does not use the floor gate yet.
