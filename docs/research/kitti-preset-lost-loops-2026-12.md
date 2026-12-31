# Loops lost by the KITTI preset when the odometry drifts (2026-12)

**Question:** can loop closure stop partway on a real drive, and is `loop_edge_dedup_index_window` the reason, as in the synthetic room test?

**Answer:** it can with `lidarslam_kitti_velodyne.yaml`, but the window is not the reason. The preset searched for loops from the uncorrected odometry. `loop_search_from_optimized_poses: true` brings the lost loops back.

## Setup

- **Drive:** KITTI raw 2011_09_30_drive_0018 (CC BY-NC-SA 3.0, Geiger et al., IJRR 2013), 2.2 km by car, all 2762 scans, fetched with `scripts/fetch_kitti_raw_drive.py --voxel 0.1`.
  It drives on a road it already took at 930-1164, 1838-1955 and 1999-2078 m.
- **Odometry:** RKO-LIO with `bench_report/data/long_term_2026-11/rko_lio_kitti_raw.yaml`, run once. The backend replays its recorded output.
- **Drift:** six more replays add a random-walk heading error to that odometry, 0.05 or 0.1 deg/sqrt(m), three seeds each.
- **Error:** RMSE of the 2D position against the GNSS/INS reference after a rigid alignment.
- `use_save_map_in_loop: false` and `ndt_num_threads: 1` in every run.

The limits below were fixed before measuring.

## The window does not matter here

`lidarslam_urbannav_hk.yaml` with a loop search at every submap, 2D error in m:

| Replay | Odometry | Window 2 | Window 8 | Window 20 |
| --- | --- | --- | --- | --- |
| as recorded | 3.17 | 0.64 | 0.63 | 0.63 |
| 0.05, seed 1 | 4.20 | 0.81 | 0.83 | 0.83 |
| 0.05, seed 2 | 2.22 | 0.72 | 0.71 | 0.74 |
| 0.05, seed 3 | 5.61 | 0.96 | 0.96 | 0.96 |
| 0.1, seed 1 | 6.41 | 1.09 | 1.19 | 1.37 |
| 0.1, seed 2 | 6.23 | 0.88 | 0.88 | 0.94 |
| 0.1, seed 3 | 8.16 | 1.64 | 1.65 | 1.64 |

Windows 2 and 8 differ by at most 0.10 m; the limit for "does not matter" was 0.2 m.

## The KITTI preset loses a whole revisit

In three of the six drifted replays the preset closed no loop between 1838 and 1955 m. There the odometry was 7 to 30 m away from the earlier pass, while the pose graph had already been corrected by the loops before.
Turning on `loop_search_from_optimized_poses`, and nothing else:

| Replay | 2D error before | after | Largest error before | after | Loops at 1838-1955 m before | after |
| --- | --- | --- | --- | --- | --- | --- |
| as recorded | 1.03 | 0.93 | 2.9 | 2.2 | 3 | 5 |
| 0.05, seed 3 | 3.44 | 1.31 | 13.0 | 2.1 | 0 | 4 |
| 0.1, seed 2 | 1.96 | 1.12 | 7.0 | 3.6 | 0 | 4 |
| 0.1, seed 3 | 4.72 | 1.76 | 18.4 | 2.9 | 0 | 4 |

- **The limit was narrowly missed:** every broken replay had to end below 1.75 m; the last one has 1.758 m. The other conditions held: a loop on the lost stretch in each replay, and at most 0.1 m of harm to the drive as recorded.
- **No wrong loop:** in all of these runs the length of each accepted loop edge agrees with the reference to within 1.3 m, before and after.

## Not covered

- One drive only. Other KITTI sequences, whose published results used the preset before this change, were not measured again.
- The other three drifted replays kept their loops with the old preset (1.07, 1.09 and 1.20 m) and were not run with the new one.
- Handheld and indoor recordings.
