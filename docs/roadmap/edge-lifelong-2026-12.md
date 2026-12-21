# Edge memory and lifelong SLAM with Nav2 (2026-12)

## Goal

Run the SLAM stack next to Nav2 on a Jetson Orin Nano 8 GB, for as long as the robot works,
mapping a place it keeps revisiting.

**Budget.** The SLAM process (frontend and backend) stays within 1 GiB RSS. More to the point,
it does not grow with run time once the place is mapped. The rest of the 8 GB goes to Nav2,
perception and the OS.

## Why memory grows today

The backend keeps a record per submap (`core/src/graph_based_slam/offline_pipeline.cpp`,
`SubmapRecord`):
- Only the latest `search_submap_num` submaps keep a PCL cloud.
- Every other submap keeps its scan message, packed and compressed in RAM. With
  `submap_cloud_max_error_m`, the coordinates are also quantised.
- The loop-search descriptors and the pose graph grow with the submap count as well.

A robot that keeps revisiting a place therefore grows linearly in memory, even though the map
stops growing. The main candidate fix moves the compressed clouds to disk and reads back only
the ones loop verification needs (the core already reads clouds through a provider, by submap
index). Graph growth on revisits is the second candidate (merging nodes in mapped places).

## Measurement

- `tools/rne_active_slam_env/run_closed_loop.py --route --route-repeat N --rss-log`: drive a
  world's fixed route N times.
- `rss.csv` holds the process RSS and the submap count every 10 s.
- The run log has the backend's submap cloud statistics (stored bytes).

Baseline: tunnel_loop route (398 m) six times, about 2.4 km and 40 simulated minutes, with
the core built from `develop`.

## Baseline (2026-12-21)

Core built from `develop` (3162be5). tunnel_loop route six times, 2,393 m in 2,421 simulated
seconds, 1,541 submaps, 113 loop edges, final-map ATE 3.1 cm.

| time | distance | RSS | submaps |
|---|---|---|---|
| 0 s | 0 m | 108 MiB | 0 |
| 480 s | 472 m | 242 MiB | 305 |
| 960 s | 948 m | 293 MiB | 612 |
| 1,440 s | 1,421 m | 313 MiB | 916 |
| 1,920 s | 1,897 m | 446 MiB | 1,222 |
| 2,400 s | 2,371 m | 506 MiB | 1,527 |

The process grows about 10 MiB per simulated minute, 0.26 MiB per submap. At that rate it would
pass 1 GiB in under two hours. The backend's log puts the compressed submap clouds at
164.1 MiB, which would be 580.9 MiB as PCL clouds. That is 41 % of the 400 MiB growth. The rest,
236 MiB, is still to be found. The harness's per-step timelines (`pose_uncertainty_timeline`,
`active_exploration_timeline`) are the first suspect.
