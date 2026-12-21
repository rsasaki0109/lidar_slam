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
