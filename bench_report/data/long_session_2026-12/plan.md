# Long sessions that get slower

Log: the whole of NCLT 2012-02-02 (98 min, one robot over one campus), odometry `rko_lio_nclt.yaml`,
backend `lidarslam_mid360_rko_graph_walking.yaml`, into an empty store, 4 cores, `soak.py`.

Before: at minute 50, back on roads it had driven, a scan took 133 ms on average and up to 3 s, with 100 ms
between scans. (Another job had the other cores.) Cause: each new loop solved the whole pose graph again from the
odometry's poses for the live correction, so the cost of a loop grew with the drive.

Change: the live correction starts from the solution of the one before.

Written before the changed build was measured. It stays if
1. the finished map and pose graph (`map.pcd`, `pose_graph.g2o`, `loop_edges.csv`) are byte-identical: they are solved
   from the odometry's poses at the end as before;
2. the live position (`trajectory_causal.tum`) differs by at most 5 cm at the 95th percentile, and its error against
   the ground truth is no more than 1 cm larger;
3. the pose graph's share of the time over the last 30 minutes of data falls by at least half.
