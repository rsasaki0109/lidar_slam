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

## What the first change left (added while the changed build was at minute 75)

The graph's share fell to nothing (1 of 1923 samples), and minute 73 still took 198 ms per scan (207 before): **the cause
above was not the main one.** 94% of the time is the registration of loop candidates. The search starts them at the
odometry's poses; the corrections they come back with grow from 0.3 m (median) in the first submaps to 20 m after 70
minutes, up to 116 m, and an alignment that starts that far off runs through its steps for up to 7 s to be refused: between
submaps 2710 and 2950 no loop was found.

`loop_search_from_optimized_poses` (exists, off by default) starts them where the loops so far have put the robot. It changes
which loops are found and so the map. Written before its result was seen, at minute 33 of its run: it goes into the
parameter files for live sessions if, on this log,
1. no minute from 40 on takes more than 100 ms per scan and the mean of minutes 60 to 98 falls by at least half;
2. the finished trajectory's error (3D and across, `ate.py`) is not larger than without it;
and, on at least five other NCLT sessions of these stores' windows (short), the finished error is not more than 5% larger in any.
