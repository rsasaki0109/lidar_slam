# Searching loops from the corrected poses, second try

Written before any run on the four drives below. Preset: `lidarslam_mid360_rko_graph_walking.yaml` (**A**), and the same with
`loop_search_from_optimized_poses: true` (**B**).

B failed its first rule (`../loop_correction_limit_2026-12`) on two of six drives, by the ground truth. Later analysis
(`../loop_common_error_2026-12`) found that this ground truth does not rank settings below about 1 m, and that B's maps of
different days agree better. That was seen after the fact on those six drives, so it is tested here on others.

## Change to the code first

With B every accepted loop had the whole graph optimized for the search, and then again for the live correction. The second is now
left out: the correction comes from the first. It must not change the loops or the finished trajectory: on 2012-01-08 the pose
graph has to be the same, byte for byte, as before.

## Drives

2012-01-15, 2012-05-11, 2012-09-28 and 2012-11-04: full-length, spread over the year, not run as long drives before.

## Rule: B goes into the preset if all of this holds on the four drives

1. **Between days, finished.** For a drive: the rms distance between its trajectory and another day's at the same place (ground truths
   within 3 m), after a rigid fit; the median over the other nine days (the three others here and the six earlier ones), each arm with its
   own arm's maps (`score.py`, as `between_days.py` of the analysis: the gap between the two paths is taken out). B is at least 10% smaller in the geometric mean and on no drive more than 5% larger.
2. **Between days, live.** The live trajectory against the finished ones of the same arm: on no drive more than 5% larger.
3. **Ground truth as a guard.** Neither the finished nor the live 3D error is more than 0.3 m larger on any drive, and no loop in the final graph
   is more than 3 m off the ground truth's distance.
4. **Speed.** No minute above 100 ms per scan (the scan period) and the live correction at most 30 s behind, with both arms running at once
   on the 4-core machine.

MapsHD was measured in the first try and the code change cannot touch it: B's finished error is at most 0.6% larger on the eight trials
(limit there 2%).

Limits stay as written, and both arms are reported whatever comes out.

## Result

**B passes all four and goes into the preset.**

The code change first, on 2012-01-08: `pose_graph.g2o`, `loop_edges.csv` and `trajectory_optimized.tum` are the same byte for byte
as before, in both arms. B's worst minute falls from 102.7 to 66.8 ms per scan and the live correction from 11.0 to 3.1 s behind.

| drive | between days, finished A → B (m) | live A → B (m) | 3D error to ground truth, finished A → B (m) | live A → B (m) | loops A → B | worst minute A → B (ms/scan) | behind A → B (s) |
|---|---|---|---|---|---|---|---|
| 2012-01-15 | 1.75 → 0.94 (-46%) | 1.64 → 1.10 (-33%) | 1.33 → 1.28 | 1.74 → 1.57 | 116 → 127 | 89.6 → 85.1 | 7.9 → 7.6 |
| 2012-05-11 | 2.05 → 0.64 (-69%) | 2.16 → 1.60 (-26%) | 1.96 → 1.22 | 2.04 → 1.69 | 55 → 74 | 54.0 → 66.0 | 2.1 → 4.6 |
| 2012-09-28 | 1.64 → 0.77 (-53%) | 1.78 → 1.49 (-16%) | 1.68 → 0.97 | 1.81 → 1.61 | 48 → 74 | 119.5 → 66.8 | 21.7 → 2.2 |
| 2012-11-04 | 2.99 → 1.24 (-59%) | 3.22 → 1.72 (-47%) | 3.14 → 1.29 | 3.24 → 2.08 | 45 → 49 | 50.4 → 56.2 | 3.4 → 1.8 |

1. Finished, between days: -57.4% (geometric mean), better on all four. Limit: 10% smaller, none more than 5% larger.
2. Live, between days: 16 to 47% smaller. Limit: none more than 5% larger.
3. The error to the ground truth is smaller on all four, finished and live. The worst loop is 0.61 m off. Limits: 0.3 m, 3 m.
4. B's worst minute is 85.1 ms per scan and its correction at most 7.6 s behind. Limits: 100 ms, 30 s. **A, the preset until now, is over
   the 100 ms** in one minute of 2012-09-28 (119.5 ms, 131 ms of CPU time); the same minute takes 66.8 ms with B. The rule was written to
   judge B, so A's minute does not count against it. Each drive was run once, so these times carry some noise.

All of this is one robot, one campus and one LiDAR (NCLT, Velodyne HDL-32E). "Between days" compares each arm's maps with its own, so an
error that all days share does not show there; the ground truth guards against one larger than about 1 m.
