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
