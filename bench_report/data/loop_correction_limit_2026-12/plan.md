# Right loops refused far from the map's origin

Written before any run with the setting on. Preset: `lidarslam_mid360_rko_graph_walking.yaml` with the overlap check
(`../loop_overlap_2026-12`).

## What happened

NCLT 2012-01-22 ends 17 to 21 m off, with no wrong loop. By the ground truth it does come back: at minutes 70 to 72 it passes
0.6 m from an earlier path for 100 submaps, 98 were registered, none was accepted. The odometry is 2 to 6 m off there. Nothing
corrects it, so from minute 80 the same places are 15 to 38 m apart in the odometry and out of the search's reach.

`loop_max_translation_delta` (15 m) measures the correction at the map's origin. 650 m from it a rotation of 1.5 deg counts
as 17 m. In the four long drives 211 registrations had a good fitness (below 1.0) and were refused: 56, 60, 80 and 15.
All 211 are above 15 m at the origin, with rotations of about 2 deg; no accepted one is above. `loop_translation_delta_at_query: true`
measures at the robot instead. It exists since the UrbanNav preset and is off here.

Not every miss is this one: where the odometry is more than 5 m or so off, the registration itself fails (fitness 5 to 100).

## Rule

- **Arm A**: `loop_translation_delta_at_query: true`.
- **Arm B**: A and `loop_search_from_optimized_poses: true`, which failed alone (`../long_session_2026-12`): 2012-01-08 got worse
  without any wrong loop in it. It may have been this limit.

Drives: the four seen ones, and 2012-03-31 and 2012-08-20, not run as long drives before. Finished and live 3D error.

1. A goes into the preset if on each of the six drives neither error is more than 5% larger, the geometric mean of the
   finished errors is at least 10% smaller over the six, no loop in the final graph is more than 3 m off the
   ground truth's distance, and on the MapsHD trials the finished error is at most 2% larger on each.
2. B goes in on top if the same holds for B against A (all of it, each drive included), and its speed holds the limits of the
   long sessions (no minute above 100 ms per scan, live correction at most 30 s behind).

Limits stay as written, and both arms are reported whatever comes out.
