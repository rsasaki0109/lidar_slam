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

## Result

3D error in m, finished / live. "Now" is the preset with the overlap check.

| Drive | Now | A | B |
|---|---|---|---|
| 2012-01-22 | 6.139 / 6.249 | 2.187 / 2.260 | 1.081 / 1.857 |
| 2012-01-08 | 2.331 / 2.411 | 1.355 / 1.299 | 1.458 / 1.464 |
| 2012-02-02 | 1.942 / 1.940 | 1.092 / 1.410 | 1.019 / 1.393 |
| 2012-05-26 | 0.998 / 1.742 | 0.996 / 1.746 | 1.093 / 1.714 |
| 2012-03-31 (new) | 4.701 / 4.837 | 1.580 / 1.963 | 1.231 / 1.709 |
| 2012-08-20 (new) | 6.436 / 6.619 | 1.718 / 1.811 | 1.125 / 1.650 |

**A holds and goes into the preset.** The finished error is 53% smaller (geometric mean), the live one 50%; the largest increase
is 0.2% (live, 2012-05-26). No loop in the final graph is more than 1 m off the ground truth's distance. The eight MapsHD trials
give the same pose graph, byte for byte. The busiest minute is 71 to 96 ms per scan and the live correction at most
6.2 s behind, with two or three runs at a time on the machine.

**B fails and stays off.** Against A the finished error is 19% smaller (geometric mean), but 7.6% larger on 2012-01-08 (live
12.7%) and 9.7% larger on 2012-05-26. Three drives have a minute above 100 ms per scan (102.7, 104.0 and 114.6). None of its
loops is more than 1 m off, so wrong loops are not the reason; the reason was not found.

The cause was found on the four seen drives. The two new ones are the ones it was not chosen on.
All six are one robot on one campus.
