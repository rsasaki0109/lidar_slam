# Loops added by hand (2026-12)

## Finding

Where the loop search finds nothing, a person can now join two passes of the same place. They pick two poses in the
map preview or list them in a CSV, and the scans are aligned around that guess. GLIM offers this in its viewer.

- **One loop repaired a 0.8 m error.** On bodleian-library-02 a single loop without the loop search brought the ATE
  from 0.790 to 0.218 m, across a height drift of 3.3 m at that place.
- **It would rather refuse than guess wrong.** In 25 fresh simulated drives 11 of 25 right pairs were accepted, all
  within 6 cm and 0.6 deg. The other 14 were refused, mostly because the views shared too little.
- **Look-alike places are the danger.** Of 24 pairs of *different* places, 4 were accepted, all in rows of identical
  aisles, and the map was then wrong by metres. Always look at the result.

How to use it: [golden-path-cli.md](../golden-path-cli.md#adding-a-missing-loop).

## Real recordings

Oxford Spires, ATE RMSE in metres. The pairs were picked by a script that acts like the preview's *Bring together*
button on the map without loops; it does not read the ground truth.

| Sequence | odometry | loop search | by hand only | by hand + `joint_registration` | search + by hand |
|---|---|---|---|---|---|
| keble-college-05 (3 loops) | 0.052 | 0.050 | **0.048** | - | - |
| bodleian-library-02 (1 loop) | 0.790 | 0.172 | 0.218 | 0.196 | **0.164** |

On bodleian-library-02 the script had picked a second pair as well. It was refused (`few_matches`): the two passes
were really about 7 m apart, not in the same spot. It was then left out, as a person would do.

keble-college-05 was used to fix the method, so it is not independent evidence.

## Simulation

`tools/low_overlap_loop_bench/hand_added.py`, seeds 410-414. The guess was off by up to 1.5 m in x and y, 0.375 m in
height and 8 deg. The ATE is the median in metres over the accepted drives:

| Family | right pairs accepted | loop search | + by hand | + by hand and joint | different places accepted |
|---|---|---|---|---|---|
| crossing | 3 of 5 | 0.115 | 0.050 | 0.032 | 0 of 5 |
| backside | 2 of 5 | 0.227 | 0.177 | 0.032 | 0 of 5 |
| retrace | 5 of 5 | 0.059 | 0.057 | 0.036 | 0 of 5 |
| aisles | 0 of 5 | - | - | - | 3 of 4 |
| aisles_long | 1 of 5 | 0.193 | 0.180 | 0.037 | 1 of 5 |

No accepted right pair made a drive worse. In the aisles the script joins the two sides of a rack, which share almost
no surface. A person could pick a better pair there, or enter the pose exactly with a search radius of 0.

## How it works

`core/include/graph_based_slam/hand_added_loop.hpp`, with the registration of `low_overlap_loop.hpp`.

- The submaps around both poses are aligned from many starts within the search radius: x, y, yaw and height.
- A pose counts if enough surfaces match, no more than 5 % are contradicted by a ray that passed through them
  (`low_overlap_min_explained`), and floor or ceiling fix the height.
- Of those the nearest to the guess is taken, not the one that matches most: the next one of equal aisles matches
  better than the right pose. If another one is about as near, the loop is refused.
- An accepted loop gets a fixed weight (2 cm, 0.2 deg), no robust kernel, and is never pruned.
- If any requested loop is refused, the run fails and says why, so no map silently lacks it.

## Limits

- Two real recordings of one sensor, one of them used in development.
- The walls must stand still between the passes: moved furniture or parked cars count as contradictions. For streets,
  lower `low_overlap_min_explained`.
- `edit` needs ROS, as disabling a loop does. The CSV works without it.

Plan, raw results and requests: `bench_report/data/hand_added_loops_2026-12-31/`.
