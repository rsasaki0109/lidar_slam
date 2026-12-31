# Why searching loops from the corrected poses looked worse on two drives

`../loop_correction_limit_2026-12` tried two settings on six long NCLT drives: A (the preset now) and B (A and
`loop_search_from_optimized_poses`). B's finished error was 8% and 10% larger than A's on 2012-01-08 and 2012-05-26.
This looks for the reason. It was done after the results were known, without a rule set beforehand, so it decides nothing.

## What it is not

- **Wrong loops.** Against the ground truth no loop of A or B on these two drives is more than 0.63 m off
  (median 0.12 to 0.14 m). Taking out any single one makes B at most 0.04 m better (`loops.py`).
- **The optimization.** Solved again outside the pipeline, the graphs move by 1 to 2 mm (`regraph.py`).
- **The weights.** Without the robust kernel, or with the odometry or the loops weighted 10 to 100 times differently, five drives
  change little and B stays behind A on 2012-05-26. On 2012-01-08 an odometry edge weight 10 times lower takes 14% off, for both
  arms alike (`weights.py`).

## What it is

**The six drives share one error of about 1 m.** At the same place the error against the ground truth points the same way on
different days: over the 15 pairs of B's maps the correlation is 0.80 to 0.98 in x, 0.18 to 0.96 in y and 0.40 to 0.87 in z
(`shape.py`). More loops bring each map closer to that shared shape, not to the ground truth. A drive that lay closer to the
ground truth by chance then looks worse.

Maps of two days compared with each other instead (same place, rigid fit, median over the five other days, m; `between_days.py`):

| Drive | A with the others' A | B with the others' B |
|---|---|---|
| 2012-01-22 | 1.79 | 0.72 |
| 2012-01-08 | 1.13 | 0.75 |
| 2012-02-02 | 1.23 | 0.98 |
| 2012-05-26 | 1.21 | 0.57 |
| 2012-03-31 | 1.24 | 0.64 |
| 2012-08-20 | 1.44 | 0.64 |

Measured against the others' B for both arms, B is closer on all six as well (finished 0.57 to 0.98 against 0.62 to 1.82; live
trajectory 0.83 to 1.51 against 0.97 to 1.92, `between_days_live.py`). The ground truth is used here only to find the same place.

**A good part of the shared error is probably the ground truth's.** The RTK GPS of all 27 sessions, averaged per 10 m cell (one session alone
is about 2 m off), was compared with the ground truth at the same cells (`gps.py`). A slope of 1 means the shared error is the
ground truth's, 0 means it is the maps':

| | x | y | z |
|---|---|---|---|
| Slope for B | 0.48 (0.18 to 0.74) | 0.87 (0.40 to 1.24) | 0.78 (0.63 to 0.95) |

In brackets the 95% interval over 50 m blocks. So in x about half may be the maps' own. GPS errors that repeat at a place
(reflections) and a ground truth that itself used GPS are not accounted for.

## What follows

- Below about 1 m this ground truth does not rank two settings over a whole NCLT drive. Agreement between days does it better, but it
  does not see an error all days share.
- It does not change A: its gains were 0.9 to 4.7 m on five of the drives, and the sixth did not change.
- B stays off: it failed the rule it was given. It also had a minute of 102 to 115 ms per scan on three drives,
  with two or three runs at a time on the machine. Trying again takes a new rule and drives not used here.

The scripts read a bench directory with `gt/`, `gps/` and `full/c_<day>_<A|B>/` and are kept as a record.
