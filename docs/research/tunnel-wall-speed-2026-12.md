# A car's speed in a tunnel from the reflectivity of its walls (2026-12)

On UrbanNav-HK's Cross-Harbour Tunnel sequence (car, Velodyne HDL-32E) RKO-LIO stops at the
tunnel's entrance and reports a standing car for about 2 km. `wall_speed_correction`
([rko_lio #66](https://github.com/rsasaki0109/rko_lio/pull/66), default off) measures the
car's speed from the reflectivity of the walls and gets through: 2D ATE 733.7 → 11.7 m. It uses
the LiDAR only. No preset sets it.

## Why the registration stops

Between smooth walls the strongest pattern in a scan travels with the sensor: the lines its
beams draw on the walls, each beam's own bias, the fall of the intensity with range and
incidence. Correlating two scans of the harbour tunnel directly gives a best speed of zero at
nearly every place tried, for the intensity as for the walls' relief.

Things that did not get the car through:

- removing the vehicles around it, localizability weighting, the velocity blend, a looser stall guard;
- the GEODE vehicle settings: one build followed the car for 65 s and then ran away to over
  40 m/s, another build of the same settings stopped at the entrance;
- leaving the accelerometer out along the tunnel: the registration still ran away.

## The method

1. The mean intensity per beam direction over the last 4 s is the pattern that travels with the
   sensor. Less this mean, what is left belongs to the walls: joints, stains, signs.
2. Two scans 0.2 s apart are laid on the walls, shifted by a speed, and correlated. The speed
   with the highest correlation within ±1.6 m/s of the speed so far is the measurement.
3. Where the walls disagree with the registration by more than 0.7 m/s and correlate better at
   their own speed for 10 scans, their speed replaces the registration's along the direction of
   travel. It ends after 10 scans of agreement, below 2 m/s, or after 30 scans without a
   measurement.

Alone, started from the true speed at one moment and run over 105–300 s, a first version of the
measurement had an error of 0.17 m/s RMS and lost 0.9 % of 2.1 km.

## Results

2D ATE after a rigid alignment at 1 Hz. All settings of the method were chosen on the harbour
tunnel and left alone for the other sequences.

| Sequence | Base settings | Off | On | Scans corrected |
|---|---|---|---|---|
| UrbanNav-HK harbour tunnel, 55–330 s, 2.5 km (**tuned here**) | `rko_lio_urbannav_hk.yaml` | 733.7 m | **11.7 m** | 113–286 s, but for two gaps |
| GEODE Urban_Tunnel01, no stall guard | `rko_lio_alpha_v18.yaml` | 103.2 m | **26.1 m** | 13 |
| GEODE Urban_Tunnel01 | `rko_lio_alpha_v18.yaml` | 26.2 m | 26.1 m | 13 |
| GEODE Urban_Tunnel02 | `rko_lio_alpha_v18.yaml` | 45.4 m | 43.9 m | 67 |
| GEODE Urban_Tunnel03 | `rko_lio_alpha_v18.yaml` | see below | 68.2 m | 0 |
| UrbanNav-HK TST, city, first 250 s, 1.1 km | `rko_lio_urbannav_hk.yaml` | 0.38 m | 0.38 m | 0 |

The "off" run of Urban_Tunnel03 was killed for lack of memory at pose 3,140 of 3,315; it is
byte-identical to the "on" run up to there. With the option off, the harbour tunnel's output is
byte-identical to that of RKO-LIO without the change.

These are single runs of a small driver around RKO-LIO's offline pipeline, with points stored at
2.5 mm, not `offline_node` on the bags; GEODE's photometric settings were left out (they are off
in v18). Do not compare them with the tables of the
[GEODE evaluation](geode-hard-evaluation-2026-10.md).

What this shows: the method recovers from a stall in a tunnel it was not tuned on, with another
LiDAR (VLP-16), and changed nothing in the city. On GEODE it does no better than
`vehicle_stall_guard`. The harbour tunnel is the only sequence here that needs it, and also the
one it was tuned on.

## Using it

Add one line to the RKO-LIO settings of a car. The point cloud needs an `intensity` (float) or
`reflectivity` (uint16) field:

```yaml
wall_speed_correction: true
```

With `dump_results: true`, `online_node` and `offline_node` print how many scans were corrected when they stop.

## Limits

- Walls without any pattern in their reflectivity give no speed, and nothing is corrected.
- If the car stops in the tunnel, the correction ends below 2 m/s. When it drives off again and
  the registration stays at zero, nothing starts the correction again.
- Walls are looked for 2.5–12 m to the side and from 1.2 m below to 2.4 m above the LiDAR, which
  suits a LiDAR on a car's roof. Handheld and small robots are untested.
- It costs about 6 ms per scan in the city run (43.8 → 35.1 Hz on average on a 4-core cloud
  machine, both runs at once).
- 11.7 m over 2.5 km is no map-grade accuracy; loop closure or GNSS outside the tunnel is still
  needed.
