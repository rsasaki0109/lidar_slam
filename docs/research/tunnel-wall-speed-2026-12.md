# A car's speed in a tunnel from the reflectivity of its walls (2026-12)

On UrbanNav-HK's Cross-Harbour Tunnel sequence (car, Velodyne HDL-32E) RKO-LIO stops at the
tunnel's entrance and reports a standing car for about 2 km. `wall_speed_correction`
([rko_lio #66](https://github.com/rsasaki0109/rko_lio/pull/66) and
[#67](https://github.com/rsasaki0109/rko_lio/pull/67), default off) measures the
car's speed from the reflectivity of the walls and gets through: 2D ATE 733.7 → 8.6 m. It also
follows a stop inside the tunnel, tested on a semi-synthetic scene only. No preset sets it.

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

1. The mean intensity per beam direction over the last 40 scans, at least 0.15 m of travel apart,
   is the pattern that travels with the sensor. At a standstill it stays as it is. Less this mean, what is left belongs to the walls: joints, stains, signs.
2. Two scans 0.2 s apart are laid on the walls, shifted by a speed, and correlated, each side
   of the road counting the same. The accelerometer, less a slowly learned bias, predicts the
   speed; the best correlation within ±1.6 m/s of it is the measurement, which corrects it.
3. Where the walls are faster than the registration by more than 1 m/s, above 2 m/s, and
   correlate clearly better at their own speed, summed up over the scans, their speed replaces the
   registration's along the direction of travel. Walls slower than the registration start
   nothing: traffic alongside makes the car seem slower, never faster.
4. It ends after 30 scans of agreement above 2 m/s, after 10 scans of a registration faster than
   the walls, or after 30 scans without a measurement.

Alone, started from the true speed at one moment and run over 105–300 s, a first version of the
measurement had an error of 0.17 m/s RMS and lost 0.9 % of 2.1 km.

## Results

2D ATE after a rigid alignment at 1 Hz. All settings of the method were chosen on the harbour
tunnel and left alone for the other sequences. **The GEODE rows are of the version of #66**, before
the stop was handled: the dataset's download limit kept them from being measured again.

| Sequence | Base settings | Off | On | Scans corrected |
|---|---|---|---|---|
| UrbanNav-HK harbour tunnel, 55–330 s, 2.5 km (**tuned here**) | `rko_lio_urbannav_hk.yaml` | 733.7 m | **8.6 m** (#66: 11.7 m) | 1,934 (113–306 s) |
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

The harbour tunnel's error moved between 5.9 and 8.6 m with small changes of the parameters: read
it as "under about 10 m".

### A stop in the tunnel

No recording here has a stop inside a tunnel, so one was made: real scans of the harbour tunnel up
to the stop, then scans built from the same walls' measured reflectivity and relief and the
sensor's own pattern, with a matching IMU. The car stands for 10 s and drives off again.

| | True | #66 | #67 |
|---|---|---|---|
| Distance in the 19 s after driving off | 168.9 m | 0.0 m | **168.7 m** |

The measurement alone, with a registration held at zero, had an error of 0.07–0.11 m/s RMS on five
such scenes: this one, braking at 4 m/s², a 60 s stop with a start at 3 m/s², a lorry passing during
the stop, and another place in the tunnel. With a registration that is always right it corrected
nothing over the whole recording, the traffic jam before the tunnel included.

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
- A stop in the tunnel is tested on the semi-synthetic scenes above only.
- If the registration fails for the first time while the car goes slower than 2 m/s, the
  correction starts only once it is faster.
- Oncoming traffic with no wall between the lanes could make the car seem faster. Untested.
- Vehicles that hide the walls on both sides for more than 3 s end the correction.
- Walls are looked for 2.5–12 m to the side and from 1.2 m below to 2.4 m above the LiDAR, which
  suits a LiDAR on a car's roof. Handheld and small robots are untested.
- The version of #66 cost about 6 ms per scan in the city run (43.8 → 35.1 Hz on average on a 4-core cloud
  machine, both runs at once); #67 was not timed.
- 8.6 m over 2.5 km is no map-grade accuracy; loop closure or GNSS outside the tunnel is still
  needed.
