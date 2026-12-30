# A car's speed in a tunnel from the reflectivity of its walls (2026-12)

On UrbanNav-HK's Cross-Harbour Tunnel sequence (car, Velodyne HDL-32E) RKO-LIO stops at the
tunnel's entrance and reports a standing car for about 2 km. `wall_speed_correction`
([rko_lio #66](https://github.com/rsasaki0109/rko_lio/pull/66),
[#67](https://github.com/rsasaki0109/rko_lio/pull/67) and
[#68](https://github.com/rsasaki0109/rko_lio/pull/68), default off) measures the
car's speed from the reflectivity of the walls and gets through: 2D ATE 733.7 → 8.6 m. On three
city-tunnel runs of another car with another LiDAR it takes the error from 49.6, 5.7 and 3.3 m to
3.9, 0.6 and 1.3 m, the first in stop-and-go traffic. No preset sets it.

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
3. Where the walls are faster than the registration by more than 1 m/s, or 40 % of their speed if that
   is less, above 0.5 m/s, and
   correlate clearly better at their own speed, summed up over the scans, their speed replaces the
   registration's along the direction of travel. Walls slower than the registration start
   nothing: traffic alongside makes the car seem slower, never faster.
4. It ends after 30 scans of agreement above 2 m/s, after 10 scans of a registration faster than
   the walls, or after 30 scans without a measurement.
5. Where the IMU is quiet for a second (gyroscope below 1 mrad/s, accelerometer below 0.06 m/s²,
   standard deviations), the car stands: the speed is zero, and what the accelerometer shows is its bias.
   For about 13 s after that, walls that slow the car count less than the accelerometer, because what is left of the
   sensor's own pattern draws the speed to zero. A running engine or a noisier IMU hides the
   standstill (UrbanNav-HK's car stands at 23 mrad/s or more); then this step does nothing.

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

### Another car: Odyssey's city tunnels

[Odyssey](https://odyssey.uni-goettingen.de) (Kurda et al., [arXiv 2512.14428](https://arxiv.org/abs/2512.14428),
CC BY 4.0) has an Ouster OS1-128 on a car's roof and a ring-laser INS as the reference. In Tunnel1 the car
stands and starts again about ten times in a jam.

| Sequence | Off | #67 | #68 | #68 with the height settings below |
|---|---|---|---|---|
| Tunnel1, 408 m in 459 s, stop-and-go (**#68 tuned here**) | 49.6 m | 42.8 m | **3.9 m** | 3.6 m |
| Tunnel2, 392 m | 5.7 m | 0.6 m | **0.6 m** | not run |
| Tunnel3, 386 m, two long stops (**#68 checked here while tuning**) | 3.3 m | 1.3 m | **1.3 m** | not run |

2D ATE after a rigid alignment, single runs. The #67 column is a test on tunnels it had never seen. The
#68 column is not: its changes were made to repair Tunnel1. With the voxel size at 0.46–0.54 m instead of
0.5 m, #68 gives 3.3–4.1 m on Tunnel1 (2 runs) and 0.66–0.76 m on Tunnel3 (4 runs; #67 0.57–0.86 m).
The harbour tunnel, the stop below and the 250 s in the city give the same errors as with #67.

What failed in Tunnel1 with #67: the car mostly goes at 1–2.5 m/s, below the 2 m/s a correction needed; and
once the speed crept at a false 0.5 m/s beside a standing car, the walls went into the mean and the
measurement was lost.

The height error at the end was 2 m on Tunnel2, 4.7 m on Tunnel3 and 8 m on Tunnel1 (7 m without the correction). The height settings
changed that by less than 0.3 m with #67.

Run with every second column of the scans, points stored at 2.5 mm, the IMU taken as aligned with the LiDAR and at the
same place, and the settings of `rko_lio_urbannav_hk.yaml` with `lidar_elevation_offset_deg` at 0. Do not
compare with the paper's table.

### A drive it was not tuned on: Odyssey HighwayTunnel1

19.4 km in 937 s at up to 30 m/s, with a tunnel of about 550 m (at 509–551 s). Chosen before looking at the data, and run once
with everything as in #68.

- The registration does not stall here, and nothing was corrected in 9,371 scans: the output is
  byte-identical with the option off, on, and with #67 (2D ATE 58.5 m, 0.3 % of the distance, no loop closure).
- With the height settings below, the 2D ATE is 60.6 m and the height error at the end +19.7 instead of +7.3 m: do not
  set them where they are not needed.
- To test the measurement, the recorded registration was replaced by a standing car from one moment on. The measurement ran
  alone, with the attitude, the direction of travel and the accelerometer of the good run:

| Registration held at zero | Correcting after | Speed error, RMS | Distance, true | Distance while correcting |
|---|---|---|---|---|
| in the tunnel, 510–551 s | 0.6 s | 0.03 m/s | 536 m | 529 m |
| in the tunnel, 525–551 s | 0.5 s | 0.04 m/s | 333 m | 327 m |
| under cover for most of it, 396–434 s | 1.6 s | 0.42 m/s | 785 m | 753 m |
| open motorway, 640–690 s | 0.6 s | 0.12 m/s | 1,351 m | 1,334 m |

Most of the missing distance is the time before the correction starts. In the third row the speed was up to
1.5 m/s too high, and more than 0.5 m/s off for 6 s. This is a made-up stall: a real one also disturbs the attitude and the map.

### A stop in the harbour tunnel

The harbour recording has no stop inside the tunnel, so one was made: real scans of the harbour tunnel up
to the stop, then scans built from the same walls' measured reflectivity and relief and the
sensor's own pattern, with a matching IMU. The car stands for 10 s and drives off again.

| | True | #66 | #67 |
|---|---|---|---|
| Distance in the 19 s after driving off | 168.9 m | 0.0 m | **168.7 m** |

The measurement alone, with a registration held at zero, had an error of 0.07–0.11 m/s RMS on five
such scenes: this one, braking at 4 m/s², a 60 s stop with a start at 3 m/s², a lorry passing during
the stop, and another place in the tunnel. With a registration that is always right it corrected
nothing over the whole recording, the traffic jam before the tunnel included.

### The height, and three settings that hold it

The errors above are horizontal. The height of the harbour run was wrong: at the end it was
**159 m too low**. The accelerometer, less the car's own acceleration, gives the road's slope to about
0.5° there, but the estimated pitch was up to 5° nose-down. Two causes:

- In the tunnel the registration keeps turning the pitch. `gravity_window_alignment` levels the
  *mean* of the last 20 s, so a steady pull leaves the present attitude tilted.
- The gyro bias is the mean of the first 0.1 s, here taken from a moving car: 12 mrad/s about the
  vertical, where the mean rate over the next 180 s of driving is −1.7 mrad/s.

`max_tilt_correction_deg` lets the gyro hold roll and pitch, and `gyro_bias_start_sec` learns the
bias again from the first 20 s. Both exist already; no code changed.

| `max_tilt_correction_deg` (with the bias learned again) | Height error at the end | Worst | 2D ATE |
|---|---|---|---|
| 0 (no limit), bias not learned again | −159.3 m | −159.3 m | 8.6 m |
| 0 (no limit) | −157.1 m | −157.1 m | 8.4 m |
| 0.05 | −93.8 m | −93.8 m | 7.8 m |
| 0.02 | −28.4 m | −29.7 m | 8.1 m |
| 0.015 | −15.7 m | −17.6 m | 8.4 m |
| **0.01** | **+0.3 m** | **−4.5 m** | 7.5 m |
| 0.005 | +25.6 m | +25.6 m | 6.8 m |

0.01 was chosen on this run. The height error passes through zero there, so expect tens of metres
over such a tunnel elsewhere, not 0.3 m. The limit needs the bias: with 0.02 and the first 0.1 s's
bias, the run lost the tunnel again (2D ATE 721 m). Without `wall_speed_correction` the car still
stops at the entrance (740 m).

With 0.01, the first 250 s of UrbanNav-HK TST stay as they were (2D ATE 0.38 → 0.35 m, height at the
end −12.8 → −13.3 m), and the stop above is still followed (167.8 m of 168.9 m after driving off; both with #67).
What is left in the city is not explained by this. `rko_lio_urbannav_hk.yaml` does not have these
settings; the [next section](#why-the-height-is-off-braking-looks-like-a-slope) finds what was left.

What this shows: the method recovers from stalls in tunnels it was not tuned on, with two other
LiDARs (VLP-16, OS1-128), and changed nothing in the city. On GEODE it does no better than
`vehicle_stall_guard`. Stop-and-go traffic works on the one recording it was repaired on.

## Why the height is off: braking looks like a slope

`gravity_window_alignment` takes the mean of the last 20 s of the accelerometer as up. Four things put the
pitch, and with it the path, off:

1. **The car's own acceleration.** Braking from 11 m/s to a stop leaves 0.55 m/s² in the mean, which is 3° of
   tilt. The pitch was 2.6–3.7° wrong just after the stops of Tunnel1 to Tunnel3.
2. **A lag of about 10 s.** While driving, the registration keeps pulling the pitch a little; a mean over the last
   20 s shows the tilt of 10 s ago. This is why a wrong `lidar_elevation_offset_deg` tilts the path.
3. **The gyro's bias**, taken from the first 0.1 s only. In the harbour tunnel it is several mrad/s off.
4. **The mounting.** In both UrbanNav-HK runs the path runs 0.3–0.5° below the pitch of the estimate, whatever the
   settings: the IMU and the LiDAR are not quite parallel, as the dataset's extrinsic says they are.

The accelerometer itself is fine: with the true speed taken off, its pitch agrees with the SPAN's within
0.1–0.3° on average, standing and at every speed.

`gravity_alignment_subtract_motion: true` (off by default) treats the first three: it takes the change of the
registered velocity off the samples, lets the older samples follow the gyro where the registration departs from it, and
learns the gyro's roll and pitch bias from what registration and levelling together undo (time constant 20 s,
`gravity_alignment_gyro_bias_time_constant_sec`). The fourth is the extrinsic: `rko_lio_urbannav_hk.yaml` now
turns the IMU by −0.32° about its x axis (pitch), found
[without the ground truth](#the-imus-pitch-without-a-ground-truth).

| Recording | Largest height error, off | on | 2D ATE RMSE, off → on |
|---|---|---|---|
| UrbanNav-HK TST, whole drive, 13 min, 3.5 km | 13.3 m | **6.1 m** | 2.99 → 1.99 m |
| UrbanNav-HK harbour tunnel (with `wall_speed_correction`) | 159 m | **7.9 m** (−0.8 m at the end) | 8.6 → 7.9 m |
| Odyssey Tunnel1 (same) | 8.2 m | **2.0 m** | 4.6 → 4.3 m, mean of six voxel sizes |
| Odyssey Tunnel2 (same) | 4.1 m | **1.0 m** | 0.56 → 0.45 m |
| Odyssey Tunnel3 (same) | 5.3 m | **1.8 m** | 1.25 → 1.42 m |

UrbanNav-HK "on" includes the extrinsic; Odyssey was run without any change of it. The 3D ATE of TST falls from 4.6 to 2.2 m.

- Treating only the first cause, as this option did at first, made TST worse (53.4 m): errors that had cancelled
  no longer did.
- Keep `lidar_elevation_offset_deg` at 0.7: with 0 the car stops at the harbour tunnel's entrance again.
- The height settings below reach 4.5 m in the harbour tunnel, on which they were tuned. They are not needed with this option.
- The 2D error of Tunnel1 moves with any small change: 3.9–5.7 m off and 3.5–5.2 m on with voxels of 0.35 to 0.6 m
  (3.9 and 5.2 m at the usual 0.5 m; four of the six sizes are better on). The height error is the same with all of them.
- Tunnel1 starts while the car accelerates, so its first attitude is about 2° off. That is not fixed.
- HighwayTunnel1 was not run with it.

### What it does to the horizontal error

Tunnel3 and CountryRoad2 (see [below](#the-imus-pitch-without-a-ground-truth)) had a larger 2D error with the option. To tell chance from effect, both
were run in pairs, off and on, with slightly different voxel sizes and ranges:

| Recording | Pairs | 2D ATE off, mean (range) | on, mean (range) | Better on |
|---|---|---|---|---|
| Odyssey Tunnel3 | 8 | 0.93 m (0.66–1.25) | 0.85 m (0.34–1.42) | 5 of 8 |
| Odyssey CountryRoad2, 8.8 km | 5 | 13.7 m (12.1–15.4) | 15.8 m (14.4–18.0) | 0 of 5 |

- **Tunnel3 is chance.** Its error is the distance along the tunnel, and it moves as much with the voxel size.
- **CountryRoad2 is repeatable, but not general.** Over stretches of 1 km the mean 2D error there is 0.40 m off and 0.43 m on; on UrbanNav-HK
  TST it is 0.62 m off and 0.52 m on (one pair). In 3D the option is better on every 1 km stretch of both.
- **The 2D error of CountryRoad2 is heading drift**, up to about 1.4° in 11 min with and without the option. With the reference's heading, 0.5 m of
  the 12–18 m are left. The option changes the heading by up to 0.4°, to either side along the road; why it adds up here was not found.
- The tilt is where the option acts: off, pitch and roll are up to 5° wrong on CountryRoad2; on, both scatter by 0.2° (standard
  deviation) around a constant, which for the pitch is −0.4° and mostly that of the reference frame.

### The IMU's pitch without a ground truth

With the option on, an IMU that is not parallel to the LiDAR makes the path climb or sink in proportion to the
distance: 18 m per km and degree on TST. Where the car comes back to a place, the two heights must agree.
`scripts/calibrate_lidar_elevation.py` does for this angle what it does for the beams' elevation: it runs the odometry at two
angles and solves for the one with no climb between the visits.

```bash
python3 scripts/calibrate_lidar_elevation.py BAG --what imu-pitch --forward y \
  --params ros/lidarslam/param/rko_lio_urbannav_hk.yaml --out /tmp/pitch
```

`--forward` is the axis of the base frame that points ahead (`x` by default). It prints the angle to add and the whole
`extrinsic_imu2base_quat_xyzw_xyz` to paste.

| IMU pitch | TST: climb between visits | TST: 3D ATE, largest height error | Harbour tunnel: largest height error, at the end |
|---|---|---|---|
| 0 | −5.9 m/km | 6.1 m, 26.6 m | 17.6 m, −15.0 m |
| −0.5° (fitted to the ground truth of TST's first 250 s) | +2.9 m/km | 3.4 m, 6.1 m | 6.8 m, 6.8 m |
| **−0.32°** (no climb; now in the settings) | −0.1 m/km | **2.2 m**, 6.1 m | 7.9 m, **−0.8 m** |

- The quarters of the revisits give −0.30 to −0.36°. The harbour tunnel was not used for the estimate.
- The tool itself, run on a bag of the drive with a random half of the points, gives −0.37° (quarters −0.35 to −0.40°) in 4 min on
  4 cores, and a 3D ATE of 1.8 m there. The spread of the quarters does not
  show the whole error: see the other car below.
- It needs a drive that returns to its places on the same level.
- Calibrate `lidar_elevation_offset_deg` with the option off: with it on, that offset hardly makes the path
  climb (1.8 m per km and degree), and the tool refuses.
- **What did not work**: the pitch from turns alone, which would need no return. An IMU that is not parallel sees
  a turn about another axis than the registration does. Over TST's 1,270° of turning the answer has a standard error of
  about 0.2°, and moved from −0.2 to +0.1° with the length of the blocks (1 to 10 s).

**On another car**: Odyssey CountryRoad2, 8.8 km through open fields in 11 min, half of it back along the same road; the settings
of the Odyssey tunnels above, and `gravity_alignment_subtract_motion`. One drive.

| | 2D ATE | Largest height error | Height error at the end |
|---|---|---|---|
| option off | 12.1 m | 55.9 m | +24.5 m |
| option on, IMU taken as parallel (0°) | 14.4 m | 14.4 m | −14.4 m |
| option on, IMU pitch from the revisits (−0.07°) | 16.0 m | **3.0 m** | −2.5 m |

- The true angle is +0.04°, so the tool is 0.1° off here, while its quarters span −0.08 to −0.01° only. The angle it finds is the
  one that keeps the height, which also makes up for what else tilts the path (here about 0.1°).
- The true angle does not come straight from the dataset's reference: its LiDAR poses are in a frame pitched by 0.34° from the scans.
  This was measured without IMU or odometry, by laying 75 pairs of scans from opposite passes on each other with
  the reference poses (0.340 ± 0.001°, the same in each quarter of the drive). The IMU is pitched by 0.31° from the same reference frame, by
  the accelerometer in a stop and by the gyro over the drive: IMU and scans are parallel, as the dataset says. Comparing the IMU with the
  reference alone gives a wrong 0.3°, which would cost 5 m per km.

## Using it

Add one line to the RKO-LIO settings of a car. The point cloud needs an `intensity` (float) or
`reflectivity` (uint16) field:

```yaml
wall_speed_correction: true
```

For the height in a long tunnel, with an IMU whose gyro is good for some minutes (here an Xsens
MTi-10), add:

```yaml
max_tilt_correction_deg: 0.01
gyro_bias_start_sec: 20.0
gyro_bias_time_constant_sec: 5.0
```

Or, instead of these three, `gravity_alignment_subtract_motion: true` (above). It needs the pitch between IMU and
LiDAR to a few tenths of a degree, 0.5° is 9 m of height per km:
[find it](#the-imus-pitch-without-a-ground-truth) with a drive that returns.

With the three settings, the first 20 s should be driven, or stood, where the registration sees well: not in the tunnel.

With `dump_results: true`, `online_node` and `offline_node` print how many scans were corrected when they stop.

## Limits

- Walls without any pattern in their reflectivity give no speed, and nothing is corrected.
- Stop-and-go traffic is tested on one recording, with an IMU good enough to show a standstill. With an
  IMU that does not, expect it to fail as #67 did on Tunnel1.
- The correction needs a direction of travel, which it takes from the registration above 2 m/s.
- Oncoming traffic with no wall between the lanes could make the car seem faster. Untested.
- Vehicles that hide the walls on both sides for more than 3 s end the correction.
- Walls are looked for 2.5–12 m to the side and from 1.2 m below to 2.4 m above the LiDAR, which
  suits a LiDAR on a car's roof. Handheld and small robots are untested.
- The version of #66 cost about 6 ms per scan in the city run (43.8 → 35.1 Hz on average on a 4-core cloud
  machine, both runs at once); #67 and #68 were not timed.
- The height settings are tested with one car and one IMU. A consumer IMU may need a larger limit.
- 8.6 m over 2.5 km is no map-grade accuracy; loop closure or GNSS outside the tunnel is still
  needed.
