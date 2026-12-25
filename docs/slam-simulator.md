# Interactive SLAM Simulators

Two simulators run entirely in the page; nothing is downloaded but the page itself.

- **[3D LiDAR SLAM simulator](sim3d/index.html)** ([日本語](sim3d/index.html?lang=ja)): a
  vehicle with a 3D LiDAR drives a town block with a ramp, a long tunnel or a forest trail.
- **[2D LiDAR SLAM simulator](sim/index.html)** ([日本語](sim/index.html?lang=ja)): a robot
  with a 2D LiDAR in a floor plan you can draw.

A third runs lidar_slam itself:
**[RobotNativeEngine's LiDAR SLAM simulator](https://rsasaki0109.github.io/RobotNativeEngine/lidar_sim/)**
([日本語](https://rsasaki0109.github.io/RobotNativeEngine/lidar_sim/?lang=ja)). RobotNativeEngine's
Livox MID-360 model and a 200 Hz IMU, carried by a person, a wheeled robot, a quadruped or a cart
through an office, a warehouse or a campus, feed this repository's RKO-LIO odometry and
graph_based_slam backend compiled to WebAssembly, against exact ground truth. Its warehouse is
where the rotation-aware loop drift gate came from ([browser demo](browser-demo.md)).

## 3D simulator

A vehicle drives a loop with a simulated multi-beam LiDAR (16- or 32-ring spinning, or a
non-repetitive pattern like a Livox MID-360), wheel odometry that drifts, and an IMU whose
gravity reading fixes roll and pitch. Each sweep takes 0.1 s while the vehicle moves, so the
points come with motion distortion. The SLAM side is a small version of what `lidar_slam`
runs on real data:

| Stage | In the simulator | In lidar_slam |
| --- | --- | --- |
| Deskew | each point moved to the sweep's end with the odometry's motion | RKO-LIO, with the IMU |
| Frontend | point-to-plane ICP, 6-DoF, against the last 10 keyframes (0.4 m voxels with normals); roll and pitch from gravity | RKO-LIO (LiDAR-inertial odometry) |
| Degeneracy | the update may not move along a translation the scan does not constrain | [degeneracy guide](degeneracy-guide.md) |
| Keyframes | every 2.5 m or 15° | submaps every 1.5 m (`graph_based_slam`) |
| Loop search | old keyframes within a radius, coarse-to-fine ICP over headings up to ±25°, gated by fit, RMSE, degeneracy and plausibility | distance search + ScanContext, registration, verification |
| Back end | 4-DoF (x, y, z, yaw) pose graph, Gauss-Newton | g2o pose graph |

What to try:

- **Long tunnel**: inside, the walls, roof and road say nothing about how far along the
  tunnel the vehicle is (the yellow arrow). Turn off *Degeneracy-aware update* and the estimate
  stays behind while the vehicle drives on; the map folds onto itself.
- **Deskew with odometry** off at a higher speed: walls come out bent and doubled, and the
  estimate drifts.
- **IMU gravity** off: roll and pitch drift, and with them height.
- **Scan matching** off: the map from odometry alone smears; loop closure then has to pull it
  back when the vehicle returns.
- Switch the **LiDAR** between the 16-ring, 32-ring and non-repetitive patterns, and change its
  range.

The page takes `?scene=campus|tunnel|forest`, `?sensor=spin16|spin32|rosette`, `?seed=<n>`
and `?lang=ja`. Its code is `docs/sim3d/sim3d_core.js` (no dependencies; it also runs in
Node.js; the page draws it with three.js). `node web/sim3d_check.js` drives the scenes headless
and checks that SLAM keeps the error far below the odometry's, that no loop edge it accepts
disagrees with the ground truth, and that the tunnel still fails without the
degeneracy-aware update.

## 2D simulator

A robot drives through a floor plan with a simulated 2D LiDAR and noisy wheel odometry. The
page runs a small 2D version of the pipeline `lidar_slam` runs in 3D, so each part can be
switched off and its effect seen at once:

| Stage | In the simulator | In lidar_slam |
| --- | --- | --- |
| Frontend | point-to-line ICP of each scan against the last 12 keyframes, predicted by odometry | RKO-LIO (LiDAR-inertial odometry) |
| Keyframes | every 1 m or 20° | submaps every 1.5 m (`graph_based_slam`) |
| Loop search | old keyframes within a radius of the estimate, coarse-to-fine ICP over a range of headings, rejected when the scan is degenerate or the correction implausible | distance search + ScanContext, registration, verification |
| Back end | 2D pose graph, Gauss-Newton with preconditioned conjugate gradient | g2o pose graph |

What to try:

- **Turn scan matching off** to see raw odometry, then watch loop closure alone pull the
  trajectory back when the robot returns to a place it has seen.
- **Long corridor**: in the middle of a featureless corridor the scan only sees two parallel
  walls, so it cannot fix the position along them (the yellow arrow, and the *Scan geometry*
  bar). The estimate leans on odometry there, and loop candidates are rejected. This is the
  degeneracy described in the [degeneracy guide](degeneracy-guide.md).
- **Heading bias** and **Wheel slip** show how yaw error bends the whole map; *Map points
  from: Odometry poses* draws the map you would get without SLAM.
- **Draw walls** while the robot drives, or **add waypoints** to plan a route of your own.
  Arrow keys / WASD drive by hand.

The 2D page takes `?world=office|eight|corridor|pillars`, `?seed=<n>` and `?lang=ja`.

The simulator's code is `docs/sim/sim_core.js` (no dependencies; it also runs in Node.js).
`node web/sim_check.js` drives every world headless and checks that scan matching with loop
closure keeps the error far below the odometry's, and that every loop edge it accepts agrees
with the ground truth.
