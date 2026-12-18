// Checks the 3D SLAM simulator (docs/sim3d/sim3d_core.js) headless: on each scene, deskewed
// scan matching with loop closure keeps the keyframe error far below the odometry's, every
// accepted loop edge agrees with the ground truth (no false loop closures), loop closure alone
// still pulls the error down, and in the tunnel the estimate is lost without the
// degeneracy-aware update (the effect the page demonstrates).
//
//   node web/sim3d_check.js
'use strict';
const Sim = require('../docs/sim3d/sim3d_core.js');

// [scene, steps, params, largest SLAM RMSE (m), fewest loops, check]
const CASES = [
  ['campus', 1000, {}, 0.4, 15],
  ['tunnel', 1300, {}, 1.2, 3],
  ['forest', 1000, {}, 0.4, 15],
  ['campus', 400, { sensor: 'rosette', maxRange: 50 }, 1.5, 0],
  ['forest', 1000, { icp: false }, 6, 10],
  ['tunnel', 400, { degeneracyAware: false }, Infinity, 0, (sim, e) => (e.slam > 5 ? null :
    `SLAM RMSE ${e.slam.toFixed(2)} m: the tunnel no longer shows the degenerate failure`)],
];

let failed = 0;
for (const [scene, steps, params, maxErr, minLoops, extra] of CASES) {
  const sim = new Sim.Simulator(params);
  sim.loadScene(scene);
  const t0 = Date.now();
  for (let i = 0; i < steps; ++i) sim.step(null);
  const e = sim.errors();
  let worstLoop = 0;
  for (const edge of sim.edges) {
    if (!edge.loop) continue;
    const truth = Sim.relative4(sim.kfs[edge.i].gt, sim.kfs[edge.j].gt);
    worstLoop = Math.max(worstLoop, Math.hypot(edge.z[0] - truth[0], edge.z[1] - truth[1], edge.z[2] - truth[2]));
  }
  const problems = [];
  if (e.slam > maxErr) problems.push(`SLAM RMSE ${e.slam.toFixed(3)} m > ${maxErr} m`);
  if (!extra && e.slam > 0.5 * e.odom) problems.push(`SLAM RMSE ${e.slam.toFixed(3)} m not under half the odometry's`);
  if (sim.loops.length < minLoops) problems.push(`${sim.loops.length} loops < ${minLoops}`);
  if (worstLoop > 0.3) problems.push(`a loop edge is ${worstLoop.toFixed(2)} m off the truth`);
  if (sim.stuck) problems.push('the autopilot ran into something');
  if (extra) {
    const msg = extra(sim, e);
    if (msg) problems.push(msg);
  }
  console.log(`${problems.length ? 'FAIL' : 'ok  '} ${scene.padEnd(7)} ${JSON.stringify(params).padEnd(36)} ` +
    `${sim.distance.toFixed(0)} m, ${sim.kfs.length} keyframes, ${sim.loops.length} loops, ` +
    `odometry ${e.odom.toFixed(2)} m, SLAM ${e.slam.toFixed(3)} m, worst loop ${worstLoop.toFixed(3)} m, ` +
    `${((Date.now() - t0) / steps).toFixed(0)} ms/scan`);
  for (const p of problems) console.log('     ' + p);
  if (problems.length) failed += 1;
}

// Building blocks: SO(3) exp/log, the ray caster against a box, and the 4-DoF pose graph.
{
  const w = [0.3, -0.2, 0.9];
  const back = Sim.logSO3(Sim.expSO3(w));
  const errRot = Math.max(...w.map((v, i) => Math.abs(v - back[i])));
  const box = [Sim.SCENES.campus().solids[0]];
  const caster = new Sim.Caster(box, [0, 22, 1], 100);
  const r = caster.cast([0, 22, 1], [1, 0, 0], 100);  // the first building spans x 15..37 at y 22
  const truth = [[0, 0, 0, 0], [10, 0, 1, Math.PI / 2], [10, 10, 2, Math.PI], [0, 10, 1, -Math.PI / 2]];
  const poseOf = (n) => ({ R: Sim.ypr(n[3], 0, 0), t: n.slice(0, 3) });
  const edges = [];
  for (let i = 0; i < 4; ++i) {
    edges.push({ i, j: (i + 1) % 4, z: Sim.relative4(poseOf(truth[i]), poseOf(truth[(i + 1) % 4])),
      info: [100, 100, 100, 1000] });
  }
  const nodes = [[0, 0, 0, 0], [10.6, 0.5, 1.4, 1.8], [11.2, 11.0, 2.5, 3.4], [0.9, 10.8, 0.7, -1.2]];
  Sim.optimizePoseGraph(nodes, edges, { iterations: 20 });
  const errGraph = Math.max(...nodes.map((n, k) => Math.hypot(n[0] - truth[k][0], n[1] - truth[k][1], n[2] - truth[k][2])));
  const ok = errRot < 1e-9 && Math.abs(r - 15) < 1e-9 && errGraph < 1e-6;
  console.log(`${ok ? 'ok  ' : 'FAIL'} SO(3) exp/log ${errRot.toExponential(1)}, ray to box ${r.toFixed(6)} m (15), ` +
    `pose graph square ${errGraph.toExponential(1)} m`);
  if (!ok) failed += 1;
}

if (failed) {
  console.error(`${failed} check(s) failed`);
  process.exit(1);
}
