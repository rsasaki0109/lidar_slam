// Checks the LAS classes of the map's points (docs/demo/classify.js) and their place in the LAS file
// (docs/demo/map_export.js) on a synthetic site: gently sloping ground, a 20 m x 12 m building
// turned 20 degrees, a tree, a parked car, points under the ground (reflections) and, far off, a
// tall facade whose foot was seen sparsely. The ground (the far one too) must be ground, the walls
// building (from 0.6 m up: their base goes with the ground), the points under the ground noise, and
// the tree and the car neither ground nor building; a facade seen only high up must be building
// too, a tree in front of it a tree and a lorry neither; the LAS file must carry each point's class.
//
//   node web/classify_check.mjs
import { LAS_CLASS, classifyPoints } from '../docs/demo/classify.js';
import { classTrees } from '../docs/demo/poles.js';
import { encodeLas } from '../docs/demo/map_export.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };

let seed = 4242;
const random = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
const noise = (s) => (random() + random() + random() - 1.5) * s;

const groundZ = (x, y) => 0.02 * x - 0.01 * y;
const points = [], truth = [];
const add = (kind, x, y, z) => { points.push(x + noise(0.02), y + noise(0.02), z + noise(0.02)); truth.push(kind); };

for (let x = -40; x <= 40; x += 0.4) for (let y = -40; y <= 40; y += 0.4) add('ground', x, y, groundZ(x, y));
const yaw = 20 * Math.PI / 180, c = Math.cos(yaw), s = Math.sin(yaw);
const corners = [[-10, -6], [10, -6], [10, 6], [-10, 6]].map(([u, v]) => [c * u - s * v, s * u + c * v]);
for (let k = 0; k < 4; k++) {
  const [x0, y0] = corners[k], [x1, y1] = corners[(k + 1) % 4];
  const n = Math.round(Math.hypot(x1 - x0, y1 - y0) / 0.08);
  for (let i = 0; i <= n; i++) {
    const x = x0 + (x1 - x0) * i / n, y = y0 + (y1 - y0) * i / n, g = groundZ(x, y);
    for (let z = 0; z <= 6; z += 0.15) add(z < 0.6 ? 'wallBase' : 'wall', x, y, g + z);
  }
}
const tree = [20, 0];
for (let k = 0; k < 400; k++) {
  const a = random() * 2 * Math.PI;
  add('tree', tree[0] + 0.15 * Math.cos(a), tree[1] + 0.15 * Math.sin(a), groundZ(...tree) + 0.3 + random() * 1.9);
}
for (let k = 0; k < 6000; k++) {
  const u = random() * 2 - 1, a = random() * 2 * Math.PI, r = 2.5 * Math.cbrt(random());
  const h = Math.sqrt(1 - u * u);
  add('tree', tree[0] + r * h * Math.cos(a), tree[1] + r * h * Math.sin(a), groundZ(...tree) + 4.5 + r * u);
}
const car = [-5, -18];
for (let u = -2.25; u <= 2.25; u += 0.1) for (let v = -0.9; v <= 0.9; v += 0.1) for (let z = 0.4; z <= 1.5; z += 0.1) {
  if (Math.abs(u) > 2.2 || Math.abs(v) > 0.85 || z > 1.45) add('car', car[0] + u, car[1] + v, groundZ(...car) + z);
}
// Far off: a 30 m tall facade seen from afar, densely, with its foot's ground seen sparsely (one
// point per square metre), beyond the dense ground.
for (let x = 50; x <= 70; x += 1) for (let y = 44; y <= 54; y += 1) add('farGround', x + random(), y + random(), groundZ(x, y));
for (let x = 50; x <= 70; x += 0.15) for (let z = 0; z <= 30; z += 0.3) add(z < 0.6 ? 'wallBase' : 'farWall', x, 50, groundZ(x, 50) + z);
for (let k = 0; k < 300; k++) {
  const x = (random() - 0.5) * 60, y = (random() - 0.5) * 60;
  add('under', x, y, groundZ(x, y) - 1 - 2 * random());
}

// A facade seen only above a hedge (from 4 m up to 14 m, in scan lines 0.5 m apart), a tree 3 m in front of
// it and a parked lorry (its side 9 m long, 2.3 m high): the facade is a building although it is on no wall of the
// plan, the tree is a tree, the lorry no building.
for (let x = -35; x <= -20; x += 0.06) for (let z = 4; z <= 14; z += 0.5) add('high', x, 34, groundZ(x, 34) + z);
const front = [-27, 31];
for (let k = 0; k < 400; k++) {
  const a = random() * 2 * Math.PI;
  add('frontTree', front[0] + 0.15 * Math.cos(a), front[1] + 0.15 * Math.sin(a), groundZ(...front) + 0.3 + random() * 4);
}
for (let k = 0; k < 6000; k++) {
  const u = random() * 2 - 1, a = random() * 2 * Math.PI, r = 2.7 * Math.cbrt(random()), h = Math.sqrt(1 - u * u);
  add('frontTree', front[0] + r * h * Math.cos(a), front[1] + r * h * Math.sin(a), groundZ(...front) + 6 + r * u);
}
for (let u = 0; u <= 9; u += 0.06) for (let z = 0.4; z <= 2.3; z += 0.1) add('lorry', 20 + u, -30, groundZ(20 + u, -30) + z);

const cloud = Float32Array.from(points);
const t0 = performance.now();
const classified = classifyPoints(cloud), { classes, counts } = classified;
const ms = performance.now() - t0;
const share = (kind, cls) => {
  let n = 0, m = 0;
  truth.forEach((k, p) => { if (k === kind) { n++; if (classes[p] === cls) m++; } });
  return m / n;
};
const rate = {
  ground: share('ground', LAS_CLASS.ground), wall: share('wall', LAS_CLASS.building), under: share('under', LAS_CLASS.noise),
  treeBuilding: share('tree', LAS_CLASS.building), carBuilding: share('car', LAS_CLASS.building),
  treeGround: share('tree', LAS_CLASS.ground), carGround: share('car', LAS_CLASS.ground),
};
check(rate.ground > 0.97, `ground points as ground: ${rate.ground.toFixed(3)}`);
check(share('wallBase', LAS_CLASS.ground) + share('wallBase', LAS_CLASS.building) > 0.98, 'the walls\' base is ground or building');
check(rate.wall > 0.97, `wall points as building: ${rate.wall.toFixed(3)}`);
check(share('farGround', LAS_CLASS.noise) < 0.02 && share('farGround', LAS_CLASS.ground) > 0.9, `a far facade's sparse ground as ground: ${share('farGround', LAS_CLASS.ground).toFixed(3)} (noise ${share('farGround', LAS_CLASS.noise).toFixed(3)})`);
check(rate.under > 0.98, `points under the ground as noise: ${rate.under.toFixed(3)}`);
check(rate.treeBuilding < 0.02 && rate.carBuilding < 0.02, `tree/car as building: ${rate.treeBuilding.toFixed(3)}/${rate.carBuilding.toFixed(3)}`);
check(rate.treeGround < 0.05 && rate.carGround < 0.02, `tree/car as ground: ${rate.treeGround.toFixed(3)}/${rate.carGround.toFixed(3)}`);
check(share('high', LAS_CLASS.building) > 0.97, `a facade seen above a hedge as building: ${share('high', LAS_CLASS.building).toFixed(3)}`);
check(share('lorry', LAS_CLASS.building) < 0.02, `a lorry as building: ${share('lorry', LAS_CLASS.building).toFixed(3)}`);
check(share('frontTree', LAS_CLASS.building) < 0.02, `a tree before a facade as building: ${share('frontTree', LAS_CLASS.building).toFixed(3)}`);
const again = classifyPoints(cloud).classes.every((v, p) => v === classes[p]);
check(again, 'the same classes again');
check(counts.ground + counts.building + counts.noise + counts.unclassified === truth.length, 'the counts add up');

// The trees grown (poles.js): up to the facade, not into it.
{
  const own = { ...classified, classes: classes.slice(), counts: { ...counts } };
  classTrees(cloud, own);
  let inTree = 0, treeAll = 0, walls = 0;
  truth.forEach((k, p) => {
    if (k === 'frontTree') { treeAll++; if (own.classes[p] === LAS_CLASS.highVegetation) inTree++; }
    if (k === 'high' && own.classes[p] === LAS_CLASS.highVegetation) walls++;
  });
  check(inTree / treeAll > 0.9, `the tree before the facade as a tree: ${(inTree / treeAll).toFixed(3)}`);
  check(walls === 0, `${walls} points of the facade in a tree`);
}

// The LAS file: point format 0, the class in each record's byte 15; none given: unclassified (0).
const las = encodeLas(cloud, 0.001, classes);
const dv = new DataView(las.buffer, las.byteOffset, las.byteLength);
const start = dv.getUint32(96, true), size = dv.getUint16(105, true);
let same = true;
for (let p = 0; p < truth.length; p++) if (las[start + p * size + 15] !== classes[p]) { same = false; break; }
check(same, 'the LAS records carry the classes');
const plain = encodeLas(cloud);
check(plain[dv.getUint32(96, true) + 15] === 0, 'without classes the LAS records are never classified (0)');
const empty = classifyPoints(new Float32Array(0));
check(empty.classes.length === 0 && empty.counts.unclassified === 0, 'an empty map');

if (failures.length) {
  console.error('classify_check: FAILED\n  ' + failures.join('\n  '));
  process.exit(1);
}
console.log(`classify_check: ok (${truth.length} points in ${ms.toFixed(0)} ms; ground ${(100 * rate.ground).toFixed(1)} %, walls ${(100 * rate.wall).toFixed(1)} %, under ${(100 * rate.under).toFixed(1)} %)`);
