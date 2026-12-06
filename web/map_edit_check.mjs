// Checks the page's map editing (docs/demo/map_edit.js): the box selection picks exactly the points
// whose projection lies in the box and never one behind the camera; deleting keeps every other
// point, in order, in every array; undo puts the arrays back byte for byte, also after several
// deletions undone in reverse order; and frame offsets move past a deletion as counted by hand.
//
//   node web/map_edit_check.mjs
import { remapOffsets, removeIndices, restoreIndices, selectInRect } from '../docs/demo/map_edit.js';

const failures = [];
const check = (ok, what) => { if (!ok) failures.push(what); };
let seed = 12345;
const rand = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);

const N = 20000;
const CAP = N + 10;
const positions = new Float32Array(CAP * 3);
const raw = new Float32Array(CAP * 3);
const colors = new Float32Array(CAP * 3);
const submap = new Int32Array(CAP);
for (let i = 0; i < N; i++) {
  for (let k = 0; k < 3; k++) {
    positions[i * 3 + k] = rand() * 4 - 2;
    raw[i * 3 + k] = rand() * 100;
    colors[i * 3 + k] = rand();
  }
  submap[i] = Math.floor(rand() * 50) - 1;
}
const arrays = () => [
  { array: raw, width: 3 }, { array: positions, width: 3 }, { array: colors, width: 3 }, { array: submap, width: 1 },
];
const snapshot = () => [raw, positions, colors, submap].map((a) => a.slice());
const same = (a, b, n) => {
  const x = new Uint8Array(a.buffer, a.byteOffset, n * a.BYTES_PER_ELEMENT);
  const y = new Uint8Array(b.buffer, b.byteOffset, n * b.BYTES_PER_ELEMENT);
  for (let i = 0; i < x.length; i++) if (x[i] !== y[i]) return false;
  return true;
};

// 1. Selection with the identity matrix: clip = world, w = 1.
const I = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
const rect = { x0: 0.5, y0: 0.9, x1: -0.3, y1: -0.2 };  // corners in any order
const picked = selectInRect(positions, N, I, rect);
const expected = [];
for (let i = 0; i < N; i++) {
  const x = positions[i * 3], y = positions[i * 3 + 1];
  if (x >= -0.3 && x <= 0.5 && y >= -0.2 && y <= 0.9) expected.push(i);
}
check(picked.length === expected.length && expected.every((v, k) => picked[k] === v),
  `identity selection: ${picked.length} points, expected ${expected.length}`);

// 2. A perspective-like matrix (w = -z): points with z >= 0 are behind the camera, never selected.
const P = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, -1, 0, 0, 0, 0];
const everything = selectInRect(positions, N, P, { x0: -1e9, y0: -1e9, x1: 1e9, y1: 1e9 });
let front = 0;
for (let i = 0; i < N; i++) if (positions[i * 3 + 2] < 0) front++;
check(everything.length === front, `behind-camera points: selected ${everything.length}, in front ${front}`);
check(everything.every((i) => positions[i * 3 + 2] < 0), 'a point behind the camera was selected');

// 3. Delete, check the survivors, undo, compare bytes. Then three deletions undone in reverse.
const original = snapshot();
const del = removeIndices(arrays(), N, picked);
check(del.count === N - picked.length, `count after deletion: ${del.count}`);
{
  const gone = new Set(picked);
  let k = 0;
  let ok = true;
  for (let i = 0; i < N && ok; i++) {
    if (gone.has(i)) continue;
    for (const [a, w] of [[0, 3], [1, 3], [2, 3], [3, 1]]) {
      const arr = [raw, positions, colors, submap][a];
      for (let c = 0; c < w; c++) if (!Object.is(arr[k * w + c], original[a][i * w + c])) ok = false;
    }
    k++;
  }
  check(ok, 'surviving points changed or reordered');
}
let count = restoreIndices(arrays(), del.count, del.removed);
check(count === N, `count after undo: ${count}`);
original.forEach((a, k) => check(same(a, [raw, positions, colors, submap][k], N * (k === 3 ? 1 : 3)), `undo: array ${k} differs`));

const history = [];
count = N;
for (const r of [{ x0: -2, y0: -2, x1: 0, y1: 0 }, { x0: -1, y0: -1, x1: 1, y1: 1 }, { x0: 1.5, y0: -2, x1: 2, y1: 2 }]) {
  const idx = selectInRect(positions, count, I, r);
  const res = removeIndices(arrays(), count, idx);
  history.push(res.removed);
  count = res.count;
}
check(count < N / 2, `three deletions left ${count} points`);
while (history.length) count = restoreIndices(arrays(), count, history.pop());
check(count === N, `count after three undos: ${count}`);
original.forEach((a, k) => check(same(a, [raw, positions, colors, submap][k], N * (k === 3 ? 1 : 3)), `three undos: array ${k} differs`));

// 4. Frame offsets: each loses the deleted indices below it.
const offsets = new Int32Array([0, 10, 10, 250, 4000, 9999, 15000, N]);
const want = Array.from(offsets, (o) => o - picked.filter((i) => i < o).length);
remapOffsets(offsets, offsets.length, picked);
check(want.every((v, k) => offsets[k] === v), `offsets ${Array.from(offsets)} expected ${want}`);

// 5. Nothing selected: nothing changes.
const none = removeIndices(arrays(), N, new Uint32Array(0));
check(none.count === N, 'empty deletion changed the count');

if (failures.length) {
  console.error(failures.join('\n'));
  process.exit(1);
}
console.log(`map editing: ${picked.length} of ${N} points selected and deleted, undo exact, offsets moved`);
