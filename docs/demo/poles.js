// Poles and trees standing in the map: utility and lamp poles, sign posts and tree trunks, with
// where each stands, how tall it is and how wide its stem. Pure JavaScript: web/poles_check.mjs
// runs it in Node.
//
// - The ground and the buildings come from classify.js (the terrain model and the site plan's walls).
// - Stems: the points `stemLow` to `stemHigh` above the ground (not walls), on `cell` squares, joined
//   into connected patches. A stem is a patch at most `maxWidth` across, seen in most of the band's
//   0.25 m layers (not a car or a low hedge), with almost nothing else in the band around it (not
//   part of a fence, a parked car or a group of people).
// - Height: up from the stem through the points above it, within `poleRadius` of its axis and, once
//   above `stemHigh`, within `crownRadius` (a tree's crown), until a gap of `gap`; at least
//   `minHeight` tall (not a person).
// - Pole or tree: points of a tree's crown spread out every way; a lamp's arm or a sign reaches out
//   one way only. The crown's narrower spread (the smaller axis of its points seen from above) over
//   `treeSpread` makes a tree.

import { LAS_CLASS, classifyPoints } from './classify.js';

export const POLE_DEFAULTS = {
  cell: 0.1,          // m, squares of the stem band
  stemLow: 0.5,       // m above the ground
  stemHigh: 2.0,
  maxWidth: 0.7,      // m, the widest stem
  minLayers: 4,       // of the band's six 0.25 m layers, a stem is seen in this many
  ring: 0.8,          // m, around a stem this far out
  ringShare: 0.15,    // the band's squares around a stem that may be filled (a share of the ring)
  poleRadius: 0.6,    // m, around the stem's axis, up to stemHigh
  crownRadius: 3.0,   // m, above it
  gap: 1.0,           // m, a vertical gap that ends the column
  minHeight: 2.5,     // m
  treeSpread: 0.35,   // m, standard deviation of the crown across its narrower axis
  merge: 1.0,         // m, stems closer than this are one
};

const LAYER = 0.25;

// points: xyz (z up, the map frame). {items: [{kind: 'pole' | 'tree', x, y, z (the ground at the
// stem), height, width (of the stem, to `cell`), count}] tallest first, ground}.
export function findPoles(points, options = {}) {
  const o = { ...POLE_DEFAULTS, ...options };
  const count = Math.floor(points.length / 3);
  const { classes, ground } = o.classified || classifyPoints(points, o);
  const layers = Math.round((o.stemHigh - o.stemLow) / LAYER);
  // The stem band on cell squares: each square's points (as indices) and the layers they fill.
  const cells = new Map();
  const key = (i, j) => i * 2097152 + j;
  for (let p = 0; p < count; p++) {
    if (classes[p] === LAS_CLASS.building || classes[p] === LAS_CLASS.noise) continue;
    const x = points[3 * p], y = points[3 * p + 1];
    const h = points[3 * p + 2] - ground(x, y);
    if (!(h >= o.stemLow && h < o.stemHigh)) continue;
    const i = Math.floor(x / o.cell), j = Math.floor(y / o.cell), k = key(i, j);
    let c = cells.get(k);
    if (!c) { c = { i, j, mask: 0, points: [], label: -1 }; cells.set(k, c); }
    c.mask |= 1 << Math.min(layers - 1, Math.floor((h - o.stemLow) / LAYER));
    c.points.push(p);
  }
  // Patches of touching squares (8 neighbours).
  const patches = [];
  for (const c of cells.values()) {
    if (c.label >= 0) continue;
    const patch = [c];
    c.label = patches.length;
    for (let q = 0; q < patch.length; q++) {
      for (let di = -1; di <= 1; di++) {
        for (let dj = -1; dj <= 1; dj++) {
          const n = cells.get(key(patch[q].i + di, patch[q].j + dj));
          if (n && n.label < 0) { n.label = c.label; patch.push(n); }
        }
      }
    }
    patches.push(patch);
  }
  // Points by 1 m column, for the height and the crown.
  const columns = new Map();
  for (let p = 0; p < count; p++) {
    if (classes[p] === LAS_CLASS.building || classes[p] === LAS_CLASS.noise || classes[p] === LAS_CLASS.ground) continue;
    const k = key(Math.floor(points[3 * p]), Math.floor(points[3 * p + 1]));
    let list = columns.get(k);
    if (!list) { list = []; columns.set(k, list); }
    list.push(p);
  }
  const near = (x, y, r) => {
    const out = [];
    for (let i = Math.floor(x - r); i <= Math.floor(x + r); i++) {
      for (let j = Math.floor(y - r); j <= Math.floor(y + r); j++) {
        const list = columns.get(key(i, j));
        if (list) for (const p of list) if (Math.hypot(points[3 * p] - x, points[3 * p + 1] - y) <= r) out.push(p);
      }
    }
    return out;
  };

  const items = [];
  const ringCells = Math.ceil(o.ring / o.cell);
  for (const patch of patches) {
    let i0 = Infinity, i1 = -Infinity, j0 = Infinity, j1 = -Infinity, mask = 0;
    for (const c of patch) {
      if (c.i < i0) i0 = c.i; if (c.i > i1) i1 = c.i; if (c.j < j0) j0 = c.j; if (c.j > j1) j1 = c.j;
      mask |= c.mask;
    }
    const width = Math.max(i1 - i0 + 1, j1 - j0 + 1) * o.cell;
    if (width > o.maxWidth) continue;
    let filled = 0;
    for (let b = 0; b < layers; b++) if (mask & (1 << b)) filled++;
    if (filled < o.minLayers) continue;
    // Around it: the band's squares filled by something else.
    let ring = 0, around = 0;
    for (let i = i0 - ringCells; i <= i1 + ringCells; i++) {
      for (let j = j0 - ringCells; j <= j1 + ringCells; j++) {
        if (i >= i0 && i <= i1 && j >= j0 && j <= j1) continue;
        around++;
        const n = cells.get(key(i, j));
        if (n && n.label !== patch[0].label) ring++;
      }
    }
    if (ring > o.ringShare * around) continue;
    // The stem's axis: the mean of its points.
    let sx = 0, sy = 0, n = 0;
    for (const c of patch) for (const p of c.points) { sx += points[3 * p]; sy += points[3 * p + 1]; n++; }
    const x = sx / n, y = sy / n, g = ground(x, y);
    if (!Number.isFinite(g)) continue;
    // Up the column until a gap.
    const column = near(x, y, o.crownRadius).map((p) => ({ p, h: points[3 * p + 2] - g,
      r: Math.hypot(points[3 * p] - x, points[3 * p + 1] - y) }))
      .filter((q) => q.h >= o.stemLow && (q.h < o.stemHigh ? q.r <= o.poleRadius : true))
      .sort((a, b) => a.h - b.h);
    let top = o.stemLow, k = 0;
    const kept = [];
    for (; k < column.length; k++) {
      if (column[k].h - top > o.gap) break;
      // Above the stem only points that rise from it: within the crown radius, which widens with height.
      const reach = Math.min(o.crownRadius, o.poleRadius + Math.max(0, column[k].h - o.stemHigh));
      if (column[k].r > reach) continue;
      top = column[k].h;
      kept.push(column[k]);
    }
    if (top < o.minHeight) continue;
    // The crown: points in the upper part, spread across.
    const upper = kept.filter((q) => q.h > Math.max(o.stemHigh, top * 0.5));
    let kind = 'pole';
    if (upper.length >= 10) {
      let mx = 0, my = 0;
      for (const q of upper) { mx += points[3 * q.p]; my += points[3 * q.p + 1]; }
      mx /= upper.length; my /= upper.length;
      let xx = 0, xy = 0, yy = 0;
      for (const q of upper) {
        const dx = points[3 * q.p] - mx, dy = points[3 * q.p + 1] - my;
        xx += dx * dx; xy += dx * dy; yy += dy * dy;
      }
      xx /= upper.length; xy /= upper.length; yy /= upper.length;
      const minor = (xx + yy) / 2 - Math.sqrt(((xx - yy) / 2) ** 2 + xy * xy);
      if (Math.sqrt(Math.max(0, minor)) > o.treeSpread) kind = 'tree';
    }
    items.push({ kind, x, y, z: g, height: top, width, count: kept.length });
  }
  // One per pole or tree: of stems closer than `merge` (a forked trunk, a pole seen as two
  // patches), the tallest.
  items.sort((a, b) => b.height - a.height);
  const kept = [];
  for (const it of items) if (!kept.some((k) => Math.hypot(k.x - it.x, k.y - it.y) < o.merge)) kept.push(it);
  return { items: kept, ground };
}

// The list as CSV, in the saved frame when `T` ({yaw, tx, ty, tz}) is given.
export function polesCsv(items, { T = null, frame = 'map', title = '' } = {}) {
  const f = (v, d = 3) => (Math.round(v * 10 ** d) / 10 ** d).toFixed(d);
  const c = T ? Math.cos(T.yaw) : 1, s = T ? Math.sin(T.yaw) : 0;
  const rows = [];
  if (title) rows.push(`# ${title}`);
  rows.push(`# frame: ${frame}`);
  rows.push('id,kind,x,y,ground_z,height,stem_width');
  items.forEach((it, k) => {
    const x = T ? c * it.x - s * it.y + T.tx : it.x, y = T ? s * it.x + c * it.y + T.ty : it.y;
    const z = it.z + (T ? T.tz || 0 : 0);
    rows.push([k + 1, it.kind, f(x), f(y), f(z), f(it.height, 2), f(it.width, 2)].join(','));
  });
  return rows.join('\n') + '\n';
}
