// The flat upright faces of a map: facades, garden walls, a lorry's side. The site plan (site_plan.js)
// finds walls at one height above the ground, so a facade's upper floors, or its part behind a
// hedge, are on no wall of the plan; here a face is followed over all its height. Pure JavaScript,
// used by classify.js; web/classify_check.mjs runs it in Node.
//
// - On `cube` cubes, a cube is flat when its points, seen from above, lie on a line (within `thick`):
//   a scan line across a facade is enough, a crown's points spread out every way.
// - From the fullest flat cube on, a face takes the flat cubes near it (up to `rise` above or below, a
//   facade seen in bands) whose line runs its way and on it.
// - A face at least `minWide`, `minTall` and `minArea`, over `minFill` of that rectangle, is kept, with the points
//   within `band` of its plane in its cubes and those touching them.

export const FACADE_DEFAULTS = {
  cube: 1.0,          // m
  minPoints: 6,       // of a flat cube
  thick: 0.1,         // m, standard deviation across the line
  spread: 0.2,        // m, and along it at least
  angleDeg: 12,       // between a cube's line and its face's
  offset: 0.25,       // m, a cube's middle off its face's plane
  rise: 2,            // cubes
  minWide: 3,         // m
  minTall: 2,         // m
  minArea: 16,        // m2, wide x tall (smaller ones lie in crowns and trunks by chance)
  minFill: 0.4,
  band: 0.2,          // m
};

// points: xyz (z up). skip(p): leave point p out (the ground). {face: Int32Array (each point's face, or
// -1), faces: [{wide, tall, top (z), nx, ny, d (its plane: nx x + ny y = d)}]}.
export function findFacades(points, skip = () => false, options = {}) {
  const o = { ...FACADE_DEFAULTS, ...options };
  const count = Math.floor(points.length / 3);
  const face = new Int32Array(count).fill(-1), faces = [];
  const key = (i, j, k) => (i * 65536 + j) * 4096 + k;
  const index = (v) => Math.floor(v / o.cube);
  const cubes = new Map();
  for (let p = 0; p < count; p++) {
    const x = points[3 * p], y = points[3 * p + 1], z = points[3 * p + 2];
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z) || skip(p)) continue;
    const i = index(x), j = index(y), k = index(z), q = key(i, j, k);
    let c = cubes.get(q);
    if (!c) { c = { i, j, k, points: [], face: -1, flat: false }; cubes.set(q, c); }
    c.points.push(p);
  }
  // Each cube's moments about its corner, and whether it is flat.
  const line = ({ n, sx, sy, xx, xy, yy }) => {
    const mx = sx / n, my = sy / n, a = xx / n - mx * mx, b = xy / n - mx * my, c = yy / n - my * my;
    const mid = (a + c) / 2, half = Math.hypot((a - c) / 2, b), way = Math.atan2(2 * b, a - c) / 2;
    return { mx, my, ux: Math.cos(way), uy: Math.sin(way), along: Math.sqrt(Math.max(0, mid + half)), across: Math.sqrt(Math.max(0, mid - half)) };
  };
  const flat = [];
  for (const c of cubes.values()) {
    if (c.points.length < o.minPoints) continue;
    const m = { n: c.points.length, sx: 0, sy: 0, xx: 0, xy: 0, yy: 0 }, x0 = c.i * o.cube, y0 = c.j * o.cube;
    for (const p of c.points) {
      const x = points[3 * p] - x0, y = points[3 * p + 1] - y0;
      m.sx += x; m.sy += y; m.xx += x * x; m.xy += x * y; m.yy += y * y;
    }
    const l = line(m);
    if (l.across > o.thick || l.along < o.spread) continue;
    c.flat = true;
    c.line = { ...l, mx: l.mx + x0, my: l.my + y0 };
    flat.push(c);
  }
  flat.sort((a, b) => b.points.length - a.points.length || a.i - b.i || a.j - b.j || a.k - b.k);
  const cosMax = Math.cos(o.angleDeg * Math.PI / 180);
  for (const seed of flat) {
    if (seed.face >= 0) continue;
    const id = faces.length, own = [seed];
    seed.face = id;
    // The face's line: through the middles of its cubes once it is wide enough, the seed's before.
    const x0 = seed.line.mx, y0 = seed.line.my;
    const sum = { n: 0, sx: 0, sy: 0, xx: 0, xy: 0, yy: 0 };
    let fit = { mx: 0, my: 0, ux: seed.line.ux, uy: seed.line.uy };
    const add = (c) => {
      const x = c.line.mx - x0, y = c.line.my - y0;
      sum.n++; sum.sx += x; sum.sy += y; sum.xx += x * x; sum.xy += x * y; sum.yy += y * y;
      const l = line(sum);
      fit = l.along >= 1.0 ? l : { ...fit, mx: l.mx, my: l.my };
    };
    add(seed);
    for (let q = 0; q < own.length; q++) {
      const c = own[q];
      for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) for (let dk = -o.rise; dk <= o.rise; dk++) {
        const n = cubes.get(key(c.i + di, c.j + dj, c.k + dk));
        if (!n || !n.flat || n.face >= 0) continue;
        if (Math.abs(n.line.ux * fit.ux + n.line.uy * fit.uy) < cosMax) continue;
        if (Math.abs(-(n.line.mx - x0 - fit.mx) * fit.uy + (n.line.my - y0 - fit.my) * fit.ux) > o.offset) continue;
        n.face = id; own.push(n); add(n);
      }
    }
    // How wide and tall it is, in squares of a cube, and how much of that it fills.
    const squares = new Set();
    let t0 = Infinity, t1 = -Infinity, k0 = Infinity, k1 = -Infinity;
    for (const c of own) {
      const t = Math.floor(((c.line.mx - x0) * fit.ux + (c.line.my - y0) * fit.uy) / o.cube);
      squares.add(t * 4096 + c.k);
      if (t < t0) t0 = t; if (t > t1) t1 = t; if (c.k < k0) k0 = c.k; if (c.k > k1) k1 = c.k;
    }
    const wide = (t1 - t0 + 1) * o.cube, tall = (k1 - k0 + 1) * o.cube;
    if (wide < o.minWide || tall < o.minTall || wide * tall < o.minArea || squares.size < o.minFill * (t1 - t0 + 1) * (k1 - k0 + 1)) {
      for (const c of own) c.face = -2;  // (not tried again)
      continue;
    }
    const nx = -fit.uy, ny = fit.ux, d = nx * (x0 + fit.mx) + ny * (y0 + fit.my);
    let top = -Infinity;
    const seen = new Set();
    for (const c of own) for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) for (let dk = -1; dk <= 1; dk++) {
      const q = key(c.i + di, c.j + dj, c.k + dk);
      if (seen.has(q)) continue;
      seen.add(q);
      for (const p of cubes.get(q)?.points || []) {
        if (face[p] >= 0 || Math.abs(nx * points[3 * p] + ny * points[3 * p + 1] - d) > o.band) continue;
        face[p] = id;
        if (points[3 * p + 2] > top) top = points[3 * p + 2];
      }
    }
    faces.push({ wide, tall, top, nx, ny, d });
  }
  return { face, faces };
}
