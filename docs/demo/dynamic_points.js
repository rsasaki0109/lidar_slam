// Points of passing cars and people, found by visibility while the map is made: a point one scan
// saw is dynamic when the scans taken shortly before and after saw *through* it (their beam in that
// direction reached further, so nothing stood there then). A surface they hit instead keeps it: a
// parked car is seen again, a passing one is not.
//
// Ported from CloudAnalyzer (rsasaki0109/CloudAnalyzer, rust/crates/ca-core/src/dynamic.rs, MIT
// License, Copyright (c) 2026 rsasaki0109), itself after rsasaki0109/dynamic-3d-object-removal and
// Removert. There, on SemanticKITTI 07 (scans thinned to 0.4 m), the same defaults score precision
// 0.84, recall 0.56, F1 0.67 and keep 99.9 % of the static points.
//
// Each scan becomes a range image (the nearest return per azimuth and elevation bin, in the
// LiDAR's frame); every stored map point of a scan is looked up in the images of its `window`
// neighbours on either side. Dynamic points then gather into objects per scan: stray ones revert,
// and static points close to an object join it (the rest of a car not every point of which got
// the votes). No three.js here, so web/dynamic_points_check.mjs runs it in Node.

export const VISIBILITY_DEFAULTS = {
  window: 10,                  // scans this many before and after vote on a scan's points
  margin: 0.5,                 // a beam sees through a point when it reaches this much further (m)...
  marginRatio: 0.02,           // ...plus this fraction of the point's range
  minSeeThrough: 3,            // fewest see-through votes for a dynamic point
  resolutionDeg: 3.0,          // range image bin size
  maxRange: 50.0,              // points further than this are not judged
  objectLink: 0.7,             // dynamic points this close form objects; 0 skips the object step
  minObject: 15,               // objects of fewer points revert to static
  elevationToleranceDeg: 0.5,  // a beam passing more than this above a point is no evidence
  // Elevations the images cover. CloudAnalyzer uses -35..20 deg (spinning LiDARs); the upper
  // bound is raised here for the Livox MID-360 (up to +52 deg).
  elevationMinDeg: -35.0,
  elevationMaxDeg: 60.0,
};

// A rigid transform from x y z qx qy qz qw: row-major rotation r[9] and translation t[3].
export function rigid(p) {
  const [x, y, z, qx, qy, qz, qw] = p;
  const n = Math.hypot(qx, qy, qz, qw) || 1;
  const a = qx / n, b = qy / n, c = qz / n, d = qw / n;
  return {
    r: [1 - 2 * (b * b + c * c), 2 * (a * b - c * d), 2 * (a * c + b * d),
      2 * (a * b + c * d), 1 - 2 * (a * a + c * c), 2 * (b * c - a * d),
      2 * (a * c - b * d), 2 * (b * c + a * d), 1 - 2 * (a * a + b * b)],
    t: [x, y, z],
  };
}
// a after b: x -> a(b(x)).
export function compose(a, b) {
  const r = new Array(9);
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) r[i * 3 + j] = a.r[i * 3] * b.r[j] + a.r[i * 3 + 1] * b.r[3 + j] + a.r[i * 3 + 2] * b.r[6 + j];
  }
  const t = [0, 1, 2].map((i) => a.r[i * 3] * b.t[0] + a.r[i * 3 + 1] * b.t[1] + a.r[i * 3 + 2] * b.t[2] + a.t[i]);
  return { r, t };
}
export function invert(a) {
  const r = [a.r[0], a.r[3], a.r[6], a.r[1], a.r[4], a.r[7], a.r[2], a.r[5], a.r[8]];
  const t = [0, 1, 2].map((i) => -(r[i * 3] * a.t[0] + r[i * 3 + 1] * a.t[1] + r[i * 3 + 2] * a.t[2]));
  return { r, t };
}

export class RangeImage {
  // local: x y z in the LiDAR's frame, `count` points.
  constructor(local, count, params = VISIBILITY_DEFAULTS) {
    this.res = (params.resolutionDeg * Math.PI) / 180;
    this.elMin = (params.elevationMinDeg * Math.PI) / 180;
    this.cols = Math.ceil((2 * Math.PI) / this.res);
    this.rows = Math.ceil((((params.elevationMaxDeg - params.elevationMinDeg) * Math.PI) / 180) / this.res);
    this.ranges = new Float32Array(this.cols * this.rows).fill(Infinity);
    this.rises = new Float32Array(this.cols * this.rows);  // sine of the nearest return's elevation
    this.range = 0;  // the range of the point bin() looked up last
    for (let i = 0; i < count; i++) {
      const x = local[i * 3], y = local[i * 3 + 1], z = local[i * 3 + 2];
      const bin = this.bin(x, y, z);
      if (bin >= 0 && this.range < this.ranges[bin]) {
        this.ranges[bin] = this.range;
        this.rises[bin] = z / this.range;
      }
    }
  }

  // The bin of a point in this scan's frame (-1: outside the image); its range in this.range.
  bin(x, y, z) {
    const r = Math.sqrt(x * x + y * y + z * z);
    this.range = r;
    if (r < 1e-6) return -1;
    const azimuth = Math.atan2(y, x) + Math.PI;
    const row = (Math.asin(z / r) - this.elMin) / this.res;
    if (row < 0 || row >= this.rows) return -1;
    const col = Math.min(Math.floor(azimuth / this.res), this.cols - 1);
    return Math.floor(row) * this.cols + col;
  }
}

const apply = (a, x, y, z, out) => {
  out[0] = a.r[0] * x + a.r[1] * y + a.r[2] * z + a.t[0];
  out[1] = a.r[3] * x + a.r[4] * y + a.r[5] * z + a.t[1];
  out[2] = a.r[6] * x + a.r[7] * y + a.r[8] * z + a.t[2];
};

// Dynamic flags (1) for points[start .. end) (x y z in the map frame), seen by a scan whose LiDAR
// frame is `own` (map -> LiDAR), against `neighbours` ([{ toScan: map -> LiDAR, image }]).
export function judgePoints(points, start, end, own, neighbours, params = VISIBILITY_DEFAULTS) {
  const flags = new Uint8Array(end - start);
  const tolerance = (params.elevationToleranceDeg * Math.PI) / 180;
  const q = [0, 0, 0];
  for (let i = start; i < end; i++) {
    const x = points[i * 3], y = points[i * 3 + 1], z = points[i * 3 + 2];
    apply(own, x, y, z, q);
    if (Math.hypot(q[0], q[1], q[2]) > params.maxRange) continue;
    let through = 0, hits = 0;
    for (const { toScan, image } of neighbours) {
      apply(toScan, x, y, z, q);
      const bin = image.bin(q[0], q[1], q[2]);
      if (bin < 0) continue;
      const r = image.range;
      if (r > params.maxRange) continue;
      const seen = image.ranges[bin];
      if (!Number.isFinite(seen)) continue;
      const margin = params.margin + params.marginRatio * r;
      if (seen > r + margin) {
        // Along a beam that passed well above the point, nothing is known of it; one a little above
        // that went only as far as the point's height allows (ground it grazed) is no evidence either.
        const point = Math.asin(q[2] / r);
        const beam = Math.asin(image.rises[bin]);
        const grazed = beam > point && beam < 0 && seen <= (r * Math.sin(point)) / Math.sin(beam) + margin;
        if (tolerance <= 0 || (beam - point <= tolerance && !grazed)) through++;
      } else if (Math.abs(seen - r) <= margin) {
        hits++;
      }
    }
    if (through >= params.minSeeThrough && through > hits) flags[i - start] = 1;
  }
  return params.objectLink > 0 ? objects(points, start, end, flags, params.objectLink, params.minObject) : flags;
}

// Dynamic points as whole objects: clusters (single linkage within `link`) of at least `minObject`
// dynamic points are kept, and every point of the scan within `link` of one of them is dynamic.
export function objects(points, start, end, flags, link, minObject) {
  return objectsAround(points, start, flags, points, start, end, link, minObject);
}

// objects() with the clusters taken among src[srcStart ..] (flags: one per source point) and the
// answer given for points[start .. end): which lie within `link` of a kept cluster. The page judges
// a scan's full point cloud but stores fewer of its points, so the objects come from the full scan.
export function objectsAround(src, srcStart, flags, points, start, end, link, minObject) {
  const dyn = [];
  for (let k = 0; k < flags.length; k++) if (flags[k]) dyn.push(srcStart + k);
  if (!dyn.length) return new Uint8Array(end - start);
  const cell = (v) => Math.floor(v / link);
  const keyOf = (cx, cy, cz) => `${cx},${cy},${cz}`;
  const grid = new Map();
  dyn.forEach((i, k) => {
    const key = keyOf(cell(src[i * 3]), cell(src[i * 3 + 1]), cell(src[i * 3 + 2]));
    let list = grid.get(key);
    if (!list) grid.set(key, (list = []));
    list.push(k);
  });
  // The dynamic source points within `link` of (x, y, z), among those in `list` (the 27 cells around).
  const eachNear = (x, y, z, list, fn) => {
    const cx = cell(x), cy = cell(y), cz = cell(z);
    for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) for (let c = -1; c <= 1; c++) {
      const l = list.get(keyOf(cx + a, cy + b, cz + c));
      if (!l) continue;
      for (const k of l) {
        const j = dyn[k];
        const dx = x - src[j * 3], dy = y - src[j * 3 + 1], dz = z - src[j * 3 + 2];
        if (dx * dx + dy * dy + dz * dz <= link * link) fn(k);
      }
    }
  };
  const label = new Int32Array(dyn.length).fill(-1);
  const sizes = [];
  for (let s = 0; s < dyn.length; s++) {
    if (label[s] >= 0) continue;
    const id = sizes.length;
    const stack = [s];
    label[s] = id;
    let size = 0;
    while (stack.length) {
      const k = stack.pop();
      size++;
      const j = dyn[k];
      eachNear(src[j * 3], src[j * 3 + 1], src[j * 3 + 2], grid, (m) => { if (label[m] < 0) { label[m] = id; stack.push(m); } });
    }
    sizes.push(size);
  }
  const kept = new Map();
  dyn.forEach((i, k) => {
    if (sizes[label[k]] < Math.max(1, minObject)) return;
    const key = keyOf(cell(src[i * 3]), cell(src[i * 3 + 1]), cell(src[i * 3 + 2]));
    let list = kept.get(key);
    if (!list) kept.set(key, (list = []));
    list.push(k);
  });
  const out = new Uint8Array(end - start);
  if (!kept.size) return out;
  for (let i = start; i < end; i++) {
    let hit = false;
    eachNear(points[i * 3], points[i * 3 + 1], points[i * 3 + 2], kept, () => { hit = true; });
    if (hit) out[i - start] = 1;
  }
  return out;
}

// Scans as they arrive: keeps the range images of the last 2 * window + 1 scans, so scan f can be
// judged once scan f + window has arrived (or at the end, with the neighbours there are).
export class VisibilityStream {
  // lidarToBase: x y z qx qy qz qw of the LiDAR in the base frame the poses are given in (null:
  // the same frame).
  constructor(params = VISIBILITY_DEFAULTS, lidarToBase = null) {
    this.params = params;
    this.lidarToBase = lidarToBase ? rigid(lidarToBase) : null;
    this.scans = new Map();  // frame -> { toScan, image }
  }

  // Scan f: its points (x y z in the map frame, `count` of them from `offset`) and its base pose
  // in the map frame (x y z qx qy qz qw).
  add(f, points, offset, count, pose) {
    let lidar = rigid(pose);
    if (this.lidarToBase) lidar = compose(lidar, this.lidarToBase);
    const toScan = invert(lidar);
    const local = new Float32Array(count * 3);
    const q = [0, 0, 0];
    for (let i = 0; i < count; i++) {
      const p = (offset + i) * 3;
      apply(toScan, points[p], points[p + 1], points[p + 2], q);
      local.set(q, i * 3);
    }
    const world = points.slice(offset * 3, (offset + count) * 3);
    this.scans.set(f, { toScan, image: new RangeImage(local, count, this.params), world });
    for (const g of this.scans.keys()) if (g < f - 2 * this.params.window) this.scans.delete(g);
  }

  // Dynamic flags for points[start .. end) of scan f (x y z in the map frame): the scan's full
  // point cloud is judged and gathered into objects, and the given points (the ones the page keeps
  // of it) are dynamic where they lie on an object.
  judge(f, points, start, end) {
    const own = this.scans.get(f);
    if (!own) return new Uint8Array(end - start);
    const neighbours = [];
    for (let g = f - this.params.window; g <= f + this.params.window; g++) {
      if (g !== f && this.scans.has(g)) neighbours.push(this.scans.get(g));
    }
    const p = this.params;
    if (!(p.objectLink > 0)) return judgePoints(points, start, end, own.toScan, neighbours, p);
    const n = own.world.length / 3;
    const flags = judgePoints(own.world, 0, n, own.toScan, neighbours, { ...p, objectLink: 0 });
    return objectsAround(own.world, 0, flags, points, start, end, p.objectLink, p.minObject);
  }
}
