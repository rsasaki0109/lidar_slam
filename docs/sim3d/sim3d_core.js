// Copyright 2026 Sasaki
// SPDX-License-Identifier: BSD-2-Clause
//
// A 3D LiDAR SLAM simulator for teaching. A vehicle drives through a scene of buildings,
// trees, parked cars, a ramp and a tunnel; a simulated multi-beam LiDAR (spinning 16 / 32
// rings, or a non-repetitive pattern like a Livox MID-360) scans it while it moves, so the
// scans carry motion distortion; wheel odometry drifts. The SLAM side is a small version of
// lidar_slam's pipeline: deskew by odometry, point-to-plane ICP against a local map of
// keyframes (6-DoF), loop search by registering a keyframe against an old one, and a 4-DoF
// (x, y, z, yaw) pose graph optimized by Gauss-Newton; roll and pitch, observable from
// gravity in a LiDAR-inertial system, are kept from the frontend.
// Plain JavaScript without dependencies: it runs in the page and in Node.js.
(function (root) {
  'use strict';

  const DEG = Math.PI / 180;
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  // ---------- 3x3 matrices (row-major arrays of 9) and SE(3) poses {R, t}
  function mm(A, B) {
    const C = new Array(9);
    for (let r = 0; r < 3; ++r) {
      for (let c = 0; c < 3; ++c) C[3 * r + c] = A[3 * r] * B[c] + A[3 * r + 1] * B[3 + c] + A[3 * r + 2] * B[6 + c];
    }
    return C;
  }
  const mv = (A, v) => [A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2],
    A[6] * v[0] + A[7] * v[1] + A[8] * v[2]];
  const tr = (A) => [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]];
  function rotZ(a) {
    const c = Math.cos(a);
    const s = Math.sin(a);
    return [c, -s, 0, s, c, 0, 0, 0, 1];
  }
  function rotY(a) {
    const c = Math.cos(a);
    const s = Math.sin(a);
    return [c, 0, s, 0, 1, 0, -s, 0, c];
  }
  function rotX(a) {
    const c = Math.cos(a);
    const s = Math.sin(a);
    return [1, 0, 0, 0, c, -s, 0, s, c];
  }
  const ypr = (y, p, r) => mm(rotZ(y), mm(rotY(p), rotX(r)));
  const yawOf = (R) => Math.atan2(R[3], R[0]);
  const pitchOf = (R) => Math.asin(clamp(-R[6], -1, 1));
  const rollOf = (R) => Math.atan2(R[7], R[8]);

  function expSO3(w) {
    const th = Math.hypot(w[0], w[1], w[2]);
    if (th < 1e-12) return [1, -w[2], w[1], w[2], 1, -w[0], -w[1], w[0], 1];
    const kx = w[0] / th;
    const ky = w[1] / th;
    const kz = w[2] / th;
    const s = Math.sin(th);
    const c1 = 1 - Math.cos(th);
    return [
      1 - c1 * (ky * ky + kz * kz), -s * kz + c1 * kx * ky, s * ky + c1 * kx * kz,
      s * kz + c1 * kx * ky, 1 - c1 * (kx * kx + kz * kz), -s * kx + c1 * ky * kz,
      -s * ky + c1 * kx * kz, s * kx + c1 * ky * kz, 1 - c1 * (kx * kx + ky * ky),
    ];
  }
  function logSO3(R) {
    const c = clamp((R[0] + R[4] + R[8] - 1) / 2, -1, 1);
    const th = Math.acos(c);
    const v = [R[7] - R[5], R[2] - R[6], R[3] - R[1]];
    if (th < 1e-9) return [v[0] / 2, v[1] / 2, v[2] / 2];
    const f = th / (2 * Math.sin(th));
    return [f * v[0], f * v[1], f * v[2]];
  }
  function orthonormalize(R) {
    let a = [R[0], R[3], R[6]];
    let b = [R[1], R[4], R[7]];
    const na = Math.hypot(a[0], a[1], a[2]);
    a = a.map((x) => x / na);
    const d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    b = [b[0] - d * a[0], b[1] - d * a[1], b[2] - d * a[2]];
    const nb = Math.hypot(b[0], b[1], b[2]);
    b = b.map((x) => x / nb);
    const c = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    return [a[0], b[0], c[0], a[1], b[1], c[1], a[2], b[2], c[2]];
  }
  const pose = (R, t) => ({ R, t });
  const identity = () => pose([1, 0, 0, 0, 1, 0, 0, 0, 1], [0, 0, 0]);
  const clonePose = (p) => pose(p.R.slice(), p.t.slice());
  function compose(a, b) {
    const t = mv(a.R, b.t);
    return pose(mm(a.R, b.R), [t[0] + a.t[0], t[1] + a.t[1], t[2] + a.t[2]]);
  }
  function inverse(a) {
    const Rt = tr(a.R);
    const t = mv(Rt, a.t);
    return pose(Rt, [-t[0], -t[1], -t[2]]);
  }
  const between = (a, b) => compose(inverse(a), b);
  function interpolate(delta, f) {
    const w = logSO3(delta.R);
    return pose(expSO3([w[0] * f, w[1] * f, w[2] * f]), [delta.t[0] * f, delta.t[1] * f, delta.t[2] * f]);
  }
  const dist3 = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

  // ---------- random numbers (seeded)
  function mulberry32(seed) {
    let a = seed >>> 0;
    return function () {
      a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  function gaussian(rand) {
    let spare = null;
    return function () {
      if (spare !== null) {
        const v = spare;
        spare = null;
        return v;
      }
      let u;
      let v;
      let s;
      do {
        u = rand() * 2 - 1;
        v = rand() * 2 - 1;
        s = u * u + v * v;
      } while (s >= 1 || s === 0);
      const m = Math.sqrt((-2 * Math.log(s)) / s);
      spare = v * m;
      return u * m;
    };
  }

  // ---------- solids: convex polyhedra (boxes, ramps), vertical cylinders, spheres; ground z = 0
  function polySolid(verts, faces, opts) {
    const planes = [];
    for (const f of faces) {
      const a = verts[f[0]];
      const b = verts[f[1]];
      const c = verts[f[2]];
      const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
      const v = [c[0] - b[0], c[1] - b[1], c[2] - b[2]];
      const n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
      const l = Math.hypot(n[0], n[1], n[2]);
      n[0] /= l;
      n[1] /= l;
      n[2] /= l;
      planes.push([n[0], n[1], n[2], n[0] * a[0] + n[1] * a[1] + n[2] * a[2]]);
    }
    let cx = 0;
    let cy = 0;
    let zmin = Infinity;
    let zmax = -Infinity;
    for (const p of verts) {
      cx += p[0] / verts.length;
      cy += p[1] / verts.length;
      zmin = Math.min(zmin, p[2]);
      zmax = Math.max(zmax, p[2]);
    }
    let r = 0;
    for (const p of verts) r = Math.max(r, Math.hypot(p[0] - cx, p[1] - cy));
    return Object.assign({ type: 'poly', verts, faces, planes, cx, cy, r, zmin, zmax, kind: 'building' }, opts);
  }
  function placeVerts(local, cx, cy, yaw) {
    const c = Math.cos(yaw);
    const s = Math.sin(yaw);
    return local.map((p) => [cx + c * p[0] - s * p[1], cy + s * p[0] + c * p[1], p[2]]);
  }
  const BOX_FACES = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
  // A box centred at (cx, cy) on the xy plane, sx by sy, from z0 to z0 + h, turned by yaw.
  function boxSolid(cx, cy, sx, sy, z0, h, yaw, opts) {
    const x = sx / 2;
    const y = sy / 2;
    const local = [[-x, -y, z0], [x, -y, z0], [x, y, z0], [-x, y, z0], [-x, -y, z0 + h], [x, -y, z0 + h],
      [x, y, z0 + h], [-x, y, z0 + h]];
    return polySolid(placeVerts(local, cx, cy, yaw || 0), BOX_FACES, opts);
  }
  // A ramp rising from 0 to h along its local +x over length l, width w.
  function rampSolid(cx, cy, l, w, h, yaw, opts) {
    const x = l / 2;
    const y = w / 2;
    const local = [[-x, -y, 0], [x, -y, 0], [x, y, 0], [-x, y, 0], [x, -y, h], [x, y, h]];
    const faces = [[0, 3, 2, 1], [1, 2, 5, 4], [0, 4, 5, 3], [0, 1, 4], [2, 3, 5]];
    return polySolid(placeVerts(local, cx, cy, yaw || 0), faces, Object.assign({ kind: 'road', drivable: true }, opts));
  }
  const cylSolid = (cx, cy, r, z0, z1, kind) => ({ type: 'cyl', cx, cy, r, z0, z1, zmin: z0, zmax: z1, kind });
  const sphSolid = (cx, cy, cz, r, kind) => ({ type: 'sph', cx, cy, cz, r, zmin: cz - r, zmax: cz + r, kind });

  function rayPoly(s, o, d, best) {
    let tE = -Infinity;
    let tL = best;
    for (const p of s.planes) {
      const den = p[0] * d[0] + p[1] * d[1] + p[2] * d[2];
      const num = p[3] - (p[0] * o[0] + p[1] * o[1] + p[2] * o[2]);
      if (Math.abs(den) < 1e-12) {
        if (num < 0) return Infinity;
        continue;
      }
      const t = num / den;
      if (den < 0) {
        if (t > tE) tE = t;
      } else if (t < tL) {
        tL = t;
      }
      if (tE > tL) return Infinity;
    }
    return tE > 1e-6 ? tE : Infinity;
  }
  function rayCyl(s, o, d, best) {
    let hit = Infinity;
    const ox = o[0] - s.cx;
    const oy = o[1] - s.cy;
    const a = d[0] * d[0] + d[1] * d[1];
    if (a > 1e-12) {
      const b = ox * d[0] + oy * d[1];
      const c = ox * ox + oy * oy - s.r * s.r;
      const disc = b * b - a * c;
      if (disc >= 0) {
        const t = (-b - Math.sqrt(disc)) / a;
        if (t > 1e-6 && t < best) {
          const z = o[2] + t * d[2];
          if (z >= s.z0 && z <= s.z1) hit = t;
        }
      }
    }
    if (d[2] < -1e-9 && o[2] > s.z1) {  // top cap
      const t = (s.z1 - o[2]) / d[2];
      if (t < hit && t < best) {
        const x = ox + t * d[0];
        const y = oy + t * d[1];
        if (x * x + y * y <= s.r * s.r) hit = t;
      }
    }
    return hit;
  }
  function raySph(s, o, d) {
    const ox = o[0] - s.cx;
    const oy = o[1] - s.cy;
    const oz = o[2] - s.cz;
    const b = ox * d[0] + oy * d[1] + oz * d[2];
    const c = ox * ox + oy * oy + oz * oz - s.r * s.r;
    const disc = b * b - c;
    if (disc < 0) return Infinity;
    const t = -b - Math.sqrt(disc);
    return t > 1e-6 ? t : Infinity;
  }
  function raySolid(s, o, d, best) {
    if (s.type === 'poly') return rayPoly(s, o, d, best);
    if (s.type === 'cyl') return rayCyl(s, o, d, best);
    return raySph(s, o, d);
  }

  // Ray casting with the solids sorted into azimuth bins around the sensor, nearest first, so a
  // ray tests only what lies in its direction and stops once nothing closer can remain.
  const NBINS = 720;
  class Caster {
    constructor(solids, origin, maxRange) {
      this.solids = solids;
      this.near = [];
      this.bins = Array.from({ length: NBINS }, () => []);
      this.minD = new Float64Array(solids.length);
      solids.forEach((s, i) => {
        const dx = s.cx - origin[0];
        const dy = s.cy - origin[1];
        const d = Math.hypot(dx, dy);
        const rb = s.r;
        if (d - rb > maxRange) return;
        this.minD[i] = Math.max(0, d - rb);
        if (d <= rb + 0.05) {
          this.near.push(i);
          return;
        }
        const hw = Math.asin(Math.min(1, rb / d)) + 1e-3;
        const az = Math.atan2(dy, dx);
        const b0 = Math.floor(((az - hw + Math.PI) / (2 * Math.PI)) * NBINS);
        const b1 = Math.floor(((az + hw + Math.PI) / (2 * Math.PI)) * NBINS);
        for (let b = b0; b <= b1; ++b) this.bins[((b % NBINS) + NBINS) % NBINS].push(i);
      });
      for (const list of this.bins) list.sort((a, b) => this.minD[a] - this.minD[b]);
    }
    cast(o, d, maxRange) {
      let best = maxRange;
      if (d[2] < -1e-9) {
        const t = -o[2] / d[2];
        if (t > 1e-6 && t < best) best = t;
      }
      for (const i of this.near) {
        const t = raySolid(this.solids[i], o, d, best);
        if (t < best) best = t;
      }
      if (d[0] * d[0] + d[1] * d[1] < 1e-10) return best;
      const b = Math.floor(((Math.atan2(d[1], d[0]) + Math.PI) / (2 * Math.PI)) * NBINS) % NBINS;
      const list = this.bins[b];
      for (let k = 0; k < list.length; ++k) {
        const i = list[k];
        if (this.minD[i] >= best) break;
        const t = raySolid(this.solids[i], o, d, best);
        if (t < best) best = t;
      }
      return best;
    }
  }

  // ---------- sensors: ray directions in the sensor frame and the time of each in the sweep (0..1)
  const SENSORS = {
    spin16: { label: '16-ring spinning (VLP-16-like)', maxRange: 80 },
    spin32: { label: '32-ring spinning', maxRange: 80 },
    rosette: { label: 'Non-repetitive (MID-360-like)', maxRange: 50 },
  };
  function sensorRays(kind, scanIndex) {
    const dirs = [];
    const times = [];
    const push = (az, el, f) => {
      const ce = Math.cos(el);
      dirs.push(ce * Math.cos(az), ce * Math.sin(az), Math.sin(el));
      times.push(f);
    };
    if (kind === 'spin16' || kind === 'spin32') {
      const rings = kind === 'spin16' ? 16 : 32;
      const half = kind === 'spin16' ? 15 : 22.5;
      const cols = kind === 'spin16' ? 900 : 600;
      for (let c = 0; c < cols; ++c) {
        const az = -Math.PI + (c / cols) * 2 * Math.PI;
        for (let r = 0; r < rings; ++r) push(az, (-half + (2 * half * r) / (rings - 1)) * DEG, c / cols);
      }
    } else {
      // A rosette-like pattern that does not repeat between scans: a different set of directions
      // each sweep, covering 360 degrees and -7 to +52 degrees of elevation.
      const n = 12000;
      const g1 = 0.7548776662466927;
      const g2 = 0.5698402909980532;
      const s0 = (scanIndex * n) % 1000003;
      for (let k = 0; k < n; ++k) {
        const u = (0.5 + (s0 + k) * g1) % 1;
        const v = (0.5 + (s0 + k) * g2) % 1;
        const sinLo = Math.sin(-7 * DEG);
        const sinHi = Math.sin(52 * DEG);
        push(-Math.PI + u * 2 * Math.PI, Math.asin(sinLo + v * (sinHi - sinLo)), k / n);
      }
    }
    return { dirs, times };
  }

  // ---------- scenes
  function tree(S, x, y, rand, scale) {
    const k = scale || 1;
    const h = (4 + rand() * 4) * k;
    S.push(cylSolid(x, y, 0.15 + rand() * 0.2, 0, h, 'trunk'));
    S.push(sphSolid(x, y, h + 0.5, (1.6 + rand() * 1.4) * k, 'canopy'));
  }
  function car(S, x, y, yaw, rand) {
    S.push(boxSolid(x, y, 4.4 + rand() * 0.6, 1.8, 0.25, 1.2 + rand() * 0.4, yaw, { kind: 'car' }));
  }
  // Rounds a polygon's corners into a few points, so the autopilot drives curves, not spins.
  function roundedLoop(corners, radius) {
    const out = [];
    const n = corners.length;
    for (let i = 0; i < n; ++i) {
      const p = corners[(i + n - 1) % n];
      const c = corners[i];
      const q = corners[(i + 1) % n];
      const a = Math.atan2(p[1] - c[1], p[0] - c[0]);
      const b = Math.atan2(q[1] - c[1], q[0] - c[0]);
      for (const f of [0, 0.5, 1]) {
        const s = [c[0] + radius * Math.cos(a), c[1] + radius * Math.sin(a)];
        const e = [c[0] + radius * Math.cos(b), c[1] + radius * Math.sin(b)];
        const m = 1 - f;
        // quadratic Bezier through the corner
        out.push([m * m * s[0] + 2 * m * f * c[0] + f * f * e[0], m * m * s[1] + 2 * m * f * c[1] + f * f * e[1]]);
      }
    }
    return out;
  }
  function roadside(S, rand, x0, y0, x1, y1, skip) {
    // Trees, poles and parked cars along a straight road from (x0, y0) to (x1, y1).
    const L = Math.hypot(x1 - x0, y1 - y0);
    const ux = (x1 - x0) / L;
    const uy = (y1 - y0) / L;
    const nx = -uy;
    const ny = ux;
    for (let s = 12; s < L - 12; s += 9 + rand() * 6) {
      const x = x0 + ux * s;
      const y = y0 + uy * s;
      if (skip && skip(x, y)) continue;
      const side = rand() < 0.5 ? 1 : -1;
      const roll = rand();
      if (roll < 0.55) tree(S, x + nx * side * (7 + rand() * 2), y + ny * side * (7 + rand() * 2), rand);
      else if (roll < 0.8) car(S, x + nx * side * 5.2, y + ny * side * 5.2, Math.atan2(uy, ux), rand);
      else S.push(cylSolid(x + nx * side * 6.5, y + ny * side * 6.5, 0.12, 0, 6, 'pole'));
    }
  }

  const SCENES = {
    campus() {
      const S = [];
      const rand = mulberry32(11);
      for (const [x, y, sx, sy, h] of [[26, 22, 22, 14, 12], [56, 20, 18, 12, 22], [90, 22, 24, 16, 8],
        [26, 54, 20, 20, 16], [60, 56, 22, 18, 28], [94, 56, 20, 18, 10]]) {
        S.push(boxSolid(x, y, sx, sy, 0, h, 0));
      }
      for (const [x, y, sx, sy, h, yaw] of [[20, -26, 26, 16, 14, 0], [60, -24, 20, 14, 9, 0.1], [100, -28, 26, 18, 20, 0],
        [24, 108, 24, 18, 18, 0], [100, 106, 30, 16, 12, -0.08], [-28, 20, 16, 26, 10, 0], [-26, 64, 14, 22, 24, 0],
        [148, 24, 16, 24, 16, 0.12], [146, 66, 18, 20, 8, 0]]) {
        S.push(boxSolid(x, y, sx, sy, 0, h, yaw));
      }
      // A raised deck on the north road: up a ramp, across, and down.
      S.push(rampSolid(80, 80, 16, 9, 3, Math.PI));
      S.push(boxSolid(64, 80, 16, 9, 0, 3, 0, { kind: 'road', drivable: true }));
      S.push(rampSolid(48, 80, 16, 9, 3, 0));
      const deck = (x, y) => Math.abs(y - 80) < 10 && x > 34 && x < 94;
      roadside(S, rand, 0, 0, 120, 0);
      roadside(S, rand, 120, 0, 120, 80);
      roadside(S, rand, 120, 80, 0, 80, deck);
      roadside(S, rand, 0, 80, 0, 0);
      return { solids: S, waypoints: roundedLoop([[0, 0], [120, 0], [120, 80], [0, 80]], 8) };
    },
    tunnel() {
      const S = [];
      const rand = mulberry32(5);
      // A 160 m tunnel on the south road: two walls and a roof, nothing else inside.
      S.push(boxSolid(120, -5.75, 160, 0.5, 0, 6.5, 0));
      S.push(boxSolid(120, 5.75, 160, 0.5, 0, 6.5, 0));
      S.push(boxSolid(120, 0, 160, 12, 6, 0.6, 0));
      for (const [x, y, sx, sy, h] of [[20, 26, 22, 16, 14], [70, 28, 30, 14, 10], [130, 26, 26, 18, 18],
        [200, 26, 24, 16, 12], [-26, 30, 14, 22, 9], [266, 20, 14, 26, 15], [60, 80, 30, 14, 12],
        [160, 82, 26, 16, 20], [20, -26, 16, 18, 8], [220, -26, 20, 16, 11]]) {
        S.push(boxSolid(x, y, sx, sy, 0, h, 0));
      }
      const inTunnel = (x, y) => Math.abs(y) < 12 && x > 34 && x < 206;
      roadside(S, rand, 0, 0, 240, 0, inTunnel);
      roadside(S, rand, 240, 0, 240, 52);
      roadside(S, rand, 240, 52, 0, 52);
      roadside(S, rand, 0, 52, 0, 0);
      return { solids: S, waypoints: roundedLoop([[0, 0], [240, 0], [240, 52], [0, 52]], 8) };
    },
    forest() {
      const S = [];
      const rand = mulberry32(21);
      let placed = 0;
      for (let k = 0; k < 2000 && placed < 260; ++k) {
        const x = rand() * 110 - 5;
        const y = rand() * 110 - 5;
        const r = Math.hypot(x - 50, y - 50);
        if (Math.abs(r - 36) < 4.5) continue;
        tree(S, x, y, rand, 1.2);
        ++placed;
      }
      for (let k = 0; k < 18; ++k) {
        const a = rand() * 2 * Math.PI;
        const r = 36 + (rand() < 0.5 ? -1 : 1) * (5.5 + rand() * 4);
        S.push(boxSolid(50 + r * Math.cos(a), 50 + r * Math.sin(a), 1 + rand() * 1.5, 1 + rand() * 1.5, 0,
          0.6 + rand() * 1.2, rand() * 3, { kind: 'rock' }));
      }
      const wps = [];
      for (let k = 0; k < 28; ++k) {
        const a = (k / 28) * 2 * Math.PI - Math.PI / 2;
        wps.push([50 + 36 * Math.cos(a), 50 + 36 * Math.sin(a)]);
      }
      return { solids: S, waypoints: wps };
    },
  };

  // ---------- point clouds
  function voxelDown(pts, size) {
    const cells = new Map();
    for (let k = 0; k < pts.length; k += 3) {
      const key = ((Math.floor(pts[k] / size) + 4096) * 8192 + (Math.floor(pts[k + 1] / size) + 4096)) * 8192 +
        (Math.floor(pts[k + 2] / size) + 4096);
      let c = cells.get(key);
      if (!c) cells.set(key, (c = [0, 0, 0, 0]));
      c[0] += pts[k];
      c[1] += pts[k + 1];
      c[2] += pts[k + 2];
      c[3] += 1;
    }
    const out = new Float64Array(cells.size * 3);
    let i = 0;
    for (const c of cells.values()) {
      out[i++] = c[0] / c[3];
      out[i++] = c[1] / c[3];
      out[i++] = c[2] / c[3];
    }
    return out;
  }

  // At most n points of a flat cloud, evenly strided.
  function thin(pts, n) {
    const count = pts.length / 3;
    if (count <= n) return pts;
    const out = new Float64Array(n * 3);
    for (let i = 0; i < n; ++i) {
      const k = 3 * Math.floor((i * count) / n);
      out[3 * i] = pts[k];
      out[3 * i + 1] = pts[k + 1];
      out[3 * i + 2] = pts[k + 2];
    }
    return out;
  }

  // Eigen decomposition of a symmetric 3x3 matrix [a00, a01, a02, a11, a12, a22] by Jacobi
  // rotations: values ascending, vectors as columns in the same order.
  function eigSym3(m) {
    const A = [[m[0], m[1], m[2]], [m[1], m[3], m[4]], [m[2], m[4], m[5]]];
    const V = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    for (let sweep = 0; sweep < 12; ++sweep) {
      const off = Math.abs(A[0][1]) + Math.abs(A[0][2]) + Math.abs(A[1][2]);
      if (off < 1e-14) break;
      for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
        if (Math.abs(A[p][q]) < 1e-18) continue;
        const theta = (A[q][q] - A[p][p]) / (2 * A[p][q]);
        const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
        const c = 1 / Math.sqrt(t * t + 1);
        const s = t * c;
        for (let k = 0; k < 3; ++k) {
          const akp = A[k][p];
          const akq = A[k][q];
          A[k][p] = c * akp - s * akq;
          A[k][q] = s * akp + c * akq;
        }
        for (let k = 0; k < 3; ++k) {
          const apk = A[p][k];
          const aqk = A[q][k];
          A[p][k] = c * apk - s * aqk;
          A[q][k] = s * apk + c * aqk;
        }
        for (let k = 0; k < 3; ++k) {
          const vkp = V[k][p];
          const vkq = V[k][q];
          V[k][p] = c * vkp - s * vkq;
          V[k][q] = s * vkp + c * vkq;
        }
      }
    }
    const order = [0, 1, 2].sort((a, b) => A[a][a] - A[b][b]);
    return {
      vals: order.map((i) => A[i][i]),
      vecs: order.map((i) => [V[0][i], V[1][i], V[2][i]]),
    };
  }

  const key3 = (ix, iy, iz) => ((ix + 4096) * 8192 + (iy + 4096)) * 8192 + (iz + 4096);
  class Grid3 {
    constructor(cell) {
      this.cell = cell;
      this.cells = new Map();
      this.p = [];
      this.n = [];
    }
    add(x, y, z, nx, ny, nz) {
      const i = this.p.length / 3;
      this.p.push(x, y, z);
      this.n.push(nx, ny, nz);
      const c = this.cell;
      const key = key3(Math.floor(x / c), Math.floor(y / c), Math.floor(z / c));
      let list = this.cells.get(key);
      if (!list) this.cells.set(key, (list = []));
      list.push(i);
    }
    get size() {
      return this.p.length / 3;
    }
    nearest(x, y, z, gate) {
      const c = this.cell;
      const ix = Math.floor(x / c);
      const iy = Math.floor(y / c);
      const iz = Math.floor(z / c);
      const R = Math.ceil(gate / c);
      let best = -1;
      let bd = gate * gate;
      const P = this.p;
      for (let dx = -R; dx <= R; ++dx) {
        for (let dy = -R; dy <= R; ++dy) {
          for (let dz = -R; dz <= R; ++dz) {
            const list = this.cells.get(key3(ix + dx, iy + dy, iz + dz));
            if (!list) continue;
            for (let k = 0; k < list.length; ++k) {
              const i = list[k];
              const ex = P[3 * i] - x;
              const ey = P[3 * i + 1] - y;
              const ez = P[3 * i + 2] - z;
              const d2 = ex * ex + ey * ey + ez * ez;
              if (d2 < bd) {
                bd = d2;
                best = i;
              }
            }
          }
        }
      }
      return best;
    }
  }

  // Map points of a keyframe: a 0.4 m voxel cloud with surface normals from its neighbours
  // within 1 m; points not on a locally flat surface (edges, foliage) are dropped.
  function cloudFeatures(pts) {
    const ds = voxelDown(pts, 0.4);
    const g = new Grid3(1.0);
    for (let k = 0; k < ds.length; k += 3) g.add(ds[k], ds[k + 1], ds[k + 2], 0, 0, 0);
    const outP = [];
    const outN = [];
    for (let k = 0; k < ds.length; k += 3) {
      const x = ds[k];
      const y = ds[k + 1];
      const z = ds[k + 2];
      const ix = Math.floor(x);
      const iy = Math.floor(y);
      const iz = Math.floor(z);
      const nb = [];
      for (let dx = -1; dx <= 1; ++dx) {
        for (let dy = -1; dy <= 1; ++dy) {
          for (let dz = -1; dz <= 1; ++dz) {
            const list = g.cells.get(key3(ix + dx, iy + dy, iz + dz));
            if (!list) continue;
            for (const i of list) {
              const ex = g.p[3 * i] - x;
              const ey = g.p[3 * i + 1] - y;
              const ez = g.p[3 * i + 2] - z;
              if (ex * ex + ey * ey + ez * ez < 1.0) nb.push(i);
            }
          }
        }
      }
      if (nb.length < 6) continue;
      let mx = 0;
      let my = 0;
      let mz = 0;
      for (const i of nb) {
        mx += g.p[3 * i];
        my += g.p[3 * i + 1];
        mz += g.p[3 * i + 2];
      }
      mx /= nb.length;
      my /= nb.length;
      mz /= nb.length;
      const C = [0, 0, 0, 0, 0, 0];
      for (const i of nb) {
        const a = g.p[3 * i] - mx;
        const b = g.p[3 * i + 1] - my;
        const c = g.p[3 * i + 2] - mz;
        C[0] += a * a;
        C[1] += a * b;
        C[2] += a * c;
        C[3] += b * b;
        C[4] += b * c;
        C[5] += c * c;
      }
      const e = eigSym3(C);
      if (e.vals[0] > 0.12 * e.vals[1]) continue;
      let n = e.vecs[0];
      if (n[0] * x + n[1] * y + n[2] * z > 0) n = [-n[0], -n[1], -n[2]];
      outP.push(x, y, z);
      outN.push(n[0], n[1], n[2]);
    }
    return { pts: outP, nrm: outN };
  }

  // The keyframes' points in the world, one per 0.4 m voxel (overlapping keyframes see the
  // same surfaces; the newest keyframe's point is kept).
  function buildMap(kfs, poseOf, cell) {
    const g = new Grid3(cell || 1.0);
    const taken = new Set();
    for (let m = kfs.length - 1; m >= 0; --m) {
      const kf = kfs[m];
      const T = poseOf(kf);
      const R = T.R;
      for (let k = 0; k < kf.pts.length; k += 3) {
        const p = [kf.pts[k], kf.pts[k + 1], kf.pts[k + 2]];
        const w = mv(R, p);
        const n = mv(R, [kf.nrm[k], kf.nrm[k + 1], kf.nrm[k + 2]]);
        const x = w[0] + T.t[0];
        const y = w[1] + T.t[1];
        const z = w[2] + T.t[2];
        const vk = key3(Math.floor(x / 0.4), Math.floor(y / 0.4), Math.floor(z / 0.4));
        if (taken.has(vk)) continue;
        taken.add(vk);
        g.add(x, y, z, n[0], n[1], n[2]);
      }
    }
    return g;
  }

  function solveN(H, g, n) {
    const m = [];
    for (let r = 0; r < n; ++r) m.push(H.slice(r * n, r * n + n).concat([g[r]]));
    for (let c = 0; c < n; ++c) {
      let p = c;
      for (let r = c + 1; r < n; ++r) if (Math.abs(m[r][c]) > Math.abs(m[p][c])) p = r;
      [m[c], m[p]] = [m[p], m[c]];
      if (Math.abs(m[c][c]) < 1e-15) return new Array(n).fill(0);
      for (let r = 0; r < n; ++r) {
        if (r === c) continue;
        const f = m[r][c] / m[c][c];
        if (f === 0) continue;
        for (let k = c; k <= n; ++k) m[r][k] -= f * m[c][k];
      }
    }
    return m.map((row, r) => row[n] / row[r]);
  }

  // Point-to-plane ICP, 6-DoF, Gauss-Newton with Huber weights. src: flat [x, y, z, ...]
  // degeneracyGuard: when the scan barely constrains the translation along some direction
  // (smallest / largest eigenvalue of its translation block below the threshold), the update
  // is not allowed to move along it, and the prediction (odometry) decides there.
  function icp(src, grid, init, gates, itersPerGate, degeneracyGuard) {
    let R = init.R.slice();
    const t = init.t.slice();
    let H = null;
    let inliers = 0;
    let sse = 0;
    let used = 0;
    const P = grid.p;
    const N = grid.n;
    for (const gate of gates) {
      for (let it = 0; it < itersPerGate; ++it) {
        H = new Array(36).fill(0);
        const g = [0, 0, 0, 0, 0, 0];
        inliers = 0;
        sse = 0;
        used = 0;
        const kH = Math.max(0.1, gate * 0.3);
        for (let k = 0; k < src.length; k += 3) {
          const px = src[k];
          const py = src[k + 1];
          const pz = src[k + 2];
          const ax = R[0] * px + R[1] * py + R[2] * pz;
          const ay = R[3] * px + R[4] * py + R[5] * pz;
          const az = R[6] * px + R[7] * py + R[8] * pz;
          const wx = ax + t[0];
          const wy = ay + t[1];
          const wz = az + t[2];
          const q = grid.nearest(wx, wy, wz, gate);
          if (q < 0) continue;
          const nx = N[3 * q];
          const ny = N[3 * q + 1];
          const nz = N[3 * q + 2];
          const dx = wx - P[3 * q];
          const dy = wy - P[3 * q + 1];
          const dz = wz - P[3 * q + 2];
          const r = nx * dx + ny * dy + nz * dz;
          const J = [nx, ny, nz, ay * nz - az * ny, az * nx - ax * nz, ax * ny - ay * nx];
          const w = Math.abs(r) < kH ? 1 : kH / Math.abs(r);
          for (let a = 0; a < 6; ++a) {
            g[a] -= w * J[a] * r;
            for (let b = a; b < 6; ++b) H[6 * a + b] += w * J[a] * J[b];
          }
          ++used;
          if (Math.abs(r) < 0.15 && dx * dx + dy * dy + dz * dz < 0.36) {
            ++inliers;
            sse += r * r;
          }
        }
        for (let a = 0; a < 6; ++a) for (let b = 0; b < a; ++b) H[6 * a + b] = H[6 * b + a];
        if (used < 20) break;
        const lambda = 1e-6 * (H[0] + H[7] + H[14] + H[21] + H[28] + H[35]) + 1e-9;
        const Hd = H.slice();
        for (let a = 0; a < 6; ++a) Hd[7 * a] += lambda;
        if (degeneracyGuard) {
          const e = eigSym3([H[0], H[1], H[2], H[7], H[8], H[14]]);
          if (e.vals[0] < degeneracyGuard * e.vals[2]) {
            const v = e.vecs[0];
            const big = 1e3 * e.vals[2];
            for (let a = 0; a < 3; ++a) for (let b = 0; b < 3; ++b) Hd[6 * a + b] += big * v[a] * v[b];
          }
        }
        const dx = solveN(Hd, g, 6);
        t[0] += dx[0];
        t[1] += dx[1];
        t[2] += dx[2];
        R = mm(expSO3([dx[3], dx[4], dx[5]]), R);
        if (Math.abs(dx[0]) + Math.abs(dx[1]) + Math.abs(dx[2]) < 1e-4 &&
          Math.abs(dx[3]) + Math.abs(dx[4]) + Math.abs(dx[5]) < 1e-5) {
          break;
        }
      }
    }
    let degeneracy = 0;
    let weakAxis = [1, 0, 0];
    if (H) {
      const e = eigSym3([H[0], H[1], H[2], H[7], H[8], H[14]]);
      degeneracy = e.vals[2] > 0 ? Math.max(0, e.vals[0]) / e.vals[2] : 0;
      weakAxis = e.vecs[0];
    }
    const total = src.length / 3;
    return {
      pose: pose(orthonormalize(R), t),
      fitness: total ? inliers / total : 0,
      rmse: inliers ? Math.sqrt(sse / inliers) : Infinity,
      degeneracy,
      weakAxis,
      used,
    };
  }

  // ---------- 4-DoF pose graph (x, y, z, yaw): Gauss-Newton, block-Jacobi PCG
  function optimizePoseGraph(nodes, edges, opts) {
    const N = nodes.length;
    const B = 4;
    const BB = 16;
    const maxIters = (opts && opts.iterations) || 8;
    for (let it = 0; it < maxIters; ++it) {
      const D = new Float64Array(BB * N);
      const b = new Float64Array(B * N);
      const offMap = new Map();
      for (const e of edges) {
        const xi = nodes[e.i];
        const xj = nodes[e.j];
        const z = e.z;
        const ci = Math.cos(xi[3]);
        const si = Math.sin(xi[3]);
        const cz = Math.cos(z[3]);
        const sz = Math.sin(z[3]);
        const dx = xj[0] - xi[0];
        const dy = xj[1] - xi[1];
        const rx = ci * dx + si * dy;
        const ry = -si * dx + ci * dy;
        const ux = rx - z[0];
        const uy = ry - z[1];
        const err = [cz * ux + sz * uy, -sz * ux + cz * uy, xj[2] - xi[2] - z[2], wrap(xj[3] - xi[3] - z[3])];
        const cc = Math.cos(xi[3] + z[3]);
        const ss = Math.sin(xi[3] + z[3]);
        // rows: error x, y, z, yaw; columns: node x, y, z, yaw
        const A = [-cc, -ss, 0, cz * ry - sz * rx, ss, -cc, 0, -sz * ry - cz * rx, 0, 0, -1, 0, 0, 0, 0, -1];
        const Bm = [cc, ss, 0, 0, -ss, cc, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
        const w = e.info;
        for (const [n, J] of [[e.i, A], [e.j, Bm]]) {
          for (let r = 0; r < B; ++r) {
            let acc = 0;
            for (let k = 0; k < B; ++k) acc += J[k * B + r] * w[k] * err[k];
            b[B * n + r] += acc;
            for (let c = 0; c < B; ++c) {
              let h = 0;
              for (let k = 0; k < B; ++k) h += J[k * B + r] * w[k] * J[k * B + c];
              D[BB * n + B * r + c] += h;
            }
          }
        }
        const [lo, Jl, hi, Jh] = e.i < e.j ? [e.i, A, e.j, Bm] : [e.j, Bm, e.i, A];
        const key = lo * N + hi;
        let M = offMap.get(key);
        if (!M) offMap.set(key, (M = { a: lo, c: hi, m: new Float64Array(BB) }));
        for (let r = 0; r < B; ++r) {
          for (let c = 0; c < B; ++c) {
            let h = 0;
            for (let k = 0; k < B; ++k) h += Jl[k * B + r] * w[k] * Jh[k * B + c];
            M.m[B * r + c] += h;
          }
        }
      }
      for (let r = 0; r < B; ++r) D[B * r + r] += 1e8;  // anchor the first node
      const off = Array.from(offMap.values());
      const Pinv = [];
      for (let n = 0; n < N; ++n) {
        const blk = Array.from(D.subarray(BB * n, BB * n + BB));
        const inv = [];
        for (let c = 0; c < B; ++c) {
          const ecol = [0, 0, 0, 0];
          ecol[c] = 1;
          inv.push(solveN(blk, ecol, B));
        }
        // inv[c] is column c; store row-major
        const M = new Float64Array(BB);
        for (let r = 0; r < B; ++r) for (let c = 0; c < B; ++c) M[B * r + c] = inv[c][r];
        Pinv.push(M);
      }
      const M3 = B * N;
      const matvec = (x, y) => {
        for (let n = 0; n < N; ++n) {
          for (let r = 0; r < B; ++r) {
            let acc = 0;
            for (let c = 0; c < B; ++c) acc += D[BB * n + B * r + c] * x[B * n + c];
            y[B * n + r] = acc;
          }
        }
        for (const { a, c, m } of off) {
          for (let r = 0; r < B; ++r) {
            let ya = 0;
            let yc = 0;
            for (let k = 0; k < B; ++k) {
              ya += m[B * r + k] * x[B * c + k];
              yc += m[B * k + r] * x[B * a + k];
            }
            y[B * a + r] += ya;
            y[B * c + r] += yc;
          }
        }
      };
      const precond = (r, z) => {
        for (let n = 0; n < N; ++n) {
          const P = Pinv[n];
          for (let i = 0; i < B; ++i) {
            let acc = 0;
            for (let k = 0; k < B; ++k) acc += P[B * i + k] * r[B * n + k];
            z[B * n + i] = acc;
          }
        }
      };
      const dxv = new Float64Array(M3);
      const r = new Float64Array(M3);
      for (let k = 0; k < M3; ++k) r[k] = -b[k];
      const z = new Float64Array(M3);
      precond(r, z);
      const p = Float64Array.from(z);
      const Ap = new Float64Array(M3);
      let rz = 0;
      let bn = 0;
      for (let k = 0; k < M3; ++k) {
        rz += r[k] * z[k];
        bn += r[k] * r[k];
      }
      const tol = 1e-20 * Math.max(bn, 1e-30);
      const maxCg = Math.max(200, 4 * N);
      for (let k = 0; k < maxCg; ++k) {
        matvec(p, Ap);
        let pAp = 0;
        for (let q = 0; q < M3; ++q) pAp += p[q] * Ap[q];
        if (pAp <= 0) break;
        const alpha = rz / pAp;
        let rr = 0;
        for (let q = 0; q < M3; ++q) {
          dxv[q] += alpha * p[q];
          r[q] -= alpha * Ap[q];
          rr += r[q] * r[q];
        }
        if (rr < tol) break;
        precond(r, z);
        let rzNew = 0;
        for (let q = 0; q < M3; ++q) rzNew += r[q] * z[q];
        const beta = rzNew / rz;
        rz = rzNew;
        for (let q = 0; q < M3; ++q) p[q] = z[q] + beta * p[q];
      }
      let maxStep = 0;
      for (let n = 0; n < N; ++n) {
        for (let c = 0; c < B; ++c) {
          nodes[n][c] += dxv[B * n + c];
          maxStep = Math.max(maxStep, Math.abs(dxv[B * n + c]));
        }
        nodes[n][3] = wrap(nodes[n][3]);
      }
      if (maxStep < 1e-4) break;
    }
  }
  const node4 = (T) => [T.t[0], T.t[1], T.t[2], yawOf(T.R)];
  function relative4(a, b) {
    const ya = yawOf(a.R);
    const c = Math.cos(ya);
    const s = Math.sin(ya);
    const dx = b.t[0] - a.t[0];
    const dy = b.t[1] - a.t[1];
    return [c * dx + s * dy, -s * dx + c * dy, b.t[2] - a.t[2], wrap(yawOf(b.R) - ya)];
  }

  // ---------- the simulator
  const DEFAULTS = {
    seed: 1,
    dt: 0.1,  // 10 Hz sweeps
    speed: 6,  // m/s, autopilot
    sensor: 'spin16',
    maxRange: 80,
    rangeNoise: 0.02,
    mountHeight: 1.9,
    distortion: true,  // points are measured during the sweep, while the vehicle moves
    deskew: true,  // SLAM undistorts them with the odometry
    transNoise: 0.02,  // odometry: fraction of distance (1 sigma)
    rotNoise: 0.1 * DEG,  // odometry: rad per metre (1 sigma)
    yawBias: 0.05 * DEG,  // odometry: systematic yaw drift, rad per metre
    tiltNoise: 0.02 * DEG,  // odometry: roll / pitch noise, rad per metre
    gravity: true,  // an IMU's gravity direction fixes roll and pitch (as in LiDAR-inertial odometry)
    gravityNoise: 0.05 * DEG,  // its error (1 sigma)
    icp: true,
    degeneracyAware: true,
    loops: true,
    loopRadius: 12,
    kfDist: 2.5,
    kfAngle: 15 * DEG,
    localKfs: 10,
    vehicleRadius: 1.1,
  };

  class Simulator {
    constructor(params) {
      this.p = Object.assign({}, DEFAULTS, params || {});
      this.world = { solids: [], waypoints: [] };
      this.reset();
    }

    loadScene(name) {
      const w = SCENES[name]();
      this.world = { solids: w.solids, waypoints: w.waypoints, name };
      this.reset();
    }

    // Height of the drivable surface under (x, y), looking down from zFrom.
    groundAt(x, y, zFrom) {
      let h = 0;
      for (const s of this.world.solids) {
        if (!s.drivable || Math.hypot(s.cx - x, s.cy - y) > s.r + 0.1) continue;
        const t = rayPoly(s, [x, y, zFrom], [0, 0, -1], Infinity);
        if (t < Infinity) h = Math.max(h, zFrom - t);
      }
      return h;
    }

    bodyPose(x, y, yaw, zRef) {
      const zFrom = zRef + 0.8;
      const c = Math.cos(yaw);
      const s = Math.sin(yaw);
      const hf = this.groundAt(x + 1.4 * c, y + 1.4 * s, zFrom);
      const hb = this.groundAt(x - 1.4 * c, y - 1.4 * s, zFrom);
      const hl = this.groundAt(x - 0.9 * s, y + 0.9 * c, zFrom);
      const hr = this.groundAt(x + 0.9 * s, y - 0.9 * c, zFrom);
      const z = (hf + hb + hl + hr) / 4;
      const pitch = -Math.atan2(hf - hb, 2.8);
      const roll = Math.atan2(hl - hr, 1.8);
      return pose(ypr(yaw, pitch, roll), [x, y, z]);
    }

    sensorPose(body) {
      return compose(body, pose([1, 0, 0, 0, 1, 0, 0, 0, 1], [0, 0, this.p.mountHeight]));
    }

    startState() {
      const wp = this.world.waypoints;
      if (wp.length >= 2) return [wp[0][0], wp[0][1], Math.atan2(wp[1][1] - wp[0][1], wp[1][0] - wp[0][0])];
      return [0, 0, 0];
    }

    reset() {
      this.rand = mulberry32(this.p.seed);
      this.gauss = gaussian(this.rand);
      const [x, y, yaw] = this.startState();
      this.planar = [x, y, yaw];
      this.body = this.bodyPose(x, y, yaw, 0);
      this.gt = this.sensorPose(this.body);
      this.odom = clonePose(this.gt);
      this.est = clonePose(this.gt);
      this.time = 0;
      this.distance = 0;
      this.wpIdx = 1;
      this.scanIndex = 0;
      this.kfs = [];
      this.edges = [];
      this.loops = [];
      this.loopTries = 0;
      this.lastLoopKf = -1000;
      this.gtTraj = [this.gt.t.slice()];
      this.odomTraj = [this.odom.t.slice()];
      this.scanWorld = null;
      this.scanCount = 0;
      this.localMap = null;
      this.degeneracy = 1;
      this.weakAxis = [1, 0, 0];
      this.fitness = 0;
      this.pendingSlip = 0;
      this.version = 0;
      this.graphVersion = 0;  // bumps when the pose graph moves keyframes
      this.stuck = false;
      this.stepMs = 0;
      this.lastOptMs = 0;
    }

    slip(yaw) {
      this.pendingSlip += yaw;
    }

    autopilot() {
      const wp = this.world.waypoints;
      if (wp.length < 2) return { v: 0, w: 0 };
      const [x, y, yaw] = this.planar;
      let t = wp[this.wpIdx % wp.length];
      if (Math.hypot(t[0] - x, t[1] - y) < 3) {
        this.wpIdx += 1;
        t = wp[this.wpIdx % wp.length];
      }
      const err = wrap(Math.atan2(t[1] - y, t[0] - x) - yaw);
      return { v: this.p.speed * Math.max(0.15, Math.cos(err)) ** 2, w: clamp(1.8 * err, -0.8, 0.8) };
    }

    blocked(x, y, z) {
      const r = this.p.vehicleRadius;
      for (const s of this.world.solids) {
        if (Math.hypot(s.cx - x, s.cy - y) > s.r + r + 0.5) continue;
        if (s.drivable) {
          if (this.groundAt(x, y, 1000) > z + 0.8) return true;
          continue;
        }
        if (s.zmax < z + 0.3 || s.zmin > z + 2.0) continue;
        if (s.type === 'cyl' && Math.hypot(s.cx - x, s.cy - y) < s.r + r) return true;
        if (s.type === 'sph' && s.zmin < z + 2 && Math.hypot(s.cx - x, s.cy - y) < r) return true;
        if (s.type === 'poly') {
          let inside = true;
          for (const p of s.planes) {
            if (Math.abs(p[2]) > 0.9) continue;
            if (p[0] * x + p[1] * y + p[2] * (z + 1) - p[3] > r) {
              inside = false;
              break;
            }
          }
          if (inside) return true;
        }
      }
      return false;
    }

    // The scan as the sensor reports it: points in the sensor frame at each point's own time,
    // and the time of each in the sweep. The world points are kept for drawing.
    simulateScan(prevGt, gt) {
      const p = this.p;
      const { dirs, times } = sensorRays(p.sensor, this.scanIndex++);
      const caster = new Caster(this.world.solids, gt.t, p.maxRange);
      const delta = between(prevGt, gt);
      const n = times.length;
      const local = [];
      const ftime = [];
      const world = [];
      let lastF = -1;
      let Tf = gt;
      for (let k = 0; k < n; ++k) {
        const f = p.distortion ? times[k] : 1;
        if (f !== lastF) {
          Tf = p.distortion ? compose(prevGt, interpolate(delta, f)) : gt;
          lastF = f;
        }
        const dl = [dirs[3 * k], dirs[3 * k + 1], dirs[3 * k + 2]];
        const dw = mv(Tf.R, dl);
        const r = caster.cast(Tf.t, dw, p.maxRange);
        if (r >= p.maxRange) continue;
        const rn = r + this.gauss() * p.rangeNoise;
        local.push(dl[0] * rn, dl[1] * rn, dl[2] * rn);
        ftime.push(f);
        world.push(Tf.t[0] + dw[0] * r, Tf.t[1] + dw[1] * r, Tf.t[2] + dw[2] * r);
      }
      return { local, ftime, world };
    }

    // Points in the frame of the sweep's end: as received (distorted) or undistorted with the
    // odometry's motion over the sweep.
    scanCloud(scan, odomDelta) {
      const out = new Float64Array(scan.local.length);
      const useDeskew = this.p.deskew;
      const invDelta = inverse(odomDelta);
      let lastF = -1;
      let T = identity();
      for (let k = 0, i = 0; k < scan.local.length; k += 3, ++i) {
        const f = scan.ftime[i];
        if (useDeskew && f !== lastF) {
          T = compose(invDelta, interpolate(odomDelta, f));
          lastF = f;
        }
        const pl = [scan.local[k], scan.local[k + 1], scan.local[k + 2]];
        const q = useDeskew ? mv(T.R, pl) : pl;
        out[k] = q[0] + (useDeskew ? T.t[0] : 0);
        out[k + 1] = q[1] + (useDeskew ? T.t[1] : 0);
        out[k + 2] = q[2] + (useDeskew ? T.t[2] : 0);
      }
      return out;
    }

    // One sweep. control: {v, w} for manual driving, or null for the autopilot.
    step(control) {
      const t0 = Date.now();
      const p = this.p;
      const dt = p.dt;
      const u = control || this.autopilot();
      // Ground truth: planar motion on an arc, height and tilt from the surface underneath.
      const [x, y, yaw] = this.planar;
      const th = u.w * dt;
      let nx = x;
      let ny = y;
      if (Math.abs(u.w) < 1e-9) {
        nx = x + u.v * dt * Math.cos(yaw);
        ny = y + u.v * dt * Math.sin(yaw);
      } else {
        nx = x + (u.v / u.w) * (Math.sin(yaw + th) - Math.sin(yaw));
        ny = y - (u.v / u.w) * (Math.cos(yaw + th) - Math.cos(yaw));
      }
      this.stuck = false;
      if (this.blocked(nx, ny, this.body.t[2])) {
        nx = x;
        ny = y;
        this.stuck = true;
      }
      this.planar = [nx, ny, wrap(yaw + th)];
      const prevGt = this.gt;
      this.body = this.bodyPose(nx, ny, this.planar[2], this.body.t[2]);
      this.gt = this.sensorPose(this.body);
      const d = between(prevGt, this.gt);
      const dl = Math.hypot(d.t[0], d.t[1], d.t[2]);
      this.distance += dl;
      this.time += dt;
      // Wheel odometry with an attitude reference: drifts in distance and heading.
      const g = this.gauss;
      const dyaw = g() * (p.rotNoise * dl + 0.01 * Math.abs(yawOf(d.R))) + p.yawBias * dl + this.pendingSlip;
      this.pendingSlip = 0;
      const noiseR = expSO3([g() * p.tiltNoise * dl, g() * p.tiltNoise * dl, dyaw]);
      const odomDelta = pose(mm(d.R, noiseR), [
        d.t[0] * (1 + g() * p.transNoise),
        d.t[1] + g() * p.transNoise * 0.3 * dl,
        d.t[2] + g() * p.transNoise * 0.3 * dl,
      ]);
      this.odom = compose(this.odom, odomDelta);
      // Gravity measured by the IMU: absolute roll and pitch, no drift.
      const gravityRoll = rollOf(this.gt.R) + g() * p.gravityNoise;
      const gravityPitch = pitchOf(this.gt.R) + g() * p.gravityNoise;
      const level = (T) => (p.gravity ? pose(ypr(yawOf(T.R), gravityPitch, gravityRoll), T.t) : T);
      this.odom = level(this.odom);
      // The sweep, and what the SLAM makes of it.
      const scan = this.simulateScan(prevGt, this.gt);
      this.scanWorld = scan.world;
      this.scanCount = scan.ftime.length;
      const cloud = this.scanCloud(scan, odomDelta);
      const src = thin(voxelDown(cloud, 1.0), 1200);
      const pred = level(compose(this.est, odomDelta));
      let usedIcp = false;
      if (p.icp && this.localMap && this.localMap.size > 100 && src.length > 60) {
        const res = icp(src, this.localMap, pred, [1.0, 0.5], 6, p.degeneracyAware ? 0.03 : 0);
        this.degeneracy = res.degeneracy;
        this.weakAxis = res.weakAxis;
        this.fitness = res.fitness;
        if (res.fitness > 0.2 && dist3(res.pose.t, pred.t) < 2.0) {
          this.est = level(res.pose);
          usedIcp = true;
        } else {
          this.est = pred;
        }
      } else {
        this.est = pred;
        if (!p.icp) this.degeneracy = 1;
      }
      const lastG = this.gtTraj[this.gtTraj.length - 1];
      if (dist3(lastG, this.gt.t) > 0.5) {
        this.gtTraj.push(this.gt.t.slice());
        this.odomTraj.push(this.odom.t.slice());
      }
      const last = this.kfs[this.kfs.length - 1];
      if (!last || dist3(this.est.t, last.pose.t) > p.kfDist ||
        Math.abs(wrap(yawOf(this.est.R) - yawOf(last.pose.R))) > p.kfAngle) {
        this.addKeyframe(cloud, src, usedIcp);
      }
      this.stepMs = Date.now() - t0;
    }

    addKeyframe(cloud, src, usedIcp) {
      const f = cloudFeatures(cloud);
      const kf = {
        id: this.kfs.length,
        pose: clonePose(this.est),
        odom: clonePose(this.odom),
        gt: clonePose(this.gt),
        pts: f.pts,
        nrm: f.nrm,
        src: Array.from(src),
        dist: this.distance,
      };
      const prev = this.kfs[this.kfs.length - 1];
      this.kfs.push(kf);
      if (prev) {
        const info = usedIcp ? [400, 400, 400, 1 / (0.3 * DEG) ** 2] : [100, 100, 100, 1 / (1 * DEG) ** 2];
        this.edges.push({ i: prev.id, j: kf.id, z: relative4(prev.pose, kf.pose), info, loop: false });
      }
      if (this.p.loops) this.detectLoop(kf);
      this.rebuildLocalMap();
      this.version += 1;
    }

    rebuildLocalMap() {
      const from = Math.max(0, this.kfs.length - this.p.localKfs);
      this.localMap = buildMap(this.kfs.slice(from), (k) => k.pose, 1.0);
    }

    detectLoop(kf) {
      if (kf.id - this.lastLoopKf < 3) return;
      let best = null;
      let bestD = this.p.loopRadius;
      for (const old of this.kfs) {
        if (kf.dist - old.dist < 40) break;
        const d = dist3(old.pose.t, kf.pose.t);
        if (d < bestD) {
          bestD = d;
          best = old;
        }
      }
      if (!best) return;
      this.loopTries += 1;
      const near = this.kfs.slice(Math.max(0, best.id - 4), best.id + 5).filter((k) => kf.dist - k.dist >= 40);
      const fine = buildMap(near, (k) => k.pose, 1.0);
      if (fine.size < 200) return;
      const coarse = buildMap(near, (k) => k.pose, 2.0);
      // Coarse: a few hundred points, headings up to 25 degrees off; then refine the best.
      const few = [];
      const stride = Math.max(1, Math.floor(kf.src.length / 3 / 400));
      for (let k = 0; k < kf.src.length; k += 3 * stride) few.push(kf.src[k], kf.src[k + 1], kf.src[k + 2]);
      let pick = null;
      for (const dyaw of [0, 5, -5, 10, -10, 15, -15, 20, -20, 25, -25]) {
        const init = pose(mm(rotZ(dyaw * DEG), kf.pose.R), kf.pose.t.slice());
        const r = icp(few, coarse, init, [4.0, 2.0], 5);
        if (!pick || r.fitness > pick.fitness) pick = r;
        if (r.fitness > 0.45) break;
      }
      const res = icp(kf.src, fine, pick.pose, [1.0, 0.5, 0.3], 6);
      const shift = dist3(res.pose.t, kf.pose.t);
      const turn = Math.abs(wrap(yawOf(res.pose.R) - yawOf(kf.pose.R)));
      if (res.fitness < 0.3 || res.rmse > 0.06 || res.degeneracy < 0.03 || shift > this.p.loopRadius ||
        turn > 30 * DEG) {
        return;
      }
      this.edges.push({ i: best.id, j: kf.id, z: relative4(best.pose, res.pose),
        info: [400, 400, 400, 1 / (0.3 * DEG) ** 2], loop: true });
      this.loops.push({ i: best.id, j: kf.id });
      this.lastLoopKf = kf.id;
      this.optimize();
    }

    optimize() {
      const t0 = Date.now();
      const lastKf = this.kfs[this.kfs.length - 1];
      const rel = between(lastKf.pose, this.est);
      const nodes = this.kfs.map((k) => node4(k.pose));
      optimizePoseGraph(nodes, this.edges, { iterations: 10 });
      this.kfs.forEach((k, n) => {
        const dyaw = nodes[n][3] - yawOf(k.pose.R);
        k.pose = pose(orthonormalize(mm(rotZ(dyaw), k.pose.R)), [nodes[n][0], nodes[n][1], nodes[n][2]]);
      });
      this.est = compose(lastKf.pose, rel);
      this.lastOptMs = Date.now() - t0;
      this.version += 1;
      this.graphVersion += 1;
    }

    // Root-mean-square position error: SLAM over its keyframes, odometry along the whole drive.
    errors() {
      let es = 0;
      for (const k of this.kfs) es += dist3(k.pose.t, k.gt.t) ** 2;
      let eo = 0;
      for (let i = 0; i < this.gtTraj.length; ++i) eo += dist3(this.odomTraj[i], this.gtTraj[i]) ** 2;
      return {
        slam: Math.sqrt(es / Math.max(1, this.kfs.length)),
        odom: Math.sqrt(eo / Math.max(1, this.gtTraj.length)),
      };
    }
  }

  const api = {
    DEG,
    SCENES,
    SENSORS,
    DEFAULTS,
    Simulator,
    compose,
    inverse,
    between,
    yawOf,
    pitchOf,
    rollOf,
    ypr,
    expSO3,
    logSO3,
    relative4,
    icp,
    buildMap,
    cloudFeatures,
    voxelDown,
    eigSym3,
    optimizePoseGraph,
    sensorRays,
    Caster,
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.LidarSim3D = api;
})(typeof globalThis !== 'undefined' ? globalThis : this);
