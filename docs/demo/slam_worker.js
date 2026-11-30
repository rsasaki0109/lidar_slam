// Runs lidar_slam in the browser: RKO-LIO odometry (slam_web.js, web/build_wasm.sh) and the
// graph_based_slam backend (slam_backend.js, web/build_wasm_backend.sh: loop closure and pose-graph
// optimization), both WebAssembly, on an LSWC2 clip (web/make_clip.py). Streams poses, map points
// and pose-graph updates to the page. Parameters come from params.json and backend_params.json.
/* global importScripts, createSlamModule, createBackendModule */
importScripts('slam_web.js', 'slam_backend.js');

let paused = false;
let speed = 1; // multiple of real time; 0 = as fast as possible

self.onmessage = async (event) => {
  const msg = event.data;
  if (msg.type === 'start') {
    run(msg).catch((e) => self.postMessage({ type: 'error', message: String(e && e.message || e) }));
  }
  if (msg.type === 'pause') paused = msg.paused;
  if (msg.type === 'speed') speed = msg.speed;
};

async function fetchClip(url) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`clip download failed: ${response.status}`);
  const total = Number(response.headers.get('content-length')) || 0;
  const reader = response.body.getReader();
  const chunks = [];
  let received = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    received += value.length;
    self.postMessage({ type: 'download', received, total });
  }
  const gz = new Blob(chunks).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Response(gz).arrayBuffer();
}

function zigzagDeltaDecode(src, n, out, stride, offset) {
  let value = 0;
  for (let i = 0; i < n; i++) {
    const z = src[i];
    value += (z >>> 1) ^ -(z & 1);
    out[i * stride + offset] = value;
  }
}

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

// The events of an LSWC2 clip in time order: { kind: 'imu', sec, nsec, values (Float64Array 6) }
// and { kind: 'scan', sec, nsec, n, xyz (Int16Array, cm), dt (Uint16Array, 2 µs) }.
function* clipEvents(buffer) {
  const dv = new DataView(buffer);
  const magic = new TextDecoder().decode(new Uint8Array(buffer, 0, 5));
  if (magic !== 'LSWC2') throw new Error('not an LSWC2 clip');
  const jsonLen = dv.getUint32(8, true);
  const header = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 12, jsonLen)));
  let off = 12 + jsonLen;
  const imus = [];
  for (let i = 0; i < header.n_imu; i++, off += 56) {
    imus.push({ sec: dv.getInt32(off, true), nsec: dv.getUint32(off + 4, true), off: off + 8 });
  }
  const before = (a, sec, nsec) => a.sec < sec || (a.sec === sec && a.nsec <= nsec);
  const imuEvent = (m) => ({ kind: 'imu', sec: m.sec, nsec: m.nsec, values: new Float64Array(buffer.slice(m.off, m.off + 48)) });
  let nextImu = 0;
  yield { kind: 'header', nScans: header.n_scans, header };
  for (let k = 0; k < header.n_scans; k++) {
    const sec = dv.getInt32(off, true);
    const nsec = dv.getUint32(off + 4, true);
    const n = dv.getUint32(off + 8, true);
    off += 12;
    const xyz = new Int16Array(n * 3);
    const dt = new Uint16Array(n);
    for (let c = 0; c < 3; c++) {
      zigzagDeltaDecode(new Uint16Array(buffer.slice(off, off + n * 2)), n, xyz, 3, c);
      off += n * 2;
    }
    zigzagDeltaDecode(new Uint16Array(buffer.slice(off, off + n * 2)), n, dt, 1, 0);
    off += n * 2;
    while (nextImu < imus.length && before(imus[nextImu], sec, nsec)) yield imuEvent(imus[nextImu++]);
    yield { kind: 'scan', sec, nsec, n, xyz, dt };
  }
  while (nextImu < imus.length) yield imuEvent(imus[nextImu++]);
}

// The pose of a backend call (7 doubles: x y z qx qy qz qw) as a copy.
const pose7 = (B, ptr) => Array.from(B.HEAPF64.subarray(ptr / 8, ptr / 8 + 7));

async function run(msg) {
  const [M, B, buffer, params, backendParams] = await Promise.all([
    createSlamModule(), createBackendModule(), fetchClip(msg.clipUrl),
    fetch(msg.paramsUrl).then((r) => r.text()), fetch(msg.backendParamsUrl).then((r) => r.text())]);
  if (!M.ccall('slam_create', 'number', ['string'], [params])) throw new Error('slam_create failed');
  if (!B.ccall('backend_create', 'number', ['string'], [backendParams])) throw new Error('backend_create failed');
  const useBackend = msg.loopClosure !== false;

  const imuPtr = M._malloc(48);
  let scanCap = 0;
  let xyzPtr = 0;
  let dtPtr = 0;
  const posePtr = B._malloc(7 * 8);
  let pointsCap = 0;
  let pointsPtr = 0;
  let nScans = 0;
  let scan = 0;
  let firstStamp = null;
  let lastStamp = 0;
  const wallStart = performance.now();
  let computeMs = 0;
  let backendMs = 0;

  for (const ev of clipEvents(buffer)) {
    if (ev.kind === 'header') {
      nScans = ev.nScans;
      self.postMessage({ type: 'header', nScans });
      continue;
    }
    if (ev.kind === 'imu') {
      M.HEAPF64.set(ev.values, imuPtr / 8);
      M._slam_add_imu(ev.sec, ev.nsec, imuPtr);
      // A scan's output can come with the IMU samples after it (the driver waits for them).
      if (M._slam_output_count() > 0) takeOutputs(0, lastStamp);
      continue;
    }
    while (paused) await sleep(100);
    const stamp = ev.sec + ev.nsec * 1e-9;
    if (firstStamp === null) firstStamp = stamp;
    if (speed > 0) {
      const due = (stamp - firstStamp) / speed * 1000 - (performance.now() - wallStart);
      if (due > 0) await sleep(due);
    }
    const n = ev.n;
    if (n > scanCap) {
      if (scanCap) { M._free(xyzPtr); M._free(dtPtr); }
      scanCap = n;
      xyzPtr = M._malloc(n * 6);
      dtPtr = M._malloc(n * 2);
    }
    const t0 = performance.now();
    M.HEAPU8.set(new Uint8Array(ev.xyz.buffer, 0, n * 6), xyzPtr);
    M.HEAPU8.set(new Uint8Array(ev.dt.buffer, 0, n * 2), dtPtr);
    M._slam_add_scan(ev.sec, ev.nsec, n, xyzPtr, dtPtr);
    computeMs += performance.now() - t0;
    scan += 1;
    lastStamp = stamp;
    takeOutputs(n, stamp);
  }
  self.postMessage({ type: 'done', computeMs, backendMs });

  // The odometry outputs so far: to the page, and (pose + deskewed scan) to the backend.
  function takeOutputs(scanPoints, stamp) {
    const count = M._slam_output_count();
    const poses = new Float64Array(count * 8);
    const pointCounts = new Uint32Array(count);
    const submapIds = new Int32Array(count);
    let pointTotal = 0;
    for (let i = 0; i < count; i++) pointTotal += M._slam_output_point_count(i);
    const points = new Float32Array(pointTotal * 3);
    const newSubmaps = [];
    let graphChanged = false;
    let p = 0;
    for (let i = 0; i < count; i++) {
      const outPose = M._slam_output_pose(i) / 8;
      poses.set(M.HEAPF64.subarray(outPose, outPose + 8), i * 8);
      const m = M._slam_output_point_count(i);
      const src = M._slam_output_points(i) / 4;
      points.set(M.HEAPF32.subarray(src, src + m * 3), p);
      p += m * 3;
      pointCounts[i] = m;
      if (!useBackend) { submapIds[i] = -1; continue; }
      const b0 = performance.now();
      if (m * 3 > pointsCap) {
        if (pointsCap) B._free(pointsPtr);
        pointsCap = m * 3;
        pointsPtr = B._malloc(pointsCap * 4);
      }
      B.HEAPF32.set(M.HEAPF32.subarray(src, src + m * 3), pointsPtr / 4);
      B.HEAPF64.set(poses.subarray(i * 8 + 1, i * 8 + 8), posePtr / 8);
      const status = B._backend_add_frame(poses[i * 8], posePtr, m, pointsPtr);
      if (status < 0) throw new Error('backend_add_frame failed');
      const submap = B._backend_submap_count() - 1;
      submapIds[i] = submap;
      if (status >= 1) {
        newSubmaps.push({
          id: submap, odometry: pose7(B, B._backend_submap_odometry_pose(submap)),
          optimized: pose7(B, B._backend_submap_optimized_pose(submap)),
        });
      }
      if (status === 2) graphChanged = true;
      backendMs += performance.now() - b0;
    }
    M._slam_clear_outputs();
    self.postMessage({
      type: 'progress', scan, nScans, scanPoints, dataSeconds: stamp - firstStamp, computeMs,
      backendMs, poses, points, pointCounts, submapIds, newSubmaps,
      submaps: useBackend ? B._backend_submap_count() : 0,
    }, [poses.buffer, points.buffer, pointCounts.buffer, submapIds.buffer]);
    if (graphChanged) postGraph(B);
  }
}

// Every submap's odometry and optimized pose and the loop edges, after an optimization.
function postGraph(B) {
  const count = B._backend_submap_count();
  const odometry = new Float64Array(count * 7);
  const optimized = new Float64Array(count * 7);
  for (let i = 0; i < count; i++) {
    odometry.set(pose7(B, B._backend_submap_odometry_pose(i)), i * 7);
    optimized.set(pose7(B, B._backend_submap_optimized_pose(i)), i * 7);
  }
  const loops = new Int32Array(B._backend_loop_count() * 2);
  for (let i = 0; i < loops.length / 2; i++) {
    const pair = B._backend_loop_pair(i) / 4;
    loops[i * 2] = B.HEAP32[pair];
    loops[i * 2 + 1] = B.HEAP32[pair + 1];
  }
  self.postMessage({
    type: 'graph', odometry, optimized, loops, optimizations: B._backend_optimization_count(),
  }, [odometry.buffer, optimized.buffer, loops.buffer]);
}
