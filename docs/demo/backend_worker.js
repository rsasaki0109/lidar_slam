// The graph_based_slam backend (slam_backend.js, web/build_wasm_backend.sh: submaps, loop closure,
// pose-graph optimization) in a worker of its own, so it runs in parallel with the odometry in
// slam_worker.js. The odometry worker sends every output frame (time, pose, deskewed points in
// the odometry frame) over a MessagePort, in order; this worker hands them to the backend one by one
// exactly as a single worker would, so the results are the same, and acknowledges each frame so the
// odometry stays at most a bounded number of frames ahead. To the page it reports each frame's
// submap, new submaps and, after an optimization, the whole graph.
//
//   page -> { type: 'start', port, backendParamsUrl | backendParams }
//   port <- { type: 'frames', frames: [{ time, pose (Float64Array 7), points (Float32Array) }] } ...
//           { type: 'end' }
//   port -> { type: 'ack', processed }
//   page <- { type: 'frames', first, submapIds, newSubmaps, submaps, time, backendMs },
//           { type: 'graph', ... }, { type: 'backend-done', backendMs }, { type: 'error', message }
/* global importScripts, createBackendModule */
importScripts('slam_backend.js');

// The pose of a backend call (7 doubles: x y z qx qy qz qw) as a copy.
const pose7 = (B, ptr) => Array.from(B.HEAPF64.subarray(ptr / 8, ptr / 8 + 7));

self.onmessage = (event) => {
  if (event.data.type === 'start') start(event.data).catch(fail);
};
function fail(e) {
  self.postMessage({ type: 'error', message: String(e && e.message || e), code: e && e.code });
}

async function start(msg) {
  const [B, params] = await Promise.all([createBackendModule(),
    msg.backendParams || fetch(msg.backendParamsUrl).then((r) => r.text())]);
  if (!B.ccall('backend_create', 'number', ['string'], [params])) throw new Error('backend_create failed');
  const posePtr = B._malloc(7 * 8);
  let pointsCap = 0;
  let pointsPtr = 0;
  let processed = 0;
  let backendMs = 0;
  const port = msg.port;
  port.onmessage = (e) => {
    try {
      const m = e.data;
      if (m.type === 'end') {
        self.postMessage({ type: 'backend-done', backendMs });
        return;
      }
      const submapIds = new Int32Array(m.frames.length);
      let newSubmaps = [];
      let reported = 0;  // frames of this batch already reported to the page
      const report = (upTo, time) => {
        self.postMessage({
          type: 'frames', first: processed - (upTo - reported), submapIds: submapIds.slice(reported, upTo),
          newSubmaps, submaps: B._backend_submap_count(), time, backendMs,
        });
        reported = upTo;
        newSubmaps = [];
      };
      m.frames.forEach((f, k) => {
        const b0 = performance.now();
        const n = f.points.length / 3;
        if (f.points.length > pointsCap) {
          if (pointsCap) B._free(pointsPtr);
          pointsCap = f.points.length;
          pointsPtr = B._malloc(pointsCap * 4);
        }
        B.HEAPF32.set(f.points, pointsPtr / 4);
        B.HEAPF64.set(f.pose, posePtr / 8);
        const status = B._backend_add_frame(f.time, posePtr, n, pointsPtr);
        if (status < 0) throw new Error('backend_add_frame failed');
        const submap = B._backend_submap_count() - 1;
        submapIds[k] = submap;
        if (status >= 1) {
          newSubmaps.push({
            id: submap, odometry: pose7(B, B._backend_submap_odometry_pose(submap)),
            optimized: pose7(B, B._backend_submap_optimized_pose(submap)),
          });
        }
        backendMs += performance.now() - b0;
        processed += 1;
        // An optimization moves every submap: report the frames so far, then the new graph.
        if (status === 2 || k === m.frames.length - 1) report(k + 1, f.time);
        if (status === 2) postGraph(B);
      });
      port.postMessage({ type: 'ack', processed });
    } catch (err) {
      fail(err);
    }
  };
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
