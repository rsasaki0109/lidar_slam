// Checks the page's Livox CustomMsg reading (docs/demo/rosbag2_reader.js decodeLivoxCustomMsg):
// web/make_test_bag.py writes the same scans as PointCloud2 (test_sqlite3, absolute float64
// "timestamp") and as livox_ros_driver2/msg/CustomMsg (test_livox, uint32 offset_time from the
// header stamp); every point's x, y, z and absolute time must come out identical.
//
//   node web/livox_custommsg_check.js BAGS_DIR
'use strict';
const fs = require('fs'); const path = require('path');
const Rosbag2 = require('../docs/demo/rosbag2_reader.js');
const open = (d) => { const f = fs.readdirSync(d).find((x) => x.endsWith('.db3')); const fd = fs.openSync(path.join(d, f), 'r');
  return Rosbag2.openStorage(Rosbag2.blockCache({ size: fs.fstatSync(fd).size, readAt(o, l) { const b = Buffer.alloc(l); fs.readSync(fd, b, 0, l, o); return new Uint8Array(b.buffer, b.byteOffset, l); } }), f); };
const dir = process.argv[2];
if (!dir) { console.error('usage: node web/livox_custommsg_check.js BAGS_DIR'); process.exit(2); }
const [a, b] = ['test_sqlite3', 'test_livox'].map((n) => open(path.join(dir, n)));
const clouds = (r) => { const t = r.topics.find((x) => Rosbag2.CLOUD_TYPES.includes(x.type)); return [...r.messages([t.id])].map((m) => Rosbag2.decodeCloud(t.type, m.data)); };
const ca = clouds(a), cb = clouds(b);
let maxXyz = 0, maxT = 0, n = 0;
for (let k = 0; k < ca.length; k++) {
  const p = ca[k], q = cb[k];
  const dp = new DataView(p.data.buffer, p.data.byteOffset), dq = new DataView(q.data.buffer, q.data.byteOffset);
  const hdr = BigInt(q.sec) * 1000000000n + BigInt(q.nsec);
  if (p.width !== q.width) throw new Error(`width ${p.width} vs ${q.width}`);
  for (let i = 0; i < p.width; i++, n++) {
    for (let c = 0; c < 3; c++) maxXyz = Math.max(maxXyz, Math.abs(dp.getFloat32(i * p.pointStep + c * 4, true) - dq.getFloat32(i * 20 + 4 + c * 4, true)));
    const absA = dp.getFloat64(i * p.pointStep + 12, true);
    const absB = Number(hdr + BigInt(dq.getUint32(i * 20, true)));
    maxT = Math.max(maxT, Math.abs(absA - absB));
  }
}
console.log(`${ca.length} scans, ${n} points: max xyz diff ${maxXyz}, max time diff ${maxT} ns`);
if (maxXyz !== 0 || maxT !== 0 || !n) process.exit(1);
