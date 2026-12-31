#!/usr/bin/env bash
# Build a holdout store of the alignment check: persistence/chain.sh for the days of BENCH/jobsX.txt
# (DAY FROM_UTIME TO_UTIME, in order), bags in X/bags, into stores/X. usage: chain.sh BENCH_DIR X
# A session that finds no anchor is reported, not fatal: it is not part of the map.
set -u
R=$(cd "$(dirname "$0")/../../../../.." && pwd)
cd "$1"
X=$2
P=venv/bin/python
O="--odometry-params $R/bench_report/data/long_term_2026-11/rko_lio_nclt.yaml --backend-params $R/ros/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
flags=""
for day in $(cut -d' ' -f1 "jobs$X.txt"); do
  until [ -f "$X/bags/$day/metadata.yaml" ]; do sleep 5; done
  s=$(date +%s)
  $P -I -m lidarslam live "$X/bags/$day" $O --out "$X/run_$day" --store "stores/$X" $flags > "$X/log_$day.txt" 2>&1
  code=$?
  flags="--relocalize-anywhere --detect-changes"
  rm -rf "$X/run_$day/pointcloud_map" "$X/run_$day/map.pcd"
  $P -I - "$X" "$day" "$code" "$(( $(date +%s) - s ))" <<'PY' >> "$X/chain.jsonl"
import json, sys
x, day, code, wall = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
log = open(f'{x}/log_{day}.txt').read()
summary = json.JSONDecoder().raw_decode(log[log.rindex('\n{\n') + 1:])[0] if '\n{\n' in log else {}
print(json.dumps({'day': day, 'exit': code, 'wall_s': wall, 'session': summary.get('store_session'),
                  'store_refused': summary.get('store_refused'),
                  'height_check': summary.get('store_height_check')}))
PY
done
