#!/usr/bin/env bash
# Store F of the persistent-layer check (preregistered, roadmap): the NCLT chain of trace_chain.sh and
# 2013-04-05, with the code and defaults of 2026-12-30. Bags are bags/DAY, cut with the windows
# that windows.py prints (convert_nclt_session.py --point-step 6); a bag that is still being
# converted is waited for. usage: chain.sh BENCH_DIR
set -u
R=$(cd "$(dirname "$0")/../../../../.." && pwd)
cd "$1"
P=venv/bin/python
O="--odometry-params $R/bench_report/data/long_term_2026-11/rko_lio_nclt.yaml --backend-params $R/ros/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
mkdir -p stores F
for day in 2012-01-15 2012-01-22 2012-02-02 2012-02-05 2012-02-18 2012-03-17 2012-03-25 2012-03-31 \
  2012-05-11 2012-05-26 2012-06-15 2012-08-04 2012-08-20 2012-09-28 2012-10-28 2012-11-04 \
  2012-11-16 2012-11-17 2012-12-01 2013-02-23 2013-04-05; do
  [ -d F/run_$day ] && continue
  until [ -f bags/$day/metadata.yaml ]; do sleep 5; done
  flags="--relocalize-anywhere --detect-changes"
  [ $day = 2012-01-15 ] && flags=""
  s=$(date +%s)
  $P -I -m lidarslam live bags/$day $O --out F/run_$day --store stores/F $flags > F/log_$day.txt 2>&1
  code=$?
  rm -rf F/run_$day/pointcloud_map F/run_$day/map.pcd
  $P -I - "$day" "$code" "$(( $(date +%s) - s ))" <<'PY' >> F/chain.jsonl
import json, sys
day, code, wall = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
log = open(f'F/log_{day}.txt').read()
summary = json.JSONDecoder().raw_decode(log[log.rindex('\n{\n') + 1:])[0] if '\n{\n' in log else {}
print(json.dumps({'day': day, 'exit': code, 'wall_s': wall, 'session': summary.get('store_session'),
                  'store_refused': summary.get('store_refused'),
                  'tilt_correction': summary.get('store_tilt_correction'),
                  'height_check': summary.get('store_height_check'),
                  'removed_voxels': summary.get('store_removed_voxels')}))
PY
  # A failed run stops the chain: the judges are numbered.
  [ $code = 0 ] || exit 1
done
