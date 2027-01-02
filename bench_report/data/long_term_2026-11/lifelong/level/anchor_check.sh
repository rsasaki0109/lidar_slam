#!/usr/bin/env bash
# Part (d) of the check: anchoring in a store turned level by its first session's IMU, and as it is.
#   anchor_check.sh PYTHON OXFORD_DIR NCLT_L_STORE NCLT_L_RUNS IMU_DIR OUT_DIR [JOBS]
set -u
P=$1 O=$2 N=$3 NR=$4 I=$5 D=$6 J=${7:-3}; H=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$D"
turn() {  # run imu nclt?
  "$P" - "$@" <<'PY'
import sys
import numpy as np
from lidarslam import store_level
extrinsic = [1., 0., 0., 0., -0.11, 0.18, 0.71] if len(sys.argv) > 3 else None
transform, result = store_level.from_run(sys.argv[1], np.load(sys.argv[2])[:, [0, 4, 5, 6]], extrinsic)
print(result, file=sys.stderr)
print(*(np.eye(4) if transform is None else transform)[:3, :3].ravel())
PY
}
one() {
  P=$1 H=$2 D=$3 label=$4 store=$5 k=$6; shift 6
  q=$(printf %04d "$k")
  [ -f "$D/$label.jsonl" ] && exit 0
  OMP_NUM_THREADS=1 "$P" "$H/../../oxford/anywhere_replay.py" "$store" "$q" "$store" "$k" "$D/$label.part" \
    --label "$label" --beyond 1 "$@" > "$D/$label.log" 2>&1 && mv "$D/$label.part" "$D/$label.jsonl" || echo "failed $label"
}
export -f one
site() {  # name store last run imu [nclt]
  name=$1 store=$2 last=$3; shift 3
  level=$(turn "$@")
  for k in $(seq 1 "$last"); do
    echo "$P $H $D ${name}_${k}_asis $store $k"
    echo "$P $H $D ${name}_${k}_level $store $k --level-map $level"
  done
}
{
  site christ_church "$O/christ_church/store" 5 "$O/christ_church/2024-03-18-christ-church-01/run" "$I/2024-03-18-christ-church-01.npy"
  site blenheim "$O/blenheim/store" 2 "$O/blenheim/2024-03-14-blenheim-palace-01/run" "$I/2024-03-14-blenheim-palace-01.npy"
  site new_college "$O/new_college/store" 3 "$O/new_college/2024-07-09-new-college-01/run" "$I/2024-07-09-new-college-01.npy"
  site bodleian "$O/bodleian/store" 1 "$O/bodleian/2024-03-15-bodleian-library-01/run" "$I/2024-03-15-bodleian-library-01.npy"
  site nclt_L "$N" 7 "$NR/run_2012-01-15" "$I/L_2012-01-15.npy" nclt
} > "$D/cases.txt"
xargs -P "$J" -L 1 bash -c 'one "$@"' _ < "$D/cases.txt"
