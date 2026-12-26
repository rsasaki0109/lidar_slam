#!/usr/bin/env bash
# The NCLT updates of the profile step check (roadmap, "A bound on how fast the height profile
# changes"): the base store, then each day's window on its own copy of it. Run from the bench
# directory with lidarslam installed; DAYS limits the updates (run the base first, DAYS="").
set -u
L=$(cd "$(dirname "$0")/.." && pwd); R=$(cd "$L/../../.." && pwd)
B=https://s3.us-east-2.amazonaws.com/nclt.perl.engin.umich.edu; W=$L/oxford/profile_step_windows.json
O="--odometry-params $L/rko_lio_nclt.yaml --backend-params $R/ros/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
mkdir -p ps sen
for d in ${DAYS-2012-02-19 2012-03-17 2012-03-31 2012-05-26 2012-08-04 2012-09-28 2012-12-01 2013-01-10 2013-04-05} ; do
  [ -f "ps/$d.done" ] && continue
  mkdir -p "sen/$d"
  [ -s "sen/$d/ms25.csv" ] || curl -sS --fail "$B/sensor_data/${d}_sen.tar.gz" | tar -xzO --wildcards "*/ms25.csv" > "sen/$d/ms25.csv"
  read -r U0 U1 <<< "$(python3 -I -c "import json,sys; print(*json.load(open(sys.argv[1]))[sys.argv[2]]['utime'])" "$W" "$d")"
  rm -rf "ps/${d:?}_bag"
  python3 -I "$R/scripts/convert_nclt_session.py" "$B/velodyne_data/${d}_vel.tar.gz" "sen/$d/ms25.csv" "ps/${d}_bag" \
    --point-step 6 --from-utime "$U0" --to-utime "$U1" > "ps/$d.convert.log" 2>&1 || { echo "$d convert failed"; continue; }
  if [ "$d" = 2012-01-22 ]; then st=ps/base; x=""; else
    rm -rf "ps/s_${d:?}"; cp -al ps/base "ps/s_$d"; st=ps/s_$d; x="--relocalize-anywhere --detect-changes"; fi
  python3 -I -m lidarslam live "ps/${d}_bag" $O --out "ps/$d.run" --store "$st" $x > "ps/$d.live.log" 2>&1
  code=$?; echo "$d live $code"
  rm -rf "ps/${d:?}_bag" "ps/${d:?}.run/pointcloud_map"
  [ $code = 0 ] && touch "ps/$d.done"
done
