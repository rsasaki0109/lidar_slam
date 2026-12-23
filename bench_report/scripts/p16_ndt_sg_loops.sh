#!/usr/bin/env bash
# p16_ndt_sg_loops.sh <scenario> <trial>... (plan in data/loops_ndt_sg_2026-12-22/plan.txt): MapsHD trials through the
# pip package, no ROS 2: the shipped walking frontend once, its backend input recorded, then the walking backend preset
# with each loop registration on that input, densified and scored as in chapter 37 (front_score.py).
# Env: W (work dir with dl/<scenario>.7z), VENV (lidarslam, evo, laspy, lazrs, py7zr, rosbags), VARIANTS.
# Appends sequence,variant,ape_rmse,loop_edges,backend_wall_s,trajectory_md5 to $W/scores.csv.
set -uo pipefail
R=$(cd "$(dirname "$0")/../.." && pwd); S=$R/bench_report/scripts; PY=$VENV/bin/python; P=$R/ros/lidarslam/param
export EVO_APE=$VENV/bin/evo_ape PYTHONPATH=
VARIANTS=${VARIANTS:-sg05 ndt2_sg05 ndt5_sg05 ndt2}
# The launch file's frame names over the shipped (flat) frontend file; the backend's extrinsic is the frontend's.
EXT=$("$PY" - "$P/rko_lio_mid360_walking.yaml" "$W/front.$$.yaml" <<'PY'
import sys, yaml
p = {'base_frame': 'base_link', 'odom_frame': 'odom', 'lidar_frame': '', 'imu_frame': '', **yaml.safe_load(open(sys.argv[1]))}
yaml.safe_dump({'/**': {'ros__parameters': p}}, open(sys.argv[2], 'w'))
print('[' + ','.join(str(float(v)) for v in p['extrinsic_lidar2base_quat_xyzw_xyz']) + ']')
PY
)
sc=$1; shift
score() { "$PY" "$S/front_score.py" "$1" "$2" "$W/gt/$1/ground_truth.tum" 2>> "$W/runs/$1/score.log" | cut -d, -f2; }
for t in "$@"; do
  tr=${sc}_$t; O=$W/runs/$tr; mkdir -p "$O" "$W/gt/$tr" "$W/bags"
  if [[ ! -f $O/recorded ]]; then
    if [[ ! -f $O/converted ]]; then
    (cd "$W" && "$PY" -I -c "
import py7zr, sys
with py7zr.SevenZipFile(sys.argv[1]) as z:
    names = [n for n in z.getnames() if '/' + sys.argv[2] + '/' in n + '/']
with py7zr.SevenZipFile(sys.argv[1]) as z:
    z.extract(path=sys.argv[3], targets=names)
" "$W/dl/$sc.7z" "$t" "$W/x_$tr") || { echo "$tr: extract failed"; continue; }
    tdir=$W/x_$tr/$sc/$t
    cp "$tdir/ground-truth/ground_truth.tum" "$W/gt/$tr/"
    (cd /tmp && "$PY" -I "$S/mapshd_to_ros2_rosbags.py" "$tdir/hdmapping-raw" "$W/bags/$tr") > "$O/convert.log" 2>&1 \
      || { echo "$tr: conversion failed"; continue; }
    rm -rf "$W/x_$tr"; touch "$O/converted"
    fi
    rm -rf "$O/map" "$O/input"
    (cd "$O" && "$PY" -m lidarslam map "$W/bags/$tr" --odometry-params "$W/front.$$.yaml" \
      --backend-params "$P/lidarslam_mid360_rko_graph_walking.yaml" --out map --backend-input input \
      --lidar-topic /livox/pointcloud --imu-topic /livox/imu) > "$O/map.log" 2>&1 || { echo "$tr: map failed"; continue; }
    rm -rf "$W/bags/$tr"; touch "$O/recorded"
  fi
  F=$(find "$O/map" -name 'odometry_tum.txt' | head -1)
  echo "$tr,front,$(score "$tr" "$F"),0,0,$(md5sum < "$F" | cut -c1-8)" | tee -a "$W/scores.csv"
  for v in $VARIANTS; do
    case $v in
      sg05) o=() ;;
      ndt2_sg05) o=(-p registration_method:=NDT_SMALL_GICP) ;;
      ndt5_sg05) o=(-p registration_method:=NDT_SMALL_GICP -p ndt_resolution:=5.0) ;;
      ndt2) o=(-p registration_method:=NDT) ;;
    esac
    rm -rf "$O/$v"; t0=$(date +%s.%N)
    "$PY" -m lidarslam backend "$O/input" --params "$P/lidarslam_mid360_rko_graph_walking.yaml" --out "$O/$v" \
      -p "extrinsic_lidar2base_quat_xyzw_xyz:=$EXT" "${o[@]}" > "$O/$v.log" 2>&1 || { echo "$tr,$v,FAILED"; continue; }
    wall=$("$PY" -c "print(f'{$(date +%s.%N)-$t0:.1f}')")
    PYTHONPATH=$R "$PY" "$R/scripts/densify_corrected_trajectory.py" --raw "$F" \
      --corrected "$O/$v/trajectory_optimized.tum" --output "$O/$v/dense.tum" > "$O/$v/densify.log" 2>&1
    loops=$(grep -h 'Offline run complete' "$O/$v.log" | grep -oP '[0-9]+(?= loop edges)')
    echo "$tr,$v,$(score "$tr" "$O/$v/dense.tum"),${loops:-NA},$wall,$(md5sum < "$O/$v/trajectory_optimized.tum" | cut -c1-8)" \
      | tee -a "$W/scores.csv"
  done
done
