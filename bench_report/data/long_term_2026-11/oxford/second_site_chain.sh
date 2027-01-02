#!/usr/bin/env bash
# The stores of the preregistered check of the repair and the persistent layer on Oxford Spires
# (roadmap, "The repair and the persistent layer at a second site").
#   second_site_chain.sh PYTHON SITE ...      from the bench directory; PYTHON has lidarslam
# Each sequence is converted without ROS 2 (the next one while a session is being added) and its bag
# deleted once the session is in. Resumable: a sequence with a line in SITE/chain.jsonl is skipped.
set -u
P=$1; shift
R=$(cd "$(dirname "$0")/../../../.." && pwd)
L=$R/bench_report/data/long_term_2026-11
O="--odometry-params $L/oxford/rko_lio_oxford.yaml --backend-params $R/ros/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml"
convert() {  # site sequence
  [ -f "$1/$2/bag.ok" ] && return
  rm -rf "$1/$2"; mkdir -p "$1/$2"
  until [ "$(df --output=avail -m . | tail -1)" -gt 4500 ]; do sleep 10; done  # a bag takes up to 3 GB
  "$P" -I "$R/scripts/convert_oxford_spires_sequence.py" "$2" "$1/$2/bag" --point-step 2 \
    > "$1/$2/convert.log" 2>&1 && touch "$1/$2/bag.ok"
}
run_site() {
  site=$1; shift
  mkdir -p "$site"; extra=""
  while [ $# -gt 0 ]; do
    seq=$1; shift
    if grep -qs "\"$seq\"" "$site/chain.jsonl"; then extra="--relocalize-anywhere --detect-changes"; continue; fi
    convert "$site" "$seq"
    [ -f "$site/$seq/bag.ok" ] || { echo "$site $seq: conversion failed"; return 1; }
    next=""
    [ $# -gt 0 ] && { convert "$site" "$1" & next=$!; }
    start=$(date +%s)
    "$P" -I -m lidarslam live "$site/$seq/bag" $O --out "$site/$seq/run" --store "$site/store" $extra \
      > "$site/$seq/live.log" 2>&1
    code=$?
    "$P" -I - "$site" "$seq" "$code" "$(( $(date +%s) - start ))" <<'PY' >> "$site/chain.jsonl"
import json, sys
site, seq, code, wall = sys.argv[1:]
text = open(f'{site}/{seq}/live.log').read()
start = text.rfind('\n{\n')
summary = json.JSONDecoder().raw_decode(text[start + 1:])[0] if start >= 0 else {}
keep = ('store_session', 'store_refused', 'store_anchor_stamp_sec', 'store_start_stamp_sec',
        'store_tilt_correction', 'store_height_profile', 'store_height_check',
        'store_removed_voxels', 'data_seconds', 'process_peak_rss_mib')
print(json.dumps({'sequence': seq, 'exit': int(code), 'wall_s': int(wall),
                  **{k: summary.get(k) for k in keep}}))
PY
    rm -rf "$site/$seq/bag" "$site/$seq/run/pointcloud_map" "$site/$seq/run/map.pcd"
    extra="--relocalize-anywhere --detect-changes"
    [ -n "$next" ] && wait "$next"
  done
}
for site in "$@"; do
  case "$site" in
    christ_church) run_site christ_church 2024-03-18-christ-church-0{1,2,3,4} 2024-03-20-christ-church-0{5,6} ;;
    keble) run_site keble 2024-03-12-keble-college-0{2,3,4,5} ;;
    blenheim) run_site blenheim 2024-03-14-blenheim-palace-0{1,2,5} ;;
    observatory) run_site observatory 2024-03-13-observatory-quarter-0{1,2} ;;
    new_college) run_site new_college 2024-07-09-new-college-0{1,2,3,4} ;;
    bodleian) run_site bodleian 2024-03-15-bodleian-library-01 2024-05-20-bodleian-library-02 ;;
  esac
done
