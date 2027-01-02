#!/usr/bin/env bash
# The preregistered check of trying the closest place beyond the Scan Context gate (roadmap, "Anchoring a
# session whose odometry starts tilted").
#   anywhere_check.sh PYTHON OXFORD_DIR NCLT_STORES OUT_DIR [JOBS] [new]
# With "new" the cases of the second check on New College and the Bodleian Library.
# OXFORD_DIR/SITE/store of second_site_chain.sh; NCLT_STORES/{G,H,I,J,L}. Resumable: a case with a file is skipped.
set -u
P=$1 O=$2 N=$3 D=$4 J=${5:-3} W=${6:-}
R=$(cd "$(dirname "$0")" && pwd)/anywhere_replay.py
mkdir -p "$D"
case_() { echo "$*"; }  # label query_store query store count slowdown beyond...
new_cases() {
  for s in "new_college 3" "bodleian 1"; do
    set -- $s; for k in $(seq 1 "$2"); do own "$1" "$O/$1/store" "$k"; done
  done
  for a in "christ_church 5" "keble 3" "blenheim 2" "observatory 1" "new_college 3" "bodleian 1"; do
    for b in christ_church keble blenheim observatory new_college bodleian; do
      set -- $a; [ "$1" = "$b" ] && continue
      case "$1$b" in *new_college*|*bodleian*) ;; *) continue ;; esac
      for k in $(seq 0 "$2"); do case_ "other_$1_${k}_in_$b" "$O/$1/store" "$(printf %04d "$k")" "$O/$b/store" 99 0 1; done
    done
  done
}
cases() {
  # New to the change, in the store's own area: searched among the sessions before them.
  for s in "christ_church 5" "blenheim 2" "observatory 1"; do
    set -- $s; for k in $(seq 1 "$2"); do own "$1" "$O/$1/store" "$k"; done
  done
  for s in "G 6" "H 7" "I 7" "J 7" "L 7"; do
    set -- $s; for k in $(seq 1 "$2"); do own "nclt_$1" "$N/$1" "$k"; done
  done
  # Where the store is not: each Oxford session in the other sites' stores, the last session of each
  # NCLT area in the other areas' stores.
  for a in "christ_church 5" "keble 3" "blenheim 2" "observatory 1"; do
    for b in christ_church keble blenheim observatory; do
      set -- $a; [ "$1" = "$b" ] && continue
      for k in $(seq 0 "$2"); do case_ "other_$1_${k}_in_$b" "$O/$1/store" "$(printf %04d "$k")" "$O/$b/store" 99 0 1; done
    done
  done
  for a in "G 6" "H 7" "I 7" "J 7" "L 7"; do
    for b in G H I J L; do
      set -- $a; [ "$1" = "$b" ] && continue
      case_ "other_nclt_$1_in_$b" "$N/$1" "$(printf %04d "$2")" "$N/$b" 99 0 1
    done
  done
}
own() {
  q=$(printf %04d "$3")
  case_ "$1_$q" "$2" "$q" "$2" "$3" 0 0 1
  case_ "$1_${q}_realtime0" "$2" "$q" "$2" "$3" 1 0
  case_ "$1_${q}_realtime1" "$2" "$q" "$2" "$3" 1 1
}
run() {
  P=$1 R=$2 D=$3 label=$4 from=$5 q=$6 store=$7 count=$8 slow=$9; shift 9
  [ -f "$D/$label.jsonl" ] && exit 0
  rm -f "$D/$label.part"
  OMP_NUM_THREADS=1 "$P" -I "$R" "$from" "$q" "$store" "$count" "$D/$label.part" --label "$label" \
    --slowdown "$slow" --beyond "$@" > "$D/$label.log" 2>&1 && mv "$D/$label.part" "$D/$label.jsonl" || echo "failed: $label"
}
export -f run
if [ "$W" = new ]; then new_cases; else cases; fi | xargs -P "$J" -L 1 bash -c 'run "$@"' _ "$P" "$R" "$D"
echo done
