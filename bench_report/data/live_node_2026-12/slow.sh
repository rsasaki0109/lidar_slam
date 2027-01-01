# slow.sh CONTAINER PERCENT: hold each of the two nodes of a running container to PERCENT of one core
# (cgroup v1 CFS quota in 10 ms periods, one group per node, all its threads together). Needs root.
c=$1; q=$2
for p in online_node graph_based_slam_node; do
  for i in $(seq 50); do
    pid=$(docker top $c -eo pid,args 2>/dev/null | awk -v p="/$p" 'NR>1 && $2 ~ p"$" {print $1}' | head -1)
    [ -n "$pid" ] && break; sleep 0.1
  done
  [ -n "$pid" ] || { echo "$p is not running in $c"; exit 1; }
  g=/sys/fs/cgroup/cpu/slow_${c}_$p; mkdir -p $g
  echo 10000 > $g/cpu.cfs_period_us; echo $((q * 100)) > $g/cpu.cfs_quota_us; echo $pid > $g/cgroup.procs
done
