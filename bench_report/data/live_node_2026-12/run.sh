# run.sh MINUTES [NAME:=VALUE ...]  inside the container: /bag, /ros (this directory), /out; $RKO: one more RKO-LIO parameter
source /opt/ros/jazzy/setup.bash; source /lidarslam_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; M=$1; shift; cd /out; X=(); for a in "$@"; do X+=(-p "$a"); done
W=/lidarslam_ws/install; P=$W/lidarslam/share/lidarslam/param/lidarslam_mid360_rko_graph_walking.yaml
{ echo "/**:"; echo "  ros__parameters:"; sed -e '/^#/d' -e 's/^/    /' /ros/rko_lio_nclt.yaml; echo "    use_sim_time: true
    lidar_timestamps.force_relative: true
    publish_deskewed_scan: true
    odom_topic: /rko_lio/odometry
    deskewed_scan_topic: /rko_lio/frame"; [ -n "$RKO" ] && echo "    $RKO"; } > rko.yaml
$W/rko_lio/lib/rko_lio/online_node --ros-args --params-file rko.yaml > rko.log 2>&1 & A=$!
$W/graph_based_slam/lib/graph_based_slam/graph_based_slam_node --ros-args --params-file $P -r odom_input:=/rko_lio/odometry -r cloud_input:=/rko_lio/frame \
  -p use_sim_time:=true -p use_odom_input:=true -p global_frame_id:=map -p map_save_dir:=/out/map -p save_pose_graph_path:=/out/map/pose_graph.g2o -p save_map_path:=/out/map/map.pcd \
  -p "extrinsic_lidar2base_quat_xyzw_xyz:=[0.70273, 0.71142, -0.003992, -0.00598, 0.002, 0.004, 0.957]" "${X[@]}" > gbs.log 2>&1 & B=$!
python3 /ros/rec.py /out/rec.json > rec.log 2>&1 & C=$!
sleep 8
timeout -s INT ${M}m ros2 bag play /bag --clock 100 --disable-keyboard-controls > play.log 2>&1
sleep ${TAIL:-60}; date +%s.%N > save_start; timeout 900 ros2 service call /map_save std_srvs/srv/Empty > save.log 2>&1; date +%s.%N > save_end
kill -INT $C; sleep 3; kill -INT $A $B; sleep 5; ls -la map > files.txt; rm -rf map/map.pcd map/pointcloud_map
