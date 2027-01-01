# A submap the loop search has just been through (graph_based_slam, topic new_submap).
int32 index
# Its pose by the odometry, and its cloud in its own frame.
lidarslam_msgs/SubMap submap
# The loops of the graph now: loop_from[i] and loop_to[i] see the same place.
int32[] loop_from
int32[] loop_to
