# Stamp of the cloud actually fused into the map, not publication time.
std_msgs/Header header
time pose_stamp
# Diagnostic ROS times only. Freshness uses header.stamp and pose_stamp.
time fusion_stamp
time check_started_stamp
time published_stamp
geometry_msgs/Point center
uint8 UNKNOWN=0
uint8 CLEAR=1
uint8 BLOCKED=2
uint8 OUTSIDE=3
# Absolute world heading, one degree per bin, indexed from +X towards +Y.
uint8[360] state
