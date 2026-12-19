# One atomic reply to a stamped /initial_path. All positions are body centres in world.
time request_stamp
# Unmodified reference endpoint, before checking the inflated occupancy map.
geometry_msgs/Point requested_target
bool occupied_goal_adjusted
# Sum of 3D distances between the discarded global trajectory samples (m).
float64 goal_backtrack_m
geometry_msgs/Point local_target
geometry_msgs/Point final_target
bool final_segment
bool emergency
scan_planner/Bspline spline
