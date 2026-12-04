# Lap memory guidance to the planner (part D, phase P4), 2 Hz.
std_msgs/Header header
# The lap being driven now, 1 = first lap.
uint32 lap_index
# Speed cap for this lap.
float32 v_cap_mps
# Empty in D v0. From D v1: stations along the lap from the start line.
float32[] s_m
# Per station speed bound from the safe set.
float32[] v_ref_mps
# Per station time to finish the lap, from the safe set.
float32[] cost_to_go_s
# PLAN_PNP2 P6 (K8): per station of s_m, the fastest any lap behind cost_to_go_s drove there.
# Empty unless the lap node's value_end_speed is on; the planner then charges a rollout that ends
# faster than this (w_lap_end_speed).
float32[] v_lap_mps
# PLAN_PNP2 P6 memory proposals (owner decision 4): per station of s_m, the commands the fastest
# lap behind cost_to_go_s gave there (the planner's /drive_raw). Empty unless the lap node's
# memory_proposals is on; the planner then seeds memory_samples rollouts from them.
float32[] u_speed_mps
float32[] u_steering_rad
