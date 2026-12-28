# Published by ramp_supervisor/safety_monitor at 10 Hz.
uint8 OK = 0
# Something that is not in the static map is inside the protective zone while the arm moves:
# arm trajectories are cancelled until the zone has been clear for clear_time_s.
uint8 PROTECTIVE_STOP = 1

std_msgs/Header header
uint8 state
# The arm is folded inside the footprint (stow / carry); base motion is only passed through
# to the wheels when this is true.
bool arm_stowed
# true while a non-zero base command is being held back because the arm is out
bool base_blocked
# Closest LiDAR return that the static map does not explain [m] (inf if none)
float64 min_dynamic_range
# Monitor mode: false = observe and log only (used as the "no safety monitor" condition)
bool enforcing
# Counters since start: protective stops triggered, and time [s] the arm moved while the zone
# was occupied (should stay 0 when enforcing)
uint32 n_protective_stops
float64 violation_time_s
string message
