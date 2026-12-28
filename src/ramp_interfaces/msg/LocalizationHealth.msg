# Health of the robot's map-frame pose estimate, published by ramp_state_estimation.
# Judged from AMCL's pose covariance: the supervisor will not manipulate (planning scene and
# object map pose come from this estimate) unless the level is OK.
uint8 OK = 0
uint8 DEGRADED = 1
uint8 LOST = 2

std_msgs/Header header
uint8 level
# 1-sigma position error along the worst axis [m] and heading error [rad]
float64 sigma_xy
float64 sigma_yaw
string message
