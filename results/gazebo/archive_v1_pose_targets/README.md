# Superseded: first Gazebo runs (MoveIt pose goals)

These missions used MoveIt **pose** goals for the pre-grasp, solved by MoveIt's KDL IK plugin.
They exposed two things that changed the system:

1. **The robot stops short along its approach** (20 of 20 arrivals, 8.7 cm on average), so
   the planner's zero-mean arrival model was wrong. That led to the approach-bias term
   and to `goal_error_study`.
2. **Executor and planner disagreed on IK.** Several "arm_unreachable" failures were poses
   that the planner's analytic IK solved, but MoveIt could not sample a goal state for. The
   mission now gives MoveIt the planner's own analytic IK solution as a joint goal (pose goals
   are only a fallback).

`gazebo_trials.csv` = A, B, C (zero-mean model); `gazebo_trials_measured_model.csv` = C after
fitting the arrival bias, still with pose goals. Kept for the record; the current results are
in `../`.
