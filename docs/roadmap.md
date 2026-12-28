# Ten-week plan — what each week delivers and how to check it

Everything below is implemented in this repository. Weeks 1–6 are the scoped core (base
placement under measured error, pick only). Weeks 7–10 complete the original proposal:
sensors and state estimation, perception, the reliability supervisor with recovery and a
safety monitor, transport and place, 30+ Gazebo missions per method, and realistic worlds.
Each week lists **what it adds**, the **definition of done**, and the **commands that prove
it on your machine**. The point of going week by week is that you can explain, and defend in
an interview, every piece you check off.

| proposal stage | weeks | status |
|---|---|---|
| 1. Docker + simulation | 1, 10 (realistic worlds) | ✅ |
| 2. URDF + controllers (LiDAR, IMU, RGB-D) | 1, 7 | ✅ (F/T sensor not modelled: the grasp is emulated) |
| 3. Navigation | 2, 7 (EKF) | ✅ |
| 4. Manipulation (pick and place) | 2, 4, 9 | ✅ |
| 5. Coupled base-placement planner | 3, 4 | ✅ |
| 6. Reliability, recovery, safety | 8 | ✅ |
| 7. Experiments | 5, 10 | ✅ |

Status legend: ✅ implemented and verified in a headless container (ROS 2 Jazzy + Gazebo
Harmonic, 2 CPU cores, no GPU) · 🖥️ still to be done on your laptop (GUI, recording)

---

## Week 1 — Environment and robot model

**Adds:** `docker/`, `ramp_description`, `ramp_control`, `ramp_gazebo/launch/sim.launch.py`.

* ✅ Image: ROS 2 Jazzy, Gazebo Harmonic, Nav2, MoveIt 2, `ur_description`
* ✅ Robot: 0.60 × 0.50 m diff-drive base, 0.30 m column, UR5e (official `ur_description`),
  parallel gripper, front LiDAR; xacro processes and `check_urdf` passes
* ✅ ros2_control in Gazebo: joint_state_broadcaster, diff drive, arm and gripper controllers
  activate; LiDAR publishes about 8.5 Hz headless
* ✅ Planner model and URDF agree exactly (0.0 mm over 500 random configurations)
* 🖥️ Open the GUI, drive with teleop, take a screenshot for the README

```bash
ros2 launch ramp_gazebo sim.launch.py scenario:=demo_open
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true \
     -r cmd_vel:=/diff_drive_controller/cmd_vel
xacro src/ramp_description/urdf/ramp.urdf.xacro > /tmp/ramp.urdf && check_urdf /tmp/ramp.urdf
python3 scripts/check_model_consistency.py /tmp/ramp.urdf src/ramp_core/config/ramp_core.yaml
```

**Interview points:** why the arm needs a column (top-down grasps at 0.75 m were out of reach
from a 0.40 m deck: the planner reported "unreachable" for almost every candidate); why
`base_link` is on the floor; why the UR's DH base frame is rotated π from `ur_base_link`.

## Week 2 — Navigation and manipulation, separately

**Adds:** `ramp_navigation`, `ramp_moveit_config` (+ `tools/srdf_collision_matrix`).

* ✅ Nav2: AMCL on a map generated from the scenario, NavFn, Regulated Pure Pursuit, 5 cm /
  0.05 rad goal checker, TwistStamped end to end (Jazzy)
* ✅ MoveIt: `arm` group (ur_base_link → tcp_link), `gripper` group, KDL IK, OMPL RRTConnect
* ✅ Collision matrix generated like the Setup Assistant (20 000 samples, FCL, real meshes):
  16 adjacent + 43 never-colliding pairs; `stow`, `ready`, `open`, `closed` are collision free
* 🖥️ Standalone MoveIt demo with interactive markers, for a screenshot

```bash
ros2 launch ramp_moveit_config move_group.launch.py sim:=false rviz:=true
```

**Interview points:** why the collision matrix is sampled, not hand written; why Nav2's goal
tolerance is not the error you get (week 4).

## Week 3 — The planner core

**Adds:** `ramp_core` (C++17, no ROS), 24 unit tests, `ramp_plan_once`.

* ✅ UR5e closed-form IK (8 branches), verified by FK on 5 000 random configurations
* ✅ Capsule collision model: scene, floor, own deck; SAT footprint check
* ✅ Planners A (sequential), B (reachability), C (Monte Carlo, chance-constrained)
* ✅ Common random numbers + successive halving: C plans in a median 67 ms
* ✅ C's predicted success matches independent simulation (unit test, ±6 %)

```bash
colcon test --packages-select ramp_core && colcon test-result --verbose
ros2 run ramp_core ramp_plan_once --config $(ros2 pkg prefix ramp_core)/share/ramp_core/config/ramp_core.yaml \
     --generate 24 --method robust --trials 500
```

**Interview points:** the IK bug found by the round-trip test (planar sub-problem lives in
the x–y plane of frame 1 under standard DH); why hard constraints are not weighted costs; why
CRN.

## Week 4 — Integration and the measured error model

**Adds:** `ramp_planner` (service + markers), `ramp_task` (arrival study), `ramp_bringup`.
(The week-4 mission node was later replaced by the behaviour-tree supervisor of week 8.)

* ✅ `/ramp/select_base_pose` answers for all three methods inside ROS
* ✅ Complete pick missions run headless: plan → drive → re-perceive → MoveIt → scored grasp
  → emulated grasp → lift
* ✅ Arrival error measured from ground truth on every mission
* ✅ `goal_error_study` + `fit_exec_noise.py` → approach bias + σ, shipped in `ramp_core.yaml`
* ✅ Method C re-run in Gazebo with the measured model vs the zero-mean one (`results/gazebo/summary.md`)
* ✅ Executor uses the planner's analytic IK as MoveIt's joint goal (first runs with KDL pose
  goals archived in `results/gazebo/archive_v1_pose_targets/`)
* 🖥️ Run the study on your machine with more goals; refit if your numbers differ

```bash
ros2 launch ramp_bringup goal_error_study.launch.py scenario:=demo_open n_goals:=40
python3 scripts/fit_exec_noise.py ~/ramp_results/goal_error_demo_open.csv
```

**Interview points:** Nav2 reported success within 5 cm, yet the robot stopped short along
its approach in 20 of 20 missions (8.7 cm on average). The stateful goal checker accepts the
first pose inside the tolerance circle, judged on AMCL's estimate. A short-hop study hid
this, because the bias is along the approach direction, not the goal heading. Ground truth is
used only to simulate sensors and to score.

## Week 5 — Experiments

* ✅ Kinematic benchmark: 60 scenarios × 8 episodes × 5 noise levels × 2 modes × 4 methods
  (19 200 executions), figures + tables generated
* ✅ Gazebo pick missions: 3 scenarios × 3 methods × 3 seeds, plus C with the zero-mean model
  (archived in `results/gazebo/archive_v2_pick_only/`; week 10 re-runs everything as
  pick-and-place with 30 missions per method)
* ✅ Kinematic benchmark at the measured arrival error (`results/kinematic_measured/`)
* 🖥️ Re-run the benchmark with your measured `measured` level

```bash
./build-core/ramp_benchmark --config src/ramp_core/config/ramp_core.yaml \
    --experiment experiments/benchmark.yaml --out results/kinematic --threads 4
python3 scripts/analyze_benchmark.py results/kinematic
```

## Week 6 — Presentation

* ✅ README with results, figures, limitations, prior work; architecture, formulation and
  experiment docs; CI workflow (core tests + full ROS build + model consistency)
* ✅ Demo GIF at the top of the README (week 10, filmed headless)
* 🖥️ Push to GitHub in stages as you verify each week; check that CI is green
* 🖥️ Pin the Docker base image digest (docker/README.md)

## Week 7 — Sensors and state estimation

**Adds:** IMU and wrist RGB-D camera in `ramp_description/urdf/sensors.xacro`, bridge topics,
`ramp_state_estimation` (EKF config, localisation-health node), `ramp_interfaces` messages.

* ✅ IMU (50 Hz, MEMS-class noise) and a 320 × 240 RGB-D camera on the gripper, 5.5 cm ahead
  of the tool axis, looking along it; the camera renders only while subscribed (lazy bridge)
* ✅ robot_localization EKF fuses wheel speed and yaw rate with the IMU yaw rate and owns
  `odom → base_footprint`; AMCL keeps `map → odom`
* ✅ `/localization_health` (OK / DEGRADED / LOST) from AMCL's covariance, with thresholds
  calibrated in Gazebo: normal 0.075–0.10 m; after a 0.34 m kidnap 0.25 m, held until the
  robot moves; back-up + full turn → 0.08 m with about 1 cm true error
* ✅ URDF and planner agree on TCP, tool axes and camera to 0.0 mm / 0.0°
* ✅ 2 ms physics step: real-time factor 0.6 → 0.99 on two cores

```bash
ros2 launch ramp_gazebo sim.launch.py scenario:=demo_open gui:=false &
ros2 launch ramp_state_estimation state_estimation.launch.py &
ros2 topic hz /imu ; ros2 topic echo /localization_health --once
```

**Interview points:** why AMCL's covariance is a health signal but not the localisation error
(it reports 8–10 cm while the true error is about 5 cm); why a robot next to a counter cannot
re-localise by turning on the spot.

## Week 8 — Perception and the reliability supervisor

**Adds:** `ramp_perception` (box detector + unit tests), `ramp::successFromHere`,
`ramp::checkLookPose`, `ramp_supervisor` (BehaviorTree.CPP mission, safety monitor).

* ✅ Detector: red segmentation of the organised cloud → map frame → top face → minimum-area
  rectangle; partial views flagged; three frames averaged; millimetre error relative to the base
* ✅ Look poses from the same analytic IK as the grasp (camera turns with the gripper yaw)
* ✅ Behaviour tree with checks (localisation health, complete view, P(success) from here) and
  recovery branches (re-localise, re-look wider, re-centre, re-plan the base pose for the
  measured box, resume after a protective stop, re-measure after a miss)
* ✅ Same tree in three modes (`recovery:=none|refuse|recover`) for the fault experiment
* ✅ Safety monitor: base gate while the arm is out; LiDAR protective zone that cancels arm
  trajectories; observe-only mode for the baseline
* ✅ Fault injection: stale task request, localisation kidnap, a person walking into the zone

```bash
colcon test --packages-select ramp_perception ramp_core && colcon test-result --verbose
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_open recovery:=recover fault:=intruder
```

**Interview points:** detection in the base frame vs the map frame (AMCL's error cancels);
large point clouds over best-effort QoS (most were dropped); why the supervisor re-plans with
a *partial* measurement when it cannot even look at the box from where it stands.

## Week 9 — Transport and place

**Adds:** workbench + place target in every Gazebo scenario, `SelectBasePose.task = place`,
`ExecutePlace` / `VerifyPlacement`.

* ✅ Place planned by the same planner with the open-loop model (drop point known only in the
  map; localisation error counts; ±15 cm drop zone)
* ✅ Carry pose = stow with the box (MoveIt attached object); base gate keeps the base still
  whenever the arm is out
* ✅ Release through the DetachableJoint, box drops 1 cm under physics; camera verification
* ✅ Bug found: planning-scene objects are base-relative, so the far-away counter left a phantom
  over the drop zone until the whole scene was refreshed after every drive
* ✅ Joint-space fallback when the straight-line descent is incomplete

**Interview points:** why the camera check cannot see a placement error caused by
localisation (it looks through the same estimate); closed loop (pick) vs open loop (place)
in one planner.

## Week 10 — Realistic worlds and the full experiments

**Adds:** `scripts/make_textures.py`, `scripts/world_dressing.py`, the robot's visual shell,
`results/gazebo/` (G1, G2), `scripts/analyze_gazebo_trials.py`, `scripts/fit_perception_error.py`.

* ✅ Worlds dressed like a lab kitchen and workshop: tiled floor, stone worktop on oak base
  cabinets, subway-tile backsplash, wall shelf, wooden crates and cardboard boxes, steel drawer
  workbench with a taped drop zone, door, windows, whiteboard, pegboard, ceiling lights;
  collision, map and LiDAR geometry unchanged; no red anywhere but the target
* ✅ Robot looks like an AMR: rounded light shell, bumper band, deck plate, status strips,
  aluminium column, wheel hubs (collision unchanged)
* ✅ G1: 3 methods × 3 scenarios × 10 seeds = 30 pick-and-place missions per method
* ✅ G2: method C × 3 faults × 3 supervisor modes × 8 missions
* ✅ Demo GIF of a real mission, filmed headless from a fixed camera (`docs/images/mission.gif`)
* 🖥️ Optional: a screen recording with RViz (candidate arrows, wrist camera) and Gazebo's GUI
* 🖥️ Push to GitHub, check that CI is green

```bash
scripts/run_gazebo_trials.sh                        # see docs/experiments.md for G1 / G2
python3 scripts/analyze_gazebo_trials.py --methods results/gazebo/gazebo_trials.csv \
    --faults results/gazebo/faults.csv --arrivals results/gazebo/arrivals.csv
```

---

## If you want to go further

* Close the place loop with a fiducial on the bench (the place becomes as precise as the pick)
* Isaac Sim for photoreal RGB-D and a learned detector, then measure its error the same way
* Physical grasping with contact and a force/torque check instead of the emulated grasp
* Learn the arrival-error model per location (it is not uniform near clutter)
* Run on a real base + UR5e; the supervisor and the monitor do not depend on the simulator
