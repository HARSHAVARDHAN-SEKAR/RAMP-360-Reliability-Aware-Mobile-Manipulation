# RAMP-360 — Reliability-Aware Mobile Manipulation

**V2 research extension:** [RAMP-360 V2 overview, findings and final validation](README_V2.md). The original demonstration below uses the V1 emulated grasp.

[![CI](https://github.com/HARSHAVARDHAN-SEKAR/RAMP-360-Reliability-Aware-Mobile-Manipulation/actions/workflows/ci.yml/badge.svg)](https://github.com/HARSHAVARDHAN-SEKAR/RAMP-360-Reliability-Aware-Mobile-Manipulation/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C) ![License](https://img.shields.io/badge/license-Apache--2.0-blue)

**Where should a mobile manipulator park so that its arm can still pick the object after the
base stops somewhere slightly different from where it was told to — and what should it do
when, once there, things are not as expected?**

A differential-drive base with a UR5e picks a box from a kitchen counter and puts it on a
workbench. Nav2 never stops exactly on its goal, AMCL is never exactly right, and the task
request can be stale. RAMP-360:

* chooses each base pose by its **predicted probability of success** under a model of those
  errors, measured from its own navigation stack, and compares that with a fixed stand-off
  and a reachability check (19 200-run kinematic benchmark, 90 Gazebo missions);
* finds the box with a **wrist RGB-D camera** and checks, from where the base really stopped,
  whether the grasp will work;
* runs the mission as a **BehaviorTree.CPP supervisor** that re-localises, looks again,
  re-plans the base pose or resumes after a **safety monitor's** protective stop, and that
  was tested against injected faults (stale task request, localisation kidnap, a person
  stepping in).

ROS 2 Jazzy · Gazebo Harmonic · Nav2 · MoveIt 2 · robot_localization · BehaviorTree.CPP · C++17.

![a complete mission](docs/images/mission.gif)

*One real mission (`demo_open`, method C, `recovery:=recover`, `fault:=intruder`), filmed
headless from a fixed camera, 3× speed: plan, drive, look, a person steps in → protective stop
→ resume → pick, carry, place in the taped zone, verify. [MP4](docs/images/mission.mp4)*

![the dressed demo_clutter world](docs/images/world_overview.png)

*`demo_clutter`: stone worktop on oak cabinets, crates and cardboard boxes on the floor, the
workbench with its taped drop zone. Every collision shape is the scenario's box, so the
planner, the Nav2 map and the LiDAR all see the same furniture.*

![trade-off](results/kinematic/plots/tradeoff_vs_threshold.png)

*At every level of base-arrival error, choosing the pose by predicted success (green curve)
completes more picks with fewer failed attempts than both baselines. Points along the curve
show the effect of the refusal threshold; the default 0.8 is the third point from the bottom.*

<!-- PC_VALIDATION:BEGIN -->
## Independent laptop validation — V1

Reproduced in ROS 2 Jazzy and Gazebo Harmonic.

- Planner comparison: 90 trials.
- Fault injection: 72 trials.
- Navigation arrivals: 222.

| Planner | Success | Refused | Failed |
|---|---:|---:|---:|
| sequential | 9/30 (30.0%) | 0 | 21 |
| reachability | 0/30 (0.0%) | 0 | 30 |
| robust | 28/30 (93.3%) | 1 | 1 |

Recovery-enabled completion: **22/24 (91.7%)**.

[Full local experimental report](results/pc_validation/benchmark/summary.md)

[Raw planner trials](results/pc_validation/benchmark/gazebo_trials.csv) · [Fault trials](results/pc_validation/benchmark/faults.csv) · [Navigation arrivals](results/pc_validation/benchmark/arrivals.csv)

![Fault recovery comparison](results/pc_validation/benchmark/faults.png)

### Recorded demonstrations

- [Autonomous pick and place](docs/images/mission1.webm)
- [Cluttered environment](docs/images/02_cluttered_environment.webm)
- [Protective stop and recovery](docs/images/03_protective_stop_and_recovery.webm)
- [Walking pedestrian](docs/images/mission4.webm)
- [Object-pose recovery](docs/images/05_object_pose_recovery.webm)
- [Localisation recovery](docs/images/06_localisation_recovery.webm)

### Validation limitations

- All reported experiments are simulation-based.
- Grasp attachment is geometrically emulated.
- The walking pedestrian is a non-contact animated actor.
- The pedestrian extension is separate from the 162-trial benchmark.
- Safety experiments do not establish industrial safety certification.
- Predicted success probabilities are not yet independently calibrated.
<!-- PC_VALIDATION:END -->

## Results at a glance

### Kinematic benchmark (60 scenes × 8 episodes × 5 error levels, closed loop)

<!--KINEMATIC_TABLE:BEGIN-->
| method | σ = 3 cm / 0.03 rad | σ = 6 cm / 0.06 rad | σ = 15 cm / 0.15 rad |
|---|---|---|---|
| A sequential | 59 % done · 41 % failed | 56 % done · 44 % failed | 44 % done · 56 % failed |
| B reachability | 75 % done · 15 % failed | 63 % done · 26 % failed | 45 % done · 45 % failed |
| C robust (p_min 0.8) | 79 % done · 1 % failed | 70 % done · 3 % failed | 42 % done · 4 % failed |
| C robust, never refuse (p_min 0) | 86 % done · 3 % failed | 82 % done · 8 % failed | 67 % done · 23 % failed |

*done* = object grasped; *failed* = the robot tried and collided, missed or could not reach; the rest were refused. σ is the standard deviation of where the base really stops relative to its goal. 480 tasks per cell. The last row is the same decisions as C without refusals (exact: refused goals were also executed in the benchmark).

**At the arrival error measured in Gazebo** (stops 8.4 cm short along the approach, 3.4 cm / 3.9° spread; [`experiments/benchmark_measured.yaml`](experiments/benchmark_measured.yaml)):

| method | done | failed | refused |
|---|---|---|---|
| A sequential | 57 % | 43 % | 0 % |
| B reachability | 24 % | 66 % | 10 % |
| C robust, zero-mean model (no bias term) | 52 % | 27 % | 21 % |
| C robust, measured model | 72 % | 2 % | 26 % |
<!--KINEMATIC_TABLE:END-->

Full tables, confidence intervals, the open-loop results and calibration:
[`results/kinematic/summary.md`](results/kinematic/summary.md).

### Gazebo pick-and-place missions (headless, ground truth only for scoring)

<!--GAZEBO_RESULTS:BEGIN-->
**G1 — where each method parks the base.** 90 pick-and-place missions (3 scenes × 10 seeds per method), supervisor without runtime checks (`recovery:=none`), real detector, Gazebo ground truth for scoring.

| method | **picked and placed** | picked | safe refusal | failed attempt |
|---|---|---|---|---|
| A sequential | **33 % [19–51]** | 10/30 | 0 | 20 |
| B reachability | **0 % [0–11]** | 3/30 | 0 | 30 |
| C robust | **77 % [59–88]** | 24/30 | 1 | 6 |

Rates with 95 % Wilson intervals. *Safe refusal*: the robot stopped before acting; *failed attempt*: it acted and failed (missed, blocked, could not drive there, box outside the drop zone).

What went wrong — A: `nav_failed` 20; B: `arm_unreachable` 27, `place_unreachable` 3; C: `grasp_miss` 4, `refused` 1, `descent_blocked` 1, `stow_unplannable` 1.

**G2 — the supervisor under injected faults** (method C, 8 missions per cell). Picked and placed / missions, then what happened to the rest:

| injected fault | no checks (`none`) | checks, stop safely (`refuse`) | checks + recovery (`recover`) |
|---|---|---|---|
| stale task request (box moved 25 cm) | **0/8** (8 failed) | **0/8** (8 refused) | **8/8** |
| localisation kidnap (0.34 m, 0.15 rad) | **0/8** (8 failed) | **0/8** (8 refused) | **7/8** (1 failed) |
| person enters the protective zone | **7/8** (1 failed) | **0/8** (8 refused) | **8/8** |

![supervisor modes under faults](results/gazebo/faults.png)

With a person in the protective zone, the arm kept moving for 4.3 s on average without the safety monitor, and for 0.21 s (the time to stop) with it.
Recoveries cost 23 s of simulated time (median).

Across all 219 Nav2 arrivals of these missions (EKF + AMCL, goal checker 5 cm / 0.05 rad), the base stopped short along its approach in **218 of 219**, by 11.7 cm on average; AMCL's error at arrival had a median of 8.5 cm.

Everything per scene, the detector, grasp and placement errors, and every outcome: [`results/gazebo/summary.md`](results/gazebo/summary.md).
<!--GAZEBO_RESULTS:END-->

**Reading it.** A fixed stand-off is perfect when the floor in front of the counter is free
(`demo_open`) and useless when crates stand there: Nav2 cannot reach a pose that overlaps them.
Reachability alone parks at the edge of the arm's reach, and the real stop-short then leaves
the box out of reach — the failure the robust planner exists to avoid. C's failures cluster
under the overhead shelf (`demo_overhead`), where reaching under the board leaves little
margin; that scene is also the hardest in the benchmark. In G2, the checks turn every fault
into a safe stop, and recovery turns all but one of those back into a completed mission; the
exception was a Nav2 failure on the way to the workbench after a successful re-localisation.

## How it works

```
 plan base pose ──► drive (EKF + AMCL + Nav2) ──► localisation OK? ──► wrist camera: find the box
        ▲                                             │ no: back off, turn, drive again   │ not seen / partial:
        │                                             ▼                                   ▼ look wider / re-centre
        └─────── re-plan for the measured box ◄── P(success) from here ≥ 0.8? ──► pick (MoveIt)
                                                                                         │ protective stop: wait, resume
 plan place pose ◄───────────────────────────────────────────────────────────────── carry (stowed)
        └──► drive ──► localisation OK? ──► P(place) from here? ──► place ──► camera: is it in the zone?
```

1. **Candidates.** Base poses on rings around the estimated object (0.45–1.05 m, every 15°,
   facing it ±60°), footprint clear of the furniture.
2. **Nominal feasibility.** Closed-form UR5e IK for a top-down pre-grasp and grasp on the
   same IK branch, joint limits, manipulability `|det J| ≥ 0.008`, capsule clearance ≥ 3 cm.
3. **Robust score (method C).** Monte Carlo over arrival error (with the measured stop-short
   bias), object-estimate error and re-perception error; common random numbers, successive
   halving. Highest predicted success wins; refuse below `p_min = 0.8`. The place task uses
   the same planner in open loop (the drop point is only known in the map).
4. **Reliability from here.** After arrival the camera measures the box relative to the base;
   a closed-form check (same IK and clearance + the detector's covariance) decides whether to
   grasp or to re-plan.
5. **Execution.** The analytic IK solution goes to MoveIt as a joint goal; MoveIt checks the
   path against the real meshes.

Constraints are constraints, not weighted costs: a clearance violation can never be paid for
by a shorter drive. The only knob that trades completion for safety is `p_min`, and the
benchmark reports every value of it. Details: [`docs/formulation.md`](docs/formulation.md),
[`docs/architecture.md`](docs/architecture.md).

| method | how it picks the base pose |
|---|---|
| **A** sequential | fixed 0.40 m stand-off from the counter edge, facing it (navigate, then manipulate) |
| **B** reachability | best nominally feasible candidate (manipulability, shorter drive) |
| **C** robust | highest Monte Carlo P(success) under the error model; refuses if < `p_min` |

## Run it on your PC (Docker)

Linux with Docker; an NVIDIA GPU makes the Gazebo window smooth but is not needed (the
headless trials ran on 2 CPU cores without a GPU).

```bash
unzip RAMP-360.zip && cd RAMP-360                       # or: git clone …/RAMP-360.git
docker build -f docker/Dockerfile -t ramp360:jazzy .     # once, ~15 min
xhost +local:docker
docker compose -f docker/docker-compose.yml up -d ramp   # or ramp-nvidia (nvidia-container-toolkit)
docker exec -it ramp360_dev bash

# inside the container
cd /root/ramp_ws && source /opt/ros/jazzy/setup.bash
rosdep update && rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select ramp_core ramp_perception && colcon test-result --verbose

# one complete pick-and-place mission, with Gazebo and RViz
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_clutter method:=robust
```

Gazebo opens the dressed room; RViz shows the candidate base poses as arrows coloured by
predicted success. The robot drives to the chosen one, looks at the box, picks it, carries it
to the workbench and puts it in the taped zone. The result is appended to
`~/ramp_results/missions.csv`. Then try the faults:

```bash
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_open recovery:=recover fault:=intruder
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_clutter recovery:=recover fault:=stale_prior
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_open recovery:=refuse fault:=kidnap
```

| argument | values |
|---|---|
| `scenario` | `demo_open`, `demo_clutter`, `demo_overhead` |
| `method` | `sequential` (A), `reachability` (B), `robust` (C) |
| `recovery` | `none` (no checks), `refuse` (checks, stop safely), `recover` (checks + recovery) |
| `fault` | `none`, `stale_prior`, `kidnap`, `intruder` |
| `gui`, `rviz` | `true` / `false` (headless trials: both `false`) |
| `place` | `true` / `false` (pick only) |
| `bt_log_dir` | write a Groot2 `.btlog` of the behaviour tree |

Docker details and common problems: [`docker/README.md`](docker/README.md).

## Reproduce the results

| experiment | commands | output |
|---|---|---|
| unit tests (ramp_core 27, ramp_perception 5) | `colcon test --packages-select ramp_core ramp_perception && colcon test-result --verbose` | |
| kinematic benchmark (~7 min on 2 cores) | `ramp_benchmark --config … --experiment experiments/benchmark.yaml --out results/kinematic` then `scripts/analyze_benchmark.py` | `results/kinematic/` |
| Nav2 arrival error | `ros2 launch ramp_bringup goal_error_study.launch.py` then `scripts/fit_exec_noise.py` | bias + σ for `ramp_core.yaml` |
| benchmark at the measured error (~1 min) | `ramp_benchmark … --experiment experiments/benchmark_measured.yaml --out results/kinematic_measured` | `results/kinematic_measured/` |
| Gazebo G1 + G2 (about 5 h on 2 cores) | `scripts/run_gazebo_trials.sh` (see the protocol) then `scripts/analyze_gazebo_trials.py` | `results/gazebo/` |
| detector + grasp error fit | `scripts/fit_perception_error.py results/gazebo/*.csv` | σ for `box_detector.yaml`, `rel_sigma` |
| world textures / worlds | `scripts/make_textures.py`, `scripts/scenario_to_world.py` | `ramp_gazebo/models`, `worlds/`, maps |
| README tables | `scripts/update_readme.py` | this file |
| URDF ↔ planner model | `scripts/check_model_consistency.py` | 0.0 mm / 0.0° (TCP, tool axes, camera) |

Step-by-step protocol: [`docs/experiments.md`](docs/experiments.md).

## Repository layout

```
src/
  ramp_core/             C++17, no ROS: UR5e IK, collision model, planners A/B/C, from-here check,
                         look poses, benchmark, tests
  ramp_interfaces/       SelectBasePose / DetectObject services, LocalizationHealth / SafetyState messages
  ramp_description/      xacro: AMR base + column + UR5e (ur_description) + gripper; LiDAR, IMU,
                         wrist RGB-D; ros2_control; Gazebo plugins
  ramp_control/          diff drive, arm and gripper controllers
  ramp_gazebo/           generated (dressed) worlds, textures, scenario files, bridge, sim launch
  ramp_state_estimation/ robot_localization EKF, localisation-health monitor
  ramp_navigation/       Nav2 params (AMCL, NavFn, Regulated Pure Pursuit), generated maps
  ramp_perception/       box detector on the wrist point cloud (+ unit tests)
  ramp_moveit_config/    MoveIt 2 config; SRDF collision matrix generated by tools/srdf_collision_matrix
  ramp_planner/          /ramp/select_base_pose (pick and place) + RViz markers
  ramp_supervisor/       BehaviorTree.CPP pick-and-place mission with checks + recovery; safety monitor
  ramp_task/             Nav2 arrival-error study
  ramp_bringup/          full_task / goal_error_study launch files, RViz config
experiments/             benchmark definitions (assumed and measured error), zero-mean config
results/                 generated CSVs, summaries and figures (kinematic/, kinematic_measured/, gazebo/)
scripts/                 analysis, world/map/texture generation, fits, consistency checks, trial runner
docs/                    architecture, formulation, experiments, ten-week roadmap, images
docker/                  Dockerfile, compose (X11, optional NVIDIA), workflow notes
```

One scenario YAML drives everything: the benchmark generates it, `scripts/scenario_to_world.py`
turns it into the Gazebo world, the Nav2 map and the planner's collision scene, so all of them
describe the same furniture. See [`docs/architecture.md`](docs/architecture.md).

## Design decisions worth asking about

* **A column for the arm.** With the UR5e on the 0.40 m deck, top-down grasps on a 0.75 m
  counter were out of reach from almost every candidate. Mounting it at 0.70 m fixed that, as
  on most commercial mobile manipulators.
* **Re-perceive after arrival.** In open loop (reach for the pre-drive estimate through the
  localisation estimate) the best any method manages in the benchmark is 12.1 % of tasks: 2 cm object error
  plus 3 cm localisation error already exceeds the gripper's 2 cm tolerance. Method C predicts
  this and refuses every open-loop task instead of attempting it.
* **Measure the arrival error; don't assume it.** The planner first assumed zero-mean
  arrival noise. Ground truth showed the robot stopped **short along its approach in 20 of
  20 missions** (8.7 cm on average, with a 5 cm goal tolerance), and again in 14 of 14 goals
  of the dedicated study (8.4 cm). Nav2's stateful goal checker
  accepts the first pose inside the tolerance circle, judged on AMCL's estimate. The fix was
  a model change, not a tuning change: an approach-direction bias, fitted by
  `goal_error_study` + `fit_exec_noise.py` and shipped in `ramp_core.yaml`. At the measured
  error, the bias term lifts C from 52 % to 72 % completed and cuts failed attempts from 27 %
  to 2 % (`results/kinematic_measured/`). In the earlier pick-only Gazebo runs (nine missions
  per arm, `results/gazebo/archive_v2_pick_only/`) the two variants were too close to
  separate (7/9 vs 6/9). After the EKF was added (week 7) the bias grew: 218 of the 219
  arrivals of the final missions stopped short, by 11.7 cm on average. `ramp_core.yaml` still
  holds the value those missions ran with; `scripts/fit_exec_noise.py results/gazebo/arrivals.csv`
  prints the refit, and re-running with it is the next turn of the loop.
* **Planner and executor share one IK.** In the first Gazebo runs, MoveIt was given pose goals
  and often failed to find a goal state the planner's analytic IK had solved, so the
  comparison measured MoveIt's IK sampling rather than the base placement. The mission now
  hands MoveIt the planner's own joint solution (same branch for pre-grasp and grasp); pose
  goals are only a fallback. Those first runs are kept in `results/gazebo/archive_v1_pose_targets/`.
* **Ground truth only for scoring and fault injection.** Nav2, perception, the planner, MoveIt
  and the supervisor never see Gazebo's true poses. The MoveIt planning scene is placed with
  the robot's own localisation estimate.
* **Detect in the base frame, not the map.** The detector reports the box in the map, but the
  supervisor converts it back to the base through the same transform before grasping, so
  AMCL's error (median 8.6 cm in the map over the Gazebo missions) cancels and the grasp error stays in
  millimetres.
* **One behaviour tree, three behaviours.** Every check is a condition and every recovery a
  fallback branch that starts with `RecoveryEnabled`, so `none`, `refuse` and `recover` run the
  same tree. That is what makes the fault experiment a fair comparison.
* **A safety monitor outside the mission logic.** The base command passes through it (held
  while the arm is out); LiDAR returns the static map cannot explain cancel the arm's
  trajectories. Without it, the arm kept moving next to a person.
* **Bugs the full system exposed.** Large point clouds over best-effort QoS (most dropped);
  a base-relative planning scene leaving a phantom counter over the workbench after a drive;
  the supervisor starting before the controllers published joint states. Each is fixed and
  described in [`docs/architecture.md`](docs/architecture.md).
* **The planner and the URDF cannot drift apart unnoticed.** `check_model_consistency.py`
  compares them (TCP, tool axes and wrist camera: 0.0 mm / 0.0° over 500 random
  configurations), and the SRDF collision matrix is generated from 20 000 sampled states with
  MoveIt's own collision checker.

## Limitations

* **Simulation only.** No real robot was used. Gazebo's rendering is clean and its depth camera
  almost noise-free, so the detector's millimetre error is optimistic; AMCL in a furnished
  room is friendlier than in a busy warehouse.
* **A known object.** The detector finds one red box of known size by colour and geometry.
  It is a stand-in for a learned detector, not one.
* **Emulated grasp.** The grasp is scored geometrically (TCP within 2 cm / 2 cm of the real
  grasp point); the box is then swapped for one welded to the wrist. Contact forces and slip
  are not simulated, and there is no force/torque sensing.
* **Open-loop place.** The drop point is reached through AMCL (about 5 cm, 1σ), hence the
  ±15 cm drop zone; the camera check cannot see that part of the error.
* **Injected faults.** The stale request, the kidnap and the intruder are produced by the test
  harness at fixed moments; real faults arrive at worse times.
* **The safety monitor is an illustration**, not a safety function (that belongs in certified
  hardware).
* **Approximate planner collision model.** Capsules along the DH segments; MoveIt does the
  exact mesh check at execution time.
* **Known furniture.** The planner's scene comes from the map, not from live sensing.
* **Error model.** A constant stop-short bias along the approach plus Gaussian spread, the same
  everywhere in the room. Real arrival error also depends on path shape and nearby obstacles.
* **Sample sizes.** 30 Gazebo missions per method resolve large differences, not small ones;
  the fault cells (8 missions) show what each mode does, not precise rates.

## Prior work

Choosing where to stand by the probability that the manipulation succeeds under state
uncertainty is the idea of **Action-Related Places** — F. Stulp, A. Fedrizzi, L. Mösenlechner,
M. Beetz, *Learning and Reasoning with Action-Related Places for Robust Mobile Manipulation*,
JAIR 43 (2012). ARPlace learns the success model from experience. RAMP-360 computes it from a
kinematic model and an explicit error model, measures that error model from its own Nav2
stack, and runs inside ROS 2 Jazzy, Nav2 and MoveIt 2. Method B is the standard
reachability-map baseline.

UR5e kinematics follow K. P. Hawkins, *Analytic Inverse Kinematics for the Universal Robots
UR-5/UR-10 Arms* (2013). The UR5e model and meshes come from Universal Robots'
`ur_description` (BSD-3-Clause), used as a dependency, not copied.

## Roadmap

How the project was built in ten weekly stages (six for the core, four to complete the
original proposal), what each stage proves, how it maps to the proposal's stages, and what is
left to do on a desktop (demo GIF): [`docs/roadmap.md`](docs/roadmap.md).

## License

Apache-2.0, see [`LICENSE`](LICENSE).
