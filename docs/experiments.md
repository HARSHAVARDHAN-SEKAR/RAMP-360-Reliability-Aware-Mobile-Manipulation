# Experiments

Four experiments, from cheap to expensive. Each one has a script that produces a CSV and a
script that turns the CSV into `summary.md`. No number in the README is typed by hand.

## 1. Kinematic benchmark (minutes, no simulator)

Tests the decision itself, the base pose, against thousands of sampled executions.

```bash
cmake -S src/ramp_core -B build-core -DCMAKE_BUILD_TYPE=Release && cmake --build build-core -j
./build-core/ramp_benchmark --config src/ramp_core/config/ramp_core.yaml \
    --experiment experiments/benchmark.yaml --out results/kinematic --threads 4
python3 scripts/analyze_benchmark.py results/kinematic
```

**Protocol.** 60 generated scenarios (counter 0.70–0.80 m high, object 8–50 cm behind the
edge, a shelf board 0.50–0.65 m above the counter in 35 % of scenes, 0–3 floor obstacles,
random start). 8 episodes per scenario. In every episode:

* one object estimate is drawn (σ = 2 cm horizontal, 1 cm vertical) and given to **all**
  methods;
* each method picks a base pose;
* the pose is executed once with the **same** random disturbances for all methods (common
  random numbers);
* arrival error σ is swept 0 → 15 cm / 0.15 rad, in closed loop (re-perceive after arrival)
  and open loop.

Methods: A sequential, B reachability, C robust (knows the true σ), C fixed-model (always
assumes 6 cm / 0.06 rad: what happens when the noise model is wrong).

**Metrics.** Completed (object grasped), failed attempts (tried and collided, missed or could
not reach), refused, and success when attempted. 95 % Wilson intervals. Plus C's calibration
(predicted vs observed, including shadow runs of refused goals) and the full
completion / failed-attempt curve over the refusal threshold $p_{\min}$.

**Ground-truth solvability.** A scenario is *solvable* if any candidate is nominally feasible
for the true object. Refusing an unsolvable task is the correct answer, and the summary reports
refusals split by solvability.

## 2. Nav2 arrival error in Gazebo (tens of minutes)

Measures the input the robust planner depends on most.

```bash
ros2 launch ramp_bringup goal_error_study.launch.py scenario:=demo_open n_goals:=40
python3 scripts/fit_exec_noise.py ~/ramp_results/goal_error_demo_open.csv
```

Goals are drawn from the same distribution as the planner's candidates (rings around points
on the counter, facing them ±60°, footprint clear). With `return_to_start:=true` (default) the
robot drives back to the scenario start before every goal, so each goal is approached the way
a mission approaches it. That matters, because the dominant error is a stop-short bias **along
the approach direction**. For each goal the study logs where the robot came from, the goal,
the ground-truth pose reached, and AMCL's belief.

A first run without returning to the start (short hops between nearby goals,
`results/gazebo/goal_error_demo_open_short_hops.csv`) showed almost no bias along the goal
heading (−1.6 cm), but −5.3 cm along the approach direction, with 96 % of arrivals short. That
is how the mechanism was found. The fit prints σ along / across the goal
heading, heading σ, bias, and a YAML snippet for `noise:` in `ramp_core.yaml`, plus a
`measured` level for `experiments/benchmark.yaml`.

**Then close the loop:** paste the snippet, rebuild, re-run experiment 1 with the `measured`
level, and re-run experiment 3. The robust planner now reasons with this stack's real arrival
error instead of an assumption.

## 3. Gazebo pick-and-place missions (about 1.5–3 min each, headless)

The whole system: plan → drive (EKF + AMCL + Nav2) → localisation check → wrist camera →
detector → reliability check → MoveIt pick → carry → plan and drive to the workbench → place →
camera verification. Each mission appends one row to a CSV (planner decision and prediction,
arrivals, detector error, grasp error, placement error, every recovery and its time, safety
stops, outcome) and one row per Nav2 arrival to `arrivals.csv`.

**G1 — base-placement methods.** 3 scenarios × 3 methods × 10 seeds = **30 missions per
method**, supervisor in `recovery:=none`, so the outcome is decided by where each method
parks the base (and the detector still measures the box: closed loop).

```bash
SEEDS="$(seq 1 10)" RECOVERY=none OUT=~/ramp_results/gazebo_trials.csv scripts/run_gazebo_trials.sh
```

**G2 — the supervisor under faults.** Method C, 2 scenarios × 4 seeds = 8 missions per cell,
three injected faults × three supervisor modes:

| fault (`fault:=`) | what the test harness does | what should catch it |
|---|---|---|
| `stale_prior` | the task request places the box 25 cm along the counter from where it really is | the wrist camera: box missing or only partly in view → re-look, re-plan |
| `kidnap` | right after the robot arrives, AMCL is re-initialised 0.34 m / 0.15 rad off with a wide covariance | localisation health → back off, turn, drive again |
| `intruder` | 1 s into the pick, a person appears 0.7 m beside the robot for 8 s | safety monitor → protective stop, resume when clear |

| mode (`recovery:=`) | checks | recovery | safety monitor |
|---|---|---|---|
| `none` | — | — | observe only (measures how long the arm moved with a person in the zone) |
| `refuse` | ✓ | — (stop safely with the reason) | enforcing |
| `recover` | ✓ | ✓ | enforcing |

```bash
METHODS=robust RECOVERY="none refuse recover" FAULTS="stale_prior kidnap intruder" \
  SCENARIOS="demo_open demo_clutter" SEEDS="1 2 3 4" OUT=~/ramp_results/faults.csv \
  scripts/run_gazebo_trials.sh
python3 scripts/analyze_gazebo_trials.py --methods ~/ramp_results/gazebo_trials.csv \
  --faults ~/ramp_results/faults.csv --arrivals ~/ramp_results/arrivals.csv
```

or one mission with the GUI and RViz:

```bash
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_clutter method:=robust
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_open recovery:=recover fault:=intruder
```

**Outcome classes.** *Success*: picked and placed inside the ±15 cm zone (ground truth).
*Safe refusal*: the robot stopped before acting (planner refusal, failed check, protective stop
it did not resume from). *Failed attempt*: it acted and failed (missed grasp, blocked arm,
Nav2 failure, box outside the zone, or `false_success`: the supervisor reported success but
ground truth disagrees). Rates carry 95 % Wilson intervals.

**Scenarios.** `demo_open`, `demo_clutter` and `demo_overhead` are benchmark scenarios 42, 24
and 1 (chosen because the three methods behave differently on them in the kinematic
benchmark), each with the same workbench and drop zone added. Generate more with

```bash
python3 scripts/scenario_to_world.py results/kinematic/scenarios/s017.yaml --name my_scene
colcon build --packages-select ramp_gazebo ramp_navigation
```

## 4. Measurements that feed the models

| what | how | where it goes |
|---|---|---|
| Nav2 arrival error | `goal_error_study` and every mission's `arrivals.csv` → `scripts/fit_exec_noise.py` | `noise:` in `ramp_core.yaml` (planner) |
| detector error, closed-loop grasp error | mission rows → `scripts/fit_perception_error.py` | `box_detector.yaml` σ; `noise.rel_sigma` |
| localisation health thresholds | AMCL covariance vs ground truth, normal and kidnapped (`docs/architecture.md`) | `ramp_state_estimation/config/ekf.yaml` |

The values in the configuration are the ones the reported experiments ran with. The fits on
the new data are printed in `results/gazebo/summary.md`; when they differ, update the
configuration and re-run, so that a result is always produced by the model it reports.

## Honest reading of the results

* Experiment 1 tests the **decision** under an assumed error model. It does not prove the
  error model is right; experiments 2 and 4 measure it.
* G1 and G2 test the **system** end to end with real arrival, localisation and detection
  errors. 30 missions per method resolve large differences, not small ones: read the
  intervals. G2's cells (8 missions) show *what each mode does* with a fault, not a precise rate.
* Gazebo's rendering is clean and its depth camera nearly noise-free, so the detector's
  millimetre error is optimistic for a real camera. The grasp is emulated (scored by geometry,
  shown by a joint), and faults are injected by the harness; see the README's limitations.
