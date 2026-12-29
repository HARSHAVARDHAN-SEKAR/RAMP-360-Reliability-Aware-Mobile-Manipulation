# V2 experiment 35–39: stationary stand-off seating

**Simulation-only commissioning. Do not execute on physical hardware.**

## Motivation

In the completed nominal 3 N force-seating cohort (25–29), 4 of 5 trials
passed; one exhibited a large payload tilt. In the 4 N cohort (30–34),
all five lift evaluations passed and peak lift tilt was below 0.076 degrees,
but only three complete transfers passed. The first positive support
observations during lowering exceeded 9 N in every trial. Run 32 failed
because excessive reaction persisted into stationary seating; run 33
failed waiting for a terminal lower action after a cancellation request.
The results are descriptive observations of small nominal cohorts, not
general success probabilities.

## Isolated change

- Keep the 4 N preload, 70 mm deep grasp, yaw index 1, reference pregrasp
  run 07, transport/lower time scales 8/16 and low-bandwidth centre control.
- Plan the lower trajectory to a **nominal 0.25 mm stand-off** above the
  support. Sampled lower proxy clearance must be at least 0.10 mm; the
  terminal proxy clearance must be between 0.10 and 0.40 mm.
- Require a normal successful trajectory endpoint, no observed early
  target/support contact, and a fresh measured-arm FK check of the
  nominal proxy clearance. Early contact aborts; no release qualifies.
- Keep the arm stationary while slowly reducing mean closing effort
  under the existing bounded seating policy (4 N to 0.8 N, 0.75 N/s,
  existing approximately 5.83 s simulated timeout).
- The first positive support observation (at least 0.2 times nominal
  weight) must occur during stationary seating, with a fresh source stamp.
  Support reaction above 2.5 times nominal weight aborts seating. Keep
  the existing sustained-load band (0.8 to 1.3 times nominal weight,
  at least 0.20 s), bilateral contact and 1 mm loaded-finger guard,
  positive-load release check and offline lift/placement metrics.
- Limit measured joint drift relative to the verified endpoint to
  0.0001 rad during seating and release/placement hold, in addition to
  the original arm-at-rest velocity gate.
- No further lowering is commanded after the stand-off endpoint.
  The payload is allowed to settle within closed fingers under gravity;
  this is not guaranteed slip-free. The chosen clearance is an experiment,
  not a measured physical clearance or a validated optimum.
- No Gazebo attachment. MoveIt nominal collision proxy only. Actual object
  pose/clearance can differ from the proxy; object GT remains offline
  scoring only. No calibrated hardware forces, independent watchdog,
  mobile-base payload transport or hardware validation.

## First trial

Use the sourced ROS 2 Jazzy workspace inside the dev container. Stop
any manually launched simulator first. Run only trial 35 before expanding
the cohort, check the approach report, trace, plan report and summary.
Preserve failed and successful evidence; never retry the same run number
or delete evidence to force the runner to rerun.

```bash
python3 experiments/v2/physical_robot/repeat_stationary_transfer.py \
  --execute-simulation --first 35 --last 35
```

Check nominal measured clearance and first support observation, peak
stationary reported support reaction, stable-load span and placement
error. If the run aborts, inspect the precise stage/reason and trace;
do not change thresholds or increase force merely to obtain a pass.

The new runner requires matching protocol provenance and rejects a
contact-canceled lower, missing measured endpoint verification, early
contact, missing fresh seating observation or reported stationary overload
as a passing V6 run. V5 and earlier protocols remain separate.
