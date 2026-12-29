# RAMP-360 V2.0 — simulation research release

**Reliability-aware mobile manipulation: risk modelling, measured execution and contact-based manipulation in ROS 2 Jazzy / Gazebo Harmonic.**

RAMP-360 V2 extends the V1 mobile-manipulation pipeline (Nav2, AMCL/EKF, MoveIt 2, C++17 planner, BehaviorTree.CPP supervision and recovery). It investigates where robust planning assumptions fail and how to verify physically simulated manipulation without welding the object to the robot.

- [V2 research findings and limitations](docs/RAMP360_V2_VALIDATION.md)
- [Final campaign and release instructions](docs/RAMP360_V2_RELEASE.md)
- [Historical/final campaign results](results/v2_research/final_release/README.md)
- [Original V1 system and setup](README.md)
- [Research implementation notes](research/v2/README.md)

## Architecture

```mermaid
flowchart TD
    A["Known scenario prior"] --> B["Robust base placement planner"]
    B --> C["Nav2 + AMCL/EKF + enforcing safety monitor"]
    C --> D["Settled unloaded base / estimated pose"]
    D --> E["MoveIt look trajectory + wrist RGB-D detection"]
    E --> F["Fresh measured-state pregrasp and descent"]
    F --> G["Effort-controlled bilateral finger contact"]
    G --> H["Lift and stationary 100 mm transfer"]
    H --> I["Support reaction + stationary load gate"]
    I --> J["Release / placement hold"]
    K["Gazebo object ground truth"] -. "evaluation only" .-> J
```

The diagram is the **experimental integrated mission architecture**. The final campaign validated the sequence through stationary horizontal transfer in one mission, but no integrated mission completed verified release/placement. The previously demonstrated V1 full-room mission uses emulated grasp attachment. V2's validated contact path used a stationary base, physical collision and friction; MoveIt uses a nominal carried collision proxy for planning only.

## Demonstrated evidence

- V1: robust placement completed 28/30 Gazebo trials versus sequential 9/30 and reachability 0/30; recovery completed 22/24 trials. These are legacy emulated-grasp missions.
- Arrival replay: 222 arrivals; every stop was short along its approach (mean −111.1 mm). A ground-truth oracle reduced one-step prediction RMSE from 35.6 mm to 23.0 mm, but the AMCL residual proxy worsened RMSE to 79.3 mm. Neither is deployed as an adaptive controller.
- Conditional kinematic calibration: separate development and held-out seeds; 563 attempted held-out goals; ECE 0.188 → 0.036 and Brier 0.196 → 0.164 after pooled calibration. A separate regime-conditioned study gave lower Brier (0.132 vs raw 0.224 over 548 attempted goals), but the nominal raw model remains competitive and condition labels are not deployment-ready.
- Active perception recovery: fixed and active policies completed 10/10 each in a matched pilot; mean recovery time increased from 22.79 to 30.77 s with active view selection. A subsequent guarded pilot also completed 10/10 per arm. No claim of superiority.
- Contact commissioning: three bounded low-bandwidth PI jaw stages passed; first stationary lift 116.2 mm without simulator attachment. Run 09 performed a 100 mm same-counter transfer, 118.0 mm minimum lift and 5.78 mm maximum horizontal placement error.
- Repeatability: the best complete observed stationary cohort was V4 force seating (4/5); V5 and V6 each passed 3/5 with five successful lift evaluations. V6 reduced mean first reported support reaction by 44.3% relative to V5 but did not increase complete-transfer count.

## Final campaign (29 December 2026)

| Evidence | Outcome |
|---|---:|
| ROS-independent regression tests on the development laptop | 200/200 |
| V4 stationary force seating (best observed complete cohort) | 4/5 |
| V6 nominal 0.25 mm stand-off | 3/5 |
| V7 nominal 0.10 mm stand-off | 1/5 complete, 5/5 lifts |
| Integrated nominal missions | 0/3 complete; 1/3 navigation and contact transfer |
| Final campaign process cleanup | 8/8 |

V7 run 43 passed with 119.9 mm minimum lift and 0.174 mm horizontal placement error. Runs 40 and 42 aborted for early support contact; 41 and 44 exceeded the stationary support-reaction limit. Tightening clearance **did not improve complete-transfer repeatability**. The V4 3 N force-seating configuration remains the best observed stationary cohort, not a statistically established optimum.

Integrated mission 01 drove 2.73 m (simulation ground truth, evaluation only), passed a fresh wrist-RGB-D observation (981 top-face points per frame), bilateral contact, lift (119.9 mm minimum rise) and horizontal transfer. It aborted at stationary seating before release because support load did not stabilize. Missions 02 and 03 were rejected by an inactive Nav2 action server before lifecycle activation; this is a startup readiness limitation, not evidence that the planned route was infeasible. No failed trial was retried and all eight runs reported successful process cleanup.

The final campaign is **finished, with non-passing results**. The source and raw evidence are retained unchanged; no lifecycle fix or new controller tuning is claimed. See [validation findings](docs/RAMP360_V2_VALIDATION.md) for all trial outcomes and [release notes](docs/RAMP360_V2_RELEASE_NOTES.md) for the frozen release scope.

## Reproduce the final experiment

In the existing development container, from the workspace root with ROS and overlay sourced:

```bash
bash scripts/run_v2_release_validation.sh --execute-simulation
```

This command is for a fresh evidence workspace only: it refuses to overwrite the archived final campaign. It runs repository offline tests, five V7 stationary trials, and three independent integrated nominal missions with V4 control, then generates a CSV, JSON, Markdown and plots. No retries of failed run IDs. Do not delete the release evidence to rerun it. Stop and retain evidence if cleanup fails.

**Research scope:** simulation only, known nominal geometry and payload, no calibrated physical force sensing, safety certification, hardware deployment, mobile-base payload transport, independent watchdog or validated integrated fault-recovery campaign. Negative findings are part of the release.
