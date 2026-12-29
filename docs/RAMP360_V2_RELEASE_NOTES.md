# RAMP-360 V2.0 — Reliability-Aware Mobile Manipulation

**Simulation research release · ROS 2 Jazzy · Gazebo Harmonic · C++17 · Python · Nav2 · MoveIt 2**

RAMP-360 V2 extends the original reliability-aware mobile manipulator with execution-bias replay, held-out kinematic probability calibration, active-perception recovery experiments, and effort-controlled contact-based grasping of a dynamic simulated object.

## Research highlights

- Reliability analysis of 222 navigation arrivals: a systematic stopping-short bias of 111.1 mm.
- Held-out kinematic calibration: on 563 attempted goals, Brier score 0.196 → 0.164 and ECE 0.188 → 0.036; probabilities are not deployed as a validated online adaptive controller.
- Fixed versus active/guarded view recovery comparisons, including negative findings and fixed-view fallbacks.
- Bounded low-bandwidth PI jaw control, bilateral contact verification, simulated support reaction and force-aware seating.
- Complete contact-based stationary pick, lift, transfer and place without a Gazebo welded attachment. Best observed stationary cohort: V4, 4/5 complete.
- Final campaign: V7 1/5 complete, 5/5 lift evaluations passed. Nominal integrated missions: 0/3 complete. One mission successfully navigated, detected the object with the wrist RGB-D camera, grasped, lifted and performed horizontal transfer but aborted before release; two missions encountered a Nav2 lifecycle activation race.
- All 200 offline regression tests passed on the development laptop; all eight final trial runners reported successful cleanup. Raw reports, traces, plots and scripts preserve successful and failed outcomes.

The original V1 full-room mission uses emulated grasp attachment. V2 contact-based manipulation is stationary when loaded. This release does not claim successful autonomous end-to-end physical manipulation, loaded-base payload transport, calibrated hardware force sensing, safety certification, or statistical reliability from small nominal cohorts. The final experiments were completed; integration and placement reliability gates were not met. The source and failed evidence are retained unchanged for future investigation.

See [V2 overview](../README_V2.md), [research evaluation](RAMP360_V2_VALIDATION.md), and [final campaign results](../results/v2_research/final_release/README.md).
