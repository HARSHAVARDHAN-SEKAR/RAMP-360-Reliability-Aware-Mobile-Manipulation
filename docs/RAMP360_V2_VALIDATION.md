# RAMP-360 V2 research evaluation

## Research questions

1. **Risk prediction:** Is a fixed execution-noise model consistent with actual navigation arrivals, and do calibrated probabilities improve held-out kinematic prediction?
2. **Perception recovery:** Does active view selection improve task recovery relative to the original fixed view?
3. **Contact manipulation:** Can a full simulated mobile manipulator retain a dynamic object through a lift and a stationary transfer, then release on verified support, without Gazebo attachment?
4. **System integration:** Can the unloaded robot autonomously navigate, re-observe and execute the same contact-based task from its reached base pose?

All reported evidence is simulation or replay. The predeclared final tighter-clearance and integrated mission experiments were executed on 29 December 2026. All eight final attempts completed their runner lifecycle with successful cleanup; the stationary and integrated runners both returned status 2 because at least one trial did not pass. All 200 offline Python tests passed on the development laptop (see [campaign log](../results/v2_research/final_release/campaign.log)).

## 1. Planning and estimation

Source: [arrival replay](../results/v2_research/replay/report.json), [kinematic calibration](../results/v2_research/calibration_report/report.json), [regime calibration](../results/v2_research/regime_calibration/report.json).

| Evaluation | Result | Interpretation |
|---|---:|---|
| V1 robust vs sequential vs reachability | 28/30 vs 9/30 vs 0/30 | Emulated-grasp mission comparison |
| V1 recovery | 22/24 | Legacy injected-fault missions |
| Navigation arrivals | 222/222 short; mean −111.1 mm | Systematic execution bias |
| Fixed / oracle / AMCL proxy one-step RMSE | 35.58 / 23.05 / 79.32 mm | Offline chronological replay; oracle unavailable on hardware, proxy inadequate |
| Held-out pooled calibration (563 attempted goals) | Brier .1956 → .1637; ECE .1876 → .0360 | Conditional kinematic success, not Gazebo or task success |
| Independent regime study (548 attempted goals) | Brier raw .2235; pooled .1783; conditioned .1324 | Conditioned model beats pooled in Brier, but uses regime labels; ECE raw .2115, pooled .0018, conditioned .0089 |

Important negative finding: pooled calibration can significantly degrade nominal-condition accuracy; calibration must not be deployed as a general acceptance policy. Refusals are excluded from conditional prediction scores. The estimator and calibrators are research components, **not an online validated adaptive closed-loop planner**.

## 2. View policy

Source: [pilot](../results/v2_research/view_ablation/report.json), [guarded follow-up](../results/v2_research/view_guarded_confirm/report.json), [seed 15 stress observation](../results/v2_research/view_guarded_seed15/report.json).

| Study | Fixed | Active | Guarded |
|---|---:|---:|---:|
| Initial completion | 10/10 | 10/10 | — |
| Initial mean recovery time (s) | 22.79 | 30.77 | — |
| Guarded confirmation completion | 10/10 | 10/10 | 10/10 |
| Guarded confirmation mean recovery (s) | 14.70 | 17.46 | 21.30 |
| Seed 15 recovery (s; one trial per mode) | 5.78 | 4.80 | 61.82 |

Active mode has a fixed-view fallback; matched seeds are not identical physics executions. All three methods succeeded on the follow-up, and active/guarded views did not reduce mean recovery time. This is an informative bounded pilot, not statistical evidence of superiority.

## 3. Contact manipulation

The effort-mode URDF replaces the position-command fingers, removes the Gazebo detachable-joint plugin, adds explicit left/right target collision sensing and keeps the box dynamic. The first two jaw commissioning trials failed. A bounded PI controller (`kp=12`, `ki=25`, 2 N cap during opening commissioning) passed all three unloaded jaw-motion stages; no force sensor is inferred from effort commands.

The first demonstrated full-robot stationary lift raised the object at least 116.2 mm with bilateral contact throughout its hold. Run 09 completed the stationary 100 mm transfer, a 118.0 mm minimum lift, support-confirmed release, and 5.78 mm maximum horizontal placement error. The successful video is [22_full_robot_contact_based_pick_transfer_place.webm](images/22_full_robot_contact_based_pick_transfer_place.webm), if present in the checkout.

### Repeatability and bounded intervention

See [generated table](../results/v2_research/final_release/README.md) and [trial-level CSV](../results/v2_research/final_release/stationary_trials.csv). Each cohort changes a protocol, so do not aggregate their pass rates or present them as independent held-out reliability estimates. Infrastructure errors, abandoned attempts and missing reports are distinct. Only run 20 is available from IDs 20–24; the four missing IDs are not counted as observed failures.

| Protocol | Observed passes | Lift passes | Key finding |
|---|---:|---:|---|
| 10–14 first contact | 2/5 | 4/5 | Touchdown and retention sensitivity |
| 15–19 confirmed contact | 1/5 | 5/5 | Longer confirmation alone insufficient |
| 20 deep grasp | 0/1 | 1/1 | Tilt and lost settled support |
| 25–29 3 N force seating | 4/5 | 5/5 | Best observed complete cohort; one tilt failure |
| 30–34 4 N preload | 3/5 | 5/5 | Better lift tilt, large lowering reactions |
| 35–39 0.25 mm stand-off | 3/5 | 5/5 | First support reaction mean 5.172 N vs 9.288 N in 30–34 (44.3% lower) |
| 40–44 0.10 mm stand-off | 1/5 | 5/5 | Two early contacts, two stationary overloads; tighter clearance worsened observed completion |

Run 36/39 exceeded 4.9 N stationary overload limit; do not increase that limit. The V5 first-reaction measurements occur during lowering; V6 observations occur during stationary seating, so the numerical reduction describes two different mechanisms, not a controlled comparison of impact force. V6 successful placement errors are sub-mm in this nominal geometry, not hardware positioning accuracy.

The final V7 protocol reduces nominal proxy clearance to 0.10 mm with a 0.04–0.16 mm terminal window, retaining 4 N nominal preload, 4.5 N cap, fresh contacts, 1 mm loaded-finger guard, 0.0001 rad stationary drift bound and the same 2.5 × nominal-weight overload gate. Actual clearance differs from the planning proxy. Early support contact aborts. The final V7 cohort establishes that tightening clearance reduced the observed completion count, so it is not selected as a superior controller.

#### Final stationary trial breakdown

| Run | Minimum lift rise (mm) | First stationary support reaction (N) | Outcome |
|---:|---:|---:|---|
| 40 | 118.317 | Not reached | Early support contact before stationary seating |
| 41 | 119.945 | 5.021 | Stationary overload (> 4.9 N) |
| 42 | 92.261 | Not reached | Early support contact before stationary seating |
| 43 | 119.906 | 3.799 | Pass; horizontal placement error 0.174 mm |
| 44 | 119.901 | 5.183 | Stationary overload (> 4.9 N) |

V7 first stationary support reaction mean was 4.668 N over only three observed reactions. The two early-contact aborts are excluded from this mean; it cannot establish a general reduction in support reaction. All five lifts passed and all five runner cleanup operations passed. For the sole successful placement, the stable load span was 0.204 s (11 observations), above the 0.20 s criterion. No trial was retried. The 4.9 N overload criterion was unchanged.

## 4. Integrated mission experiment

Predeclared three independent starts in the same `demo_open` scenario. The base is spawned at the scenario start, not at a hand-picked goal. Use robust base-placement service, Nav2 and estimated map/base TF, enforce safety/health status, stop and settle, then plan a collision-checked wrist-camera look. A fresh complete observed base-relative XY/yaw updates the target; known level counter height provides nominal Z after a bounded observation check. Furniture positions are transformed from the map using the estimated base pose. No pregrasp trajectory or joint endpoint is replayed.

Use the existing V4 3 N force-seating configuration in this nominal mission because it gave the best observed complete stationary cohort, independently of V7. The intended task is placement on the same counter after a 100 mm transfer; the base is stationary when loaded. No ground-truth object pose enters motion control. The GT base anchor checks simulated stationary drift; GT start/arrival motion is also recorded for offline navigation scoring; the final fixed map target is used for offline ground-truth placement scoring. Localization-health messages report the latest AMCL filter update (not an independent fresh pose measurement). Safety monitoring is an experimental simulation interlock, not certified hardware protection. No dynamic obstacle/fault injection in this integrated campaign.

A mission pass requires successful Nav2 action and measured movement, fresh valid observation, full contact-based lift/transport/lower/release/placement stages, sustained stationary support-load verification, offline lift/placement metrics and verified process cleanup. Every attempt is retained.

### Actual results

| Mission | Nav2 and handoff | Fresh wrist observation | Contact-based lift and horizontal transfer | Verified release and placement | Outcome |
|---|---|---|---|---|---|
| 01 | Pass | Pass (981 points/frame) | Pass | Not attempted | Stationary seating failed |
| 02 | Goal rejected | Not attempted | Not attempted | Not attempted | Nav2 lifecycle readiness race |
| 03 | Goal rejected | Not attempted | Not attempted | Not attempted | Nav2 lifecycle readiness race |

Mission 01 used estimated map/base TF for navigation. Reported ground-truth base movement was 2.733 m, estimated arrival horizontal error 42.5 mm, and evaluation-only ground-truth arrival error 137.4 mm. The wrist point cloud supplied a fresh base-relative target observation (981 top-face points/frame, not partial). Both fingers retained contact throughout the 122-sample lift hold; minimum object rise was 119.914 mm. The horizontal arm transfer action completed. Lowering was canceled on reported support reaction of 5.865 N during motion; the following stationary seat was not verified. The last reported stationary upward reaction was 1.122 N, with zero qualifying stable-load observations over the required interval. Release and placement hold were not performed. This demonstrates navigation-to-contact transfer, **not an autonomous end-to-end physical pick-and-place mission**.

In missions 02 and 03, the Nav2 bt_navigator log explicitly records "Action server is inactive. Rejecting the goal." The goal was sent before lifecycle activation; an action server being discoverable alone is not sufficient readiness evidence. The two rejected missions remain failures in the original three-mission denominator. The start-up lifecycle race remains a known issue in the frozen code; a bounded ACTIVE-state gate before sending a goal is future work. No controller tuning or threshold relaxation was carried out after the final campaign.

Sources: [mission 01 navigation](../results/v2_research/physical_robot/integrated_mission_01/navigation_report.json), [observation](../results/v2_research/physical_robot/integrated_mission_01/observation_report.json), [contact report](../results/v2_research/physical_robot/integrated_mission_01/approach_report.json), [mission 02 launch log](../results/v2_research/physical_robot/integrated_mission_02/navigation_launch.log), [mission 03 launch log](../results/v2_research/physical_robot/integrated_mission_03/navigation_launch.log). All three runner cleanup operations passed.

## Conclusions and release scope

RAMP-360 advances experimentally grounded base-placement research and demonstrates real contact physics in Gazebo. The strongest claim is **contact-based stationary manipulation in full-robot simulation**, plus separately evaluated navigation, planning, perception and recovery. The integrated mission also demonstrated navigation, fresh perception and contact-based stationary transfer in one partial run, without verified placement. Online independent residual estimation/adaptation, deployment of probability calibration, comparative held-out Gazebo layouts, calibrated force sensing, hardware tests and loaded-base transport are future work. This is a frozen research release: the experiments were completed, but final system validation failed (1/5 V7, 0/3 integrated). It is appropriate to publish the evidence and limitations, not to label V7 or integrated end-to-end manipulation as reliable. The source SHA-256 manifest and dirty-worktree status in the final evidence directory identify the actual executed code; the validation was not run on a pre-existing clean release tag. The final publication commit must include that source and evidence. GitHub CI and release publication remain separate checks.
