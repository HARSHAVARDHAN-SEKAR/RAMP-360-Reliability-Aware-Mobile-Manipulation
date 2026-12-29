# RAMP-360 V2 — Stationary physical-contact transfer, experiment 09

**Outcome:** `stationary_physical_transfer_pass` (simulation only).  
**Source:** `results/v2_research/physical_robot/pick_transfer_09` in the
`research/v2-adaptive-risk` branch, user-reported pushed commit `a40c869`.
Analysis generated from the supplied successful archive; the lowering comparison
uses the supplied experiment-07 debug archive.

## Configuration and outcome

- ROS 2 Jazzy, Gazebo and MoveIt; stationary deployed base.
- Dynamic 200 g box; physical simulated contacts, no Gazebo attachment.
- Nominal lift: 120 mm; planned horizontal transfer: 100 mm.
- Reference-joint pregrasp (yaw index 1) from experiment 07; fresh planning and checks.
- Proportional/integral opening with nominal gravity feedforward.
- Loaded differential centring: low-bandwidth profile, Kp = 40 N/m, Kd = 3 N s/m,
  nominal closing command 3 N per finger and differential cap 0.5 N.
- Transport time scale 8, lowering time scale 16; direct box–counter contact
  terminates the lowering action. Opening and loaded guards retained.
- All reported stages passed. Lowering intentionally completed in
  `contact_terminated` mode (action cancelled after support contact, not a fault).
- The user-provided terminal log reports 137/137 project unit tests passed.

## Measured results

| Quantity | Result |
|---|---:|
| Logged controller samples | 7,543 |
| Object pose freshness flag true | 100% |
| Lift hold rise | 118.010–118.069 mm |
| Lift hold vertical range | 0.059 mm |
| Horizontal transfer segment displacement (XY endpoint-to-endpoint) | 99.976 mm |
| Difference from 100 mm planned displacement magnitude | −0.024 mm |
| Initial-to-final XY displacement | 104.810 mm |
| Release-start to final-hold XY shift | 4.302 mm |
| Final maximum XY target error | 5.784 mm |
| Final maximum height error | 0.041 mm |
| Final maximum payload tilt | 0.000098° |
| Final hold position range (logged GT) | 0 mm |
| Maximum individual finger displacement, recorded loaded phases | 0.076 mm |
| Individual finger guard | 1.000 mm |
| Peak jaw centre deviation during transport / lowering | 0.027 / 0.011 mm |
| Max absolute differential correction command during transport / lowering | 0.00363 / 0.00089 N |
| Recorded loaded samples with bilateral contact | 100% |
| Support detection to verified touchdown (simulation time) | 0.101 s |
| Final placement hold | 122 samples, 2.473 s recorded span |
| Support contact fraction over final placement hold | 100% |
| Finger contacts in final placement hold | None |
| Maximum logged joint / base stamp ages | 31 / 40 ms |
| Reported timestamp mismatch events | 0 |

The 99.976 mm figure is the *magnitude of movement between first and last
recorded horizontal-transport samples*, not the final placement accuracy or
the commanded arm endpoint accuracy. The box moved another 4.302 mm in XY
between release start and the final supported hold as it settled upright.
The target was reached within the configured maximum 20 mm XY and 10 mm Z
placement error criteria. The logged final position was constant at the
telemetry resolution over the hold; this does not establish zero physical
motion below that resolution.

The reference for individual finger deviations is the report's
`loaded_reference_m`. Jaw centre change is (right displacement − left
displacement)/2. These are joint coordinates, not measured object slip.
The loaded phase definition is lift_plan, lift, lift_hold, transport, lower;
opening and release intentionally move the fingers. Gripper effort is a
command, not a measured force. Recorded samples do not imply independent
object sensor samples.

## Figures

- `transfer09_payload_motion.png`: height, X/Y offsets, inclination, and
  bilateral/support contact gates across the loaded and placement phases.
- `transfer09_gripper_stability.png`: finger displacements, jaw centre change,
  and differential effort command during loaded motion.
- `transfer09_placement_detail.png`: equal-scale XY close-up of target,
  transport endpoint, touchdown and object settling during release.
- `transfer07_vs_09_lowering.png`: lowering traces for the earlier aborted
  trial and the successful contact-terminated trial. The actual violating
  sample from run 07 was not logged in the regular CSV; the cross shows the
  exact guard-fault snapshot from the report.

Experiment 07 aborted at 1.091 mm individual finger displacement (exact
fault sample). Experiment 09 reached support and released, with a recorded
loaded maximum of 0.076 mm. Run 07 and run 09 differ in lowering scale,
feedback configuration, initial tilt, and thus contact geometry. This is a
development-history comparison, **not** a controlled ablation or statistical
proof that a single change caused the improvement.

## Reproduce the analysis

From the repository root, with the supplied raw results present and Python
packages pandas, numpy and matplotlib installed:

```bash
ROOT=results/v2_research/physical_robot
OUT="$ROOT/pick_transfer_09/analysis"

python3 "$OUT/analyze_transfer.py" \
  --run "$ROOT/pick_transfer_09" \
  --comparison-run "$ROOT/pick_transfer_07" \
  --out "$OUT"

python3 experiments/v2/physical_robot/center_response.py \
  --run "$ROOT/pick_transfer_09" > "$OUT/center_response.json"
```

`transfer09_metrics.json` includes the numerical results, the phase statistics,
and SHA-256 digests of the three run-09 inputs. Original telemetry and reports
are unmodified. `center_response.json` is the output of the existing project
analysis module. The standalone plot script is scoped to this successful
stationary-transfer experiment; the optional comparison input must be an
archived run with valid lift evaluation and an observed lowering phase.

## Scope and next experiment

One nominal end-to-end stationary Gazebo trial passed. The project still
uses a MoveIt-only collision proxy and base ground truth as setup/drift
checks; the object pose is offline evaluation telemetry. No measured contact
force, physical hardware experiment, mobile-base payload transport, or
independent watchdog has been validated. Unit test success is separate from
simulation trial success.

Freeze this configuration for the next repeatability batch. Run at least five
fresh simulator trials (10–14), with separate directories/domains/partitions,
the same geometry and gains, the same previously validated pregrasp reference,
and the same outcome criteria. Record *all* passes/aborts, failure reasons,
actual displacement, placement error, loaded finger deviation, support fraction
and feedback age. Report the observed pass fraction as n/N, not a general
reliability estimate. Only progress to mobile-base transportation after the
repeatability data are reviewed.
