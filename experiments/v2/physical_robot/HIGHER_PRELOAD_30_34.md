# Nominal force-seating repeatability: runs 25–29; higher-preload intervention: 30–34

## Observed 3 N baseline (unchanged protocol v4)

All five independent nominal Gazebo trials lifted the 0.2 kg box. Four
completed the entire stationary contact-based transfer, one aborted during
seating, and all five cleaned up. No failed trial was retried.

| Run | Minimum lift rise (mm) | Peak lift tilt (deg) | Peak lower tilt (deg) | Seating duration (s) | Max placement XY error (mm) | Outcome |
|---|---:|---:|---:|---:|---:|---|
| 25 | 119.873 | 0.207 | 0.209 | 3.464 | 0.330 | pass |
| 26 | 108.303 | 20.575 | 89.050 | timeout | — | fail |
| 27 | 119.895 | 0.024 | 0.024 | 3.332 | 0.018 | pass |
| 28 | 119.782 | 0.687 | 0.687 | 3.382 | 1.149 | pass |
| 29 | 119.833 | 0.400 | 0.403 | 3.286 | 0.704 | pass |

Successful placements averaged 0.550 mm max XY error. All had 100%
support-contact fraction at the final hold; all completed fresh load
confirmation and the terminal lowering cancellation. The 4/5 pass fraction
is an observed small-sample nominal result, not a population reliability
estimate. No comparison across different cohorts isolates causal effects.

### Run 26 failure timeline (offline ground-truth evaluation)

At sim 117.305 s in lift, the box had already rotated to 15.326 degrees
and was about 30 mm above its baseline center height. At the lift hold its
tilt reached 20.575 degrees. It remained tilted throughout transport.
During lower, at 141.804 s, the recorded tilt reached 53.115 degrees, then
82.315 degrees at 142.805 s and ultimately peaked at 89.050 degrees.
The failed seating phase began at 157.727 s with the box already tilted
about 83.67 degrees. Reported support reaction never exceeded 1.079 N
during stationary seating, and ended at 0.699 N. The controller refused
release when the 4.5 s seating allowance expired.

Bilateral contact continued and max sampled loaded jaw displacement
was 0.440 mm (<1 mm guard). Contact identity plus gap stability cannot
detect all rotational slip. The recorded geometry suggests loss of
rotational grasp stability, but is insufficient to establish the exact
contact mechanics. Do not extend seating timeout or weaken release
verification to mask this failure. All four passed trials had peak tilt
under 0.7 degrees throughout lift/transport/lower.

## Proposed intervention (v5, opt-in, simulation only)

Test a fixed **4 N nominal per-finger closing command** with existing
differential correction limited to ±0.5 N (4.5 N command cap).
The manifest must permit that cap; this is not a measured grip force
or a validated hardware rating. Preserve all original 3 N runs, contact
geometry, mass, friction, planning reference, speed scales, guard limits,
placement evaluation and support-load bands.

* The same 0.75 N/s ramp now takes 5.333 s rather than 4.0 s.
  Require the full ramp and sustained bilateral contact before lift.
* Maintain 4 N mean until stationary force seating; there is no abrupt
  relaxation at first contact. The same 0.75 N/s seating ramp begins at
  4 N, ends no lower than 0.8 N, and freezes on fresh in-band support.
  Increase the 4.5 s simulation timeout by exactly (4−3)/0.75 s to
  5.833 s, preserving the original time allowance after reaching the
  minimum. All load, drift and release guards remain unchanged.
* For diagnosis only, log fresh exact-pair finger contact messages:
  target-body resultant force vectors, contact counts, per-point
  normal/tangential force magnitudes (when normals are valid), contact
  centroid and maximum point span. Missing or invalid observations are
  not zero. These telemetry channels do not drive control and are not
  independently calibrated tactile measurements. They cannot establish
  a full friction wrench cone. Adding logging can also affect runtime
  scheduling; test repeatability rather than assuming improvement.
* Keep original object-GT offline scoring. Do not use object ground
  truth to command the arm. Review tilt during lift separately from
  final placement, because a successful final placement alone does not
  prove rotation-free grasping.

In the simulation, increasing squeeze might improve frictional torque
capacity, but may also worsen contact transients, produce no benefit,
or cause existing guards to trip. There is still no direct slip monitor
or independent hardware watchdog. This intervention is for simulation
commissioning only, not for physical robot deployment.

## Execute one commissioning trial

After applying the force-seating v4 patch followed by this v5 patch, inside
the sourced ROS Jazzy Docker workspace:

```bash
python3 -m unittest discover -s research/v2
python3 experiments/v2/physical_robot/repeat_stationary_transfer.py \
  --execute-simulation --first 30 --last 30
```

Run 30 uses ROS domain 123 and Gazebo partition ramp_physical_transfer_30.
Retain all results regardless of outcome, including approach_trace.csv and
approach_report.json. Only proceed with 31–34 after reviewing run 30.
