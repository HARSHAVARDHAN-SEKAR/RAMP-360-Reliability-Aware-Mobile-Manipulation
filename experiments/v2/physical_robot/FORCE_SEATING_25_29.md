# Stationary force-aware seating — experimental protocol v4

## Motivation: run 20

The 70 mm nominal insertion trial passed lift and horizontal transport but
failed the stationary support-settle gate after lowering. The payload's lift
hold rose at least 111.71 mm; its tilt reached 27.32 degrees and persisted.
The nominal box weighs 1.96 N (0.2 kg, 9.8 m/s²); the resting-box median
reported upward reaction was 1.95999998 N (125 samples).
The original 100 ms contact confirmation first observed support at 139.086 s
and requested cancellation at 139.186 s. Reported vertical reaction peaked
around 7.032 N during lowering, fell to zero just after the cancellation, and
then the target/counter contact disappeared. The arm was stationary at the
144.210 s gate timeout. There was no release, no Gazebo attachment, and no
successful stationary transfer. The compression during downward travel is
not evidence that the support carried the box after travel stopped.

This result motivates a separate bounded load-transfer phase. It does not
prove that grip relaxation will succeed: the box can remain tilted, fail to
settle, slip, or lose contact.

## Single experimental change

Inherit the deep engagement cohort (70 mm insertion, fresh measured planning
to the run 07 pregrasp joint reference, yaw index 1, horizontal time scale 8,
lower time scale 16, low-bandwidth 40 N/m and 3 Ns/m center correction,
3 N nominal closing effort, 3.5 N total per-finger command cap). Keep the
same geometry, friction, mass, transport trajectory and scoring limits.

* Before moving the arm, require at least 20 distinct fresh source-stamped
  resting support observations and the nominal supported-weight consistency
  check; no object ground truth enters force control.
* Stop the existing validated lowering trajectory on a fresh upward target
  support reaction of at least 0.20 W (0.392 N nominal). Unlike the earlier
  protocol, do not deliberately continue lowering for a 100 ms contact dwell.
  If contact exists but fresh wrench feedback is unavailable for 40 ms
  simulated time, request cancellation rather than continue pressing.
  Require the canceled terminal action result (or a successful original
  trajectory endpoint) and a positive-load observation.
* Wait for the arm to be stationary. No new downward or other arm goal is
  sent. Capture the stationary joint reference and maintain the original
  bilateral-contact, 1 mm loaded finger displacement and feedback guards.
* With fingers still commanded closed, ramp mean closing effort down from
  3 N at 0.75 N/s, never below 0.8 N. Keep bounded differential centering.
  Temporarily absent support is allowed only during this seating phase;
  the intention is to let gravity transfer the load. This is experimental
  compliant seating, not a demonstration of slip-free manipulation.
* Freeze unloading once the fresh reported reaction enters 0.8–1.3 W
  (1.568–2.548 N nominal), and require distinct source-stamped observations
  over at least 0.20 s, with no gap over 0.04 s. Abort for stationary support
  above 2.5 W, drift, loss of bilateral contact, displacement, or no verified
  support within 4.5 simulated seconds (45 s wall cap). Do not use joint effort
  as a proxy for measured normal force.
* Release only after verified support load and final state validation. Require
  fresh support and recent positive measured simulated reaction of at least
  0.6 W during opening and placement hold. Retain all original offline
  object-ground-truth lift/placement scoring.

The ROS/Gazebo support stream alone is not a calibrated physical force
sensor. The source and receipt freshness gates are intentionally conservative.
The box can still settle incorrectly or be dropped on an aborted simulated
experiment. This is simulation-only commissioning; do not use on hardware.
Existing cleanup still requests zero effort and shuts down the trial.

## Execution

Apply this patch **after** the deep-grasp diagnostics patch. From the sourced
ROS Jazzy container at /root/ramp_ws:

```bash
python3 -m unittest discover -s research/v2
python3 experiments/v2/physical_robot/repeat_stationary_transfer.py \
  --execute-simulation --first 25 --last 25
```

The runner uses ROS domain 118 and a unique Gazebo partition, requires the
existing reference run 07 and successful run 09, creates fresh directories
and stops its own processes. Do not retry with the same run number. Keep
10–14, 15–19 and 20–24 separate from 25–29; do not run the remaining force
cohort until run 25 has been reviewed.

Useful evidence: approach_report.json (including force_stop_observation,
support_load_seating and payload_tilt_evaluation), approach_trace.csv
(including source wrench stamp, seating mean and body reaction), and the
repeatability_25_25 summary. Treat a simulation pass as a single nominal
trial, not a reliability or physical hardware claim.
