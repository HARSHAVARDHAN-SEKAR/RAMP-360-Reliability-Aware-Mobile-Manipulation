# RAMP-360 V2 — batch 1 (development, not validated ROS integration)

Base commit: `19897e2f4ef7f0f9059f4fce7c36f6d6b7b1af41` (V1).

## Executable components

- `risk_models.py`: EW residual mean and PSD covariance estimator, optional approximate independent measurement-noise correction; monotone regularised logistic calibration, Brier/ECE/log loss, linear-Gaussian information gain and feasible-view selection. Unit-tested independently of ROS.
- `scripts/v2_replay.py`: chronological one-step-ahead arrival residual replay; compares fixed V1 bias against a ground-truth **oracle** and an AMCL-based proxy. Neither proxy nor oracle is a deployment-ready independent residual. Produces a separate JSON and CSV. Calibration uses picked after recorded arrival, not mission completion; refuses fitting if either split lacks a class. It excludes refusals; this is a selected population, not a population-wide probability estimate.
- `02-deterministic-baseline.patch` (distributed separately in bundle): adds `clearance` / `D_clearance` to core, service factory and standalone benchmark. It evaluates nominal geometry and seven discrete biased execution poses, scores worst sampled clearance/manipulability against distance; no continuous safety guarantee. It predicts no probability. Existing methods unchanged. C++ compile/test required on ROS machine.
- `experiments/v2/heldout_kinematic.yaml`: proposed new-seed kinematic stress sweep. It must remain distinct from Gazebo/contact experiments. Freeze tuning and confirm generated scenario disjointness before using as final held-out evidence.

## Remaining integration gates

1. Independent reference for navigation arrival (e.g. observed known fiducial relative to camera plus calibrated camera-to-base transform). Timestamp and frame checks, covariance accounting, outlier gating and health validation, then feed accepted residuals into the planner's execution model. Persist adaptation across episodes only in designated sequential-learning experiments. Never use simulator ground truth to choose actions in a deployment claim.
2. Collect both positive and negative outcomes with predeclared safe exploration policy; log every plan, attempt and outcome separately, including refusals. Keep calibration fit separate from final test and use confidence intervals. Compare calibrated acceptance policy to uncalibrated policy; no threshold tuning on test set.
3. Connect information gain to feasible wrist-view candidates using existing `checkLookPose`, MoveIt motion feasibility, actual RGB-D visibility/measurement covariance and motion cost. Validate on occlusion experiments. The scoring implementation alone is not a camera controller.
4. Contact-based grasping: V1 swaps object for welded attachment. A physics implementation requires a new finger travel/preload design, friction/contact sensing, dynamic target object, measured retention during lift/transport, slip detection and release. Disable the V1 model swap and ground-truth-based grasp decision only in the physics mode; preserve MoveIt collision handling. Validate contact, slip, failed grasps and payload variation first in a fixed-base fixture, then full missions. No contact-mode code is claimed here.
5. Test deterministic baseline in core and Gazebo, freeze settings, then compare to V1 with identical physics, scenarios, seeds and supervisor mode. Add ablation feature flags only once runtime modules are integrated.
6. Generate held-out Gazebo layouts with regenerated maps and geometry; validate sensor latency/occlusion/noise injection separately. Kinematic stress sweep is an initial step, not the held-out Gazebo experiment.

## Verification

```bash
python3 -m unittest discover -s research/v2 -v
python3 scripts/v2_replay.py --input results/pc_validation/benchmark --out results/v2_research/replay
```

All metrics are computed from input data. No V2 Gazebo results are bundled or asserted.
