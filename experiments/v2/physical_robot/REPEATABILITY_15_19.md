# Stationary transfer: confirmed-touchdown cohort and grasp engagement hypothesis

Source: original `repeatability_15_19/summary.json` and individual
`pick_transfer_15`–`19` approach reports and traces. The observed complete
mission success was 1/5 (20%), versus 2/5 (40%) for the first-contact cohort
10–14. All five passed initial synchronization and lift. These small batches
do not establish a general reliability difference.

| Trial | Outcome | Peak tilt during lift (deg) | End lift-hold tilt (deg) | Final lower height above initial resting center (mm) |
|---|---|---:|---:|---:|
| 15 | lower settle timeout | 45.82 | 19.04 | 7.09 |
| 16 | support lost at release | 28.80 | 9.44 | 4.25 |
| 17 | pass | 12.86 | 6.58 | 3.39 |
| 18 | lower settle timeout | 20.46 | 0.83 | 0.59 |
| 19 | lower settle timeout | 36.56 | 3.38 | 1.48 |

Tilt and height values are computed offline from fresh Gazebo object
ground-truth samples; a height relative to the resting object center
does not by itself prove a gap for a rotated box. All five first contacts
were confirmed for the requested 100 ms before cancellation.
Runs 15, 18 and 19 reached stationary arm state but lost fresh support
for approximately 5 seconds at the settle timeout. In run 16, the last
release sample used a support receipt already 99 ms old; opening aborted
on the next freshness violation. No measured contact load was recorded.
Run 18's near-level final attitude shows tilt is not the only failure factor.

## Controlled intervention: nominal deeper grasp

The known box is 60 × 60 × 100 mm. The prismatic fingers have 25 mm
width along their face and 90 mm axial length. With the nominal top-down
TCP at 30 mm below the payload top, only the upper 30 mm of each face
is nominally engaged. Increasing insertion to 70 mm extends the overlap
past the object center, leaving 30 mm nominal tip clearance to the support.
This is a geometry hypothesis to reduce unintended pitch/roll during
lift; it is not proof of improved placement.

The new profile retains the original pregrasp pose, base, object,
yaw, center gains, 3 N nominal effort, all safety checks, motion time
scales, confirmed touchdown and startup synchronization. The only
motion-design change is the lower grasp target; the descent, lift,
transport and lower trajectories are freshly planned. Reference reuse
is limited to the exact deterministic geometry change with the same
pregrasp and unchanged robot/scenario. The original executable trajectory
is not reused.

Diagnostic-only support wrench capture records the summed reported
target-body force vector from the exact counter/target pair. Missing
or malformed wrenches are unavailable, not zero. The initial stationary
box provides a convention/scale consistency check against its nominal
weight (0.2 kg × 9.8 m/s² = 1.96 N; gravity default as SDF omits it).
These values do not control the arm or gripper. Neither force values nor
object GT are used to weaken release gates. Future load-aware seating
requires examination of actual wrench data.

Commission a single fresh trial first:
```bash
python3 -m unittest discover -s research/v2 -v
python3 experiments/v2/physical_robot/repeat_stationary_transfer.py \
    --execute-simulation --first 20 --last 20
```
Only after inspecting the physical response and wrench diagnostic, extend
to unused 21–24 with the same protocol. The new cohort is 20–24, separate
from both earlier cohorts. Preserve unsuccessful trials. This is a
simulation-only experiment and does not guarantee hardware performance.
