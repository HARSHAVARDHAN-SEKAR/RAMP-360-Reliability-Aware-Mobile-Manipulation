# Archive v2 — pick-only Gazebo missions (weeks 4–5)

The Gazebo missions before the reliability supervisor existed: simulated perception
(ground truth + noise), pick only, `pick_mission_node` (since replaced by
`ramp_supervisor`), plain-coloured worlds. 3 scenarios × 3 methods × 3 seeds, plus method C
with the original zero-mean arrival model.

They are kept because they are the evidence for the arrival-error finding (every mission
stopped short along its approach) and for "C with the measured model beat C with the
zero-mean model". The current results — pick and place, real detector, 30 missions per
method, fault experiment — are in `../summary.md`.
