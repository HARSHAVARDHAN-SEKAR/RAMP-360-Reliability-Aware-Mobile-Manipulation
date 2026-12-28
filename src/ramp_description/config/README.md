Robot geometry that the planner must agree with lives in two places:

* `urdf/*.xacro` (this package) - what Gazebo, MoveIt and RViz see
* `ramp_core/config/ramp_core.yaml`, section `robot:` - what the base-placement planner assumes

`scripts/check_model_consistency.py` compares the two (arm mount, TCP offset, footprint)
and fails if they drift apart.  Run it after editing either file.
