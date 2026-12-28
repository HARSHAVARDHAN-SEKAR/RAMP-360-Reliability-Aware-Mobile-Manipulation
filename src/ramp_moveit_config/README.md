# ramp_moveit_config

MoveIt 2 configuration for the RAMP-360 mobile manipulator.

| file | content |
|---|---|
| `config/ramp.srdf.in` | groups (`arm` = chain ur_base_link -> tcp_link, `gripper`), named states, end effector |
| `config/ramp.srdf` | **generated**: skeleton + `<disable_collisions>` matrix |
| `config/kinematics.yaml` | KDL IK for `arm` |
| `config/ompl_planning.yaml` | RRTConnect default, Jazzy request/response adapters |
| `config/moveit_controllers.yaml` | `arm_controller`, `gripper_controller` (FollowJointTrajectory) |
| `tools/srdf_collision_matrix` | the generator (not built by colcon) |

The planning frame is `base_footprint` (URDF root, no virtual joint): the mission node
adds the counter / shelf / clutter as collision objects expressed in `base_footprint`
after the base has arrived, so they are static during the arm motion.

## Regenerating the collision matrix

The matrix was produced the same way the MoveIt Setup Assistant does it - adjacent links,
plus pairs that never collide over 20 000 random arm/gripper configurations, checked with
MoveIt's FCL collision detector on the real UR5e meshes. The tool also confirms that the
named states `stow`, `ready`, `open`, `closed` are self-collision free.

```bash
xacro $(ros2 pkg prefix ramp_description)/share/ramp_description/urdf/ramp.urdf.xacro > /tmp/ramp.urdf
cmake -S src/ramp_moveit_config/tools/srdf_collision_matrix -B /tmp/cm && cmake --build /tmp/cm
/tmp/cm/collision_matrix /tmp/ramp.urdf src/ramp_moveit_config/config/ramp.srdf.in 20000 > /tmp/block.xml
python3 scripts/merge_srdf.py   # writes config/ramp.srdf
```

## Standalone MoveIt demo (no Gazebo)

```bash
ros2 launch ramp_moveit_config move_group.launch.py sim:=false rviz:=true
```
