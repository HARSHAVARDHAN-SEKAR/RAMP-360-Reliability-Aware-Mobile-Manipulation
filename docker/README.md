# Docker workflow

Manual, step by step - nothing is built or launched behind your back.

```bash
# on the host, in the repository root
docker build -f docker/Dockerfile -t ramp360:jazzy .
xhost +local:docker
docker compose -f docker/docker-compose.yml up -d ramp        # or ramp-nvidia
docker exec -it ramp360_dev bash

# inside the container
cd /root/ramp_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 pkg list | grep ramp            # 13 packages
colcon test --packages-select ramp_core ramp_perception && colcon test-result --verbose

# smoke test of the GUI before anything heavy
gz sim -v 2 shapes.sdf               # Gazebo window should open
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_clutter method:=robust

# headless, scripted (what produced results/gazebo/)
ros2 launch ramp_bringup full_task.launch.py scenario:=demo_open gui:=false rviz:=false
scripts/run_gazebo_trials.sh                 # see docs/experiments.md for the G1 / G2 settings
```

## Problems you are likely to hit

| symptom | cause | fix |
|---|---|---|
| `could not connect to display` | X server refuses the container | `xhost +local:docker` on the host; check `echo $DISPLAY` inside |
| Gazebo opens but is very slow / black | software rendering | use the `ramp-nvidia` service, or `gui:=false` (headless still renders the LiDAR) |
| `nvidia-container-cli: initialization error` | toolkit not installed | install `nvidia-container-toolkit`, restart docker |
| controllers stay `unconfigured` | Gazebo could not load `gz_ros2_control` | check `ldd /opt/ros/jazzy/lib/libgz_hardware_plugins.so` for missing libraries |
| RViz shows no robot | wrong `ROS_DOMAIN_ID` between host and container | use the same value, or run RViz inside the container |
| `colcon build` fails on rosdep keys | stale rosdep cache | `rosdep update` then re-run `rosdep install` |
| the wrist camera never delivers a cloud | GPU-less rendering is slow, or nothing subscribes (the bridge is lazy) | `ros2 topic hz /wrist_camera/points` while a detection runs; on a slow machine raise `timeout_s` in the supervisor's `lookAndDetect` |
| textures missing (plain white furniture) | `GZ_SIM_RESOURCE_PATH` lacks `ramp_gazebo/models` | launch through `ramp_gazebo/sim.launch.py` (it sets the path), or `export GZ_SIM_RESOURCE_PATH=$(ros2 pkg prefix ramp_gazebo)/share/ramp_gazebo/models:$GZ_SIM_RESOURCE_PATH` |
| mission/study: "ground truth ... does not match the spawn pose" | a `gz sim` server outlived an earlier launch and is still publishing on your ROS domain | `pkill -f "gz sim"`; each launch already uses its own Gazebo partition, and `scripts/run_gazebo_trials.sh` cleans up between trials |

## Reproducibility

`osrf/ros:jazzy-desktop-full` moves with every sync. To freeze the environment:

1. record the digest you built with: `docker images --digests | grep osrf/ros`, then use
   `FROM osrf/ros@sha256:<digest>`;
2. optionally replace the ROS apt source with a dated snapshot
   (`http://snapshots.ros.org/jazzy/<YYYY-MM-DD>/ubuntu`) so `apt-get install` resolves to
   the same package versions every time.
