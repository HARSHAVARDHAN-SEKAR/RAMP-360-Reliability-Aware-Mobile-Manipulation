#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
cd /root/ramp_ws

export ROS_DOMAIN_ID=87

LAB=experiments/v2/grasp_physics
STAMP=$(date +%Y%m%d_%H%M%S)
ROOT="$PWD/results/v2_research/grasp_physics/stress_$STAMP"

mkdir -p "$ROOT"

GZ_PID=""
BRIDGE_PID=""

cleanup() {
    for pid in "$BRIDGE_PID" "$GZ_PID"; do
        if [ -n "$pid" ]; then
            kill -TERM -- "-$pid" 2>/dev/null || true
        fi
    done

    sleep 2

    for pid in "$BRIDGE_PID" "$GZ_PID"; do
        if [ -n "$pid" ]; then
            kill -KILL -- "-$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        fi
    done

    GZ_PID=""
    BRIDGE_PID=""
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

run_test() {
    local name="$1"
    local mass="$2"
    local mu="$3"
    local offset="$4"
    local force="$5"

    export GZ_PARTITION="grasp_${STAMP}_${name}"

    local RUN="$ROOT/$name"

    echo "======================================"
    echo "Experiment: $name"
    echo "Mass: $mass kg"
    echo "Friction: $mu"
    echo "Offset: $offset m"
    echo "======================================"

    python3 "$LAB/make_world.py" \
        --out "$RUN" \
        --mass "$mass" \
        --mu "$mu" \
        --offset-y "$offset" \
        --force "$force"

    gz sdf -k "$RUN/world.sdf"

    setsid gz sim -s -r -v 3 "$RUN/world.sdf" \
        > "$RUN/gazebo.log" 2>&1 &

    GZ_PID=$!
    sleep 5

    setsid ros2 run ros_gz_bridge parameter_bridge \
        --ros-args \
        -p config_file:="$PWD/$LAB/bridge.yaml" \
        > "$RUN/bridge.log" 2>&1 &

    BRIDGE_PID=$!
    sleep 3

    local status=0

    timeout 300s python3 "$LAB/run_trial.py" \
        --run "$RUN" \
        > "$RUN/controller.log" 2>&1 || status=$?

    echo "$status" > "$RUN/exit_code.txt"

    if [ -f "$RUN/report.json" ]; then
        cat "$RUN/report.json"
    else
        echo "No report generated. Check controller.log."
    fi

    cleanup
}

run_test nominal_repeat 0.2 1.0 0.0 25
run_test heavy_payload 0.6 1.0 0.0 25
run_test low_friction 0.2 0.03 0.0 25
run_test misalignment 0.2 1.0 0.018 25

echo "All experiments attempted."
echo "Results: $ROOT"
