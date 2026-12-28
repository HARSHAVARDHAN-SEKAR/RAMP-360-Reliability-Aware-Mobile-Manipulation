#!/usr/bin/env bash
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
#
# Run headless Gazebo pick-and-place missions: every scenario x method x recovery mode x
# fault x seed, one launch each.  Each mission appends one row to $OUT and one row per Nav2
# arrival to $ARRIVALS.  Run inside the container with the workspace sourced.
#
#   # G1: base-placement methods, no runtime checks (30 missions per method)
#   SEEDS="$(seq 1 10)" RECOVERY=none scripts/run_gazebo_trials.sh
#
#   # G2: the supervisor under injected faults (method C)
#   METHODS=robust RECOVERY="none refuse recover" FAULTS="stale_prior kidnap intruder" \
#     SCENARIOS=demo_open SEEDS="$(seq 1 8)" OUT=~/ramp_results/faults.csv scripts/run_gazebo_trials.sh
#
#   python3 scripts/analyze_gazebo_trials.py --methods ~/ramp_results/gazebo_trials.csv \
#     --faults ~/ramp_results/faults.csv --arrivals ~/ramp_results/arrivals.csv
#
# Already finished combinations (same scenario, method, recovery, fault, seed in $OUT) are
# skipped, so an interrupted batch can simply be started again.
set -u

SCENARIOS=${SCENARIOS:-"demo_open demo_clutter demo_overhead"}
METHODS=${METHODS:-"sequential reachability robust"}
RECOVERY=${RECOVERY:-"none"}
FAULTS=${FAULTS:-"none"}
SEEDS=${SEEDS:-"1 2 3"}
OUT=${OUT:-$HOME/ramp_results/gazebo_trials.csv}
ARRIVALS=${ARRIVALS:-$(dirname "$OUT")/arrivals.csv}
LOGDIR=${LOGDIR:-$HOME/ramp_results/logs}
TIMEOUT=${TIMEOUT:-1500}
EXTRA_ARGS=${EXTRA_ARGS:-}
mkdir -p "$(dirname "$OUT")" "$LOGDIR"

# Everything a trial may leave behind if the launch does not shut down cleanly.
LEFTOVERS="gz sim|parameter_bridge|move_group|robot_state_publisher|base_placement_node|mission_supervisor|safety_monitor|box_detector|ekf_node|localization_health|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|amcl|map_server|spawner"

cleanup() {
  pkill -INT -f "$LEFTOVERS" 2>/dev/null
  for _ in $(seq 1 20); do
    pgrep -f "$LEFTOVERS" > /dev/null || return 0
    sleep 1
  done
  pkill -9 -f "$LEFTOVERS" 2>/dev/null
  sleep 2
}

done_already() {   # scenario method recovery fault seed
  [ -f "$OUT" ] || return 1
  python3 - "$OUT" "$@" <<'PY'
import csv, sys
path, sc, m, r, f, s = sys.argv[1:]
for row in csv.DictReader(open(path)):
    if (row["scenario"], row["method"], row["recovery"], row["fault"], row["seed"]) == (sc, m, r, f, s):
        sys.exit(0)
sys.exit(1)
PY
}

n=0
for sc in $SCENARIOS; do
  for m in $METHODS; do
    for r in $RECOVERY; do
      for f in $FAULTS; do
        for s in $SEEDS; do
          n=$((n + 1))
          if done_already "$sc" "$m" "$r" "$f" "$s"; then
            continue
          fi
          log="$LOGDIR/${sc}_${m}_${r}_${f}_${s}.log"
          echo "[$(date +%H:%M:%S)] trial $n: $sc method=$m recovery=$r fault=$f seed=$s"
          cleanup
          # Isolate every trial: its own ROS domain and Gazebo transport partition, so a slow
          # shutdown of the previous trial can never talk to this one.
          export ROS_DOMAIN_ID=$(( (n % 90) + 10 ))
          export GZ_PARTITION="ramp_trial_${n}_$$"
          timeout "$TIMEOUT" ros2 launch ramp_bringup full_task.launch.py \
            scenario:="$sc" method:="$m" recovery:="$r" fault:="$f" seed:="$s" \
            gui:=false rviz:=false results_csv:="$OUT" arrivals_csv:="$ARRIVALS" $EXTRA_ARGS > "$log" 2>&1
          grep -h "MISSION RESULT" "$log" | tail -1 | sed 's/.*MISSION RESULT/    result/'
          cleanup
        done
      done
    done
  done
done
echo "done: $n combinations -> $OUT"
