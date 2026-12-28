#!/usr/bin/env bash
# Run only in the dedicated RAMP Docker container, with all other missions stopped.
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT="${OUT_ROOT:-$(pwd)/results/v2_research/view_guarded_confirm}"
SEED_SET="${SEED_SET:-16 17 18 19 20}"
SCENARIO_SET="${SCENARIO_SET:-demo_open demo_clutter}"
# Separate result directories prevent the previous 20 trials being overwritten.
for mode in fixed active guarded; do
  case "$mode" in
    fixed) active=false; guard=false;;
    active) active=true; guard=false;;
    guarded) active=true; guard=true;;
  esac
  target="$ROOT/$mode"
  mkdir -p "$target/logs"
  SCENARIOS="$SCENARIO_SET" METHODS=robust RECOVERY=recover FAULTS=stale_prior SEEDS="$SEED_SET" \
    OUT="$target/mission.csv" ARRIVALS="$target/arrivals.csv" LOGDIR="$target/logs" \
    EXTRA_ARGS="active_view:=$active view_retry_guard:=$guard safety:=true pedestrian:=false base_dynamic_guard:=false" \
    bash scripts/run_gazebo_trials.sh
 done
# Shell word splitting is intended for scenario and seed lists.
python3 scripts/v2_guarded_view_report.py --root "$ROOT" --seeds $SEED_SET --scenarios $SCENARIO_SET
