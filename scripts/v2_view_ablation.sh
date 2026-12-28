#!/usr/bin/env bash
# Run inside the dedicated RAMP Docker container; stop other simulations first.
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT="$(pwd)/results/v2_research/view_ablation"
SEED_SET="${SEED_SET:-11 12 13 14 15}"
for view in false true; do
  case "$view" in false) label=fixed;; true) label=active;; esac
  target="$ROOT/$label"
  mkdir -p "$target/logs"
  SCENARIOS="demo_open demo_clutter" METHODS=robust RECOVERY=recover FAULTS=stale_prior SEEDS="$SEED_SET" \
    OUT="$target/mission.csv" ARRIVALS="$target/arrivals.csv" LOGDIR="$target/logs" \
    EXTRA_ARGS="active_view:=$view safety:=true pedestrian:=false base_dynamic_guard:=false" \
    bash scripts/run_gazebo_trials.sh
 done
python3 scripts/v2_view_ablation_report.py --root "$ROOT" --seeds $SEED_SET
