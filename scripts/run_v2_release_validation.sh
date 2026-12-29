#!/usr/bin/env bash
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
# Run only INSIDE the sourced RAMP-360 Jazzy simulation container.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ "${1:-}" != "--execute-simulation" ]]; then
  echo "Usage (simulation only): bash scripts/run_v2_release_validation.sh --execute-simulation" >&2
  exit 2
fi
: "${ROS_DISTRO:?Source /opt/ros/jazzy/setup.bash and install/setup.bash first}"
[[ "$ROS_DISTRO" == jazzy ]] || { echo "Expected Jazzy" >&2; exit 2; }
ROOT=results/v2_research/physical_robot
OUT=results/v2_research/final_release
mkdir -p "$OUT"
# Never delete prior evidence; refuse accidentally reusing a campaign.
for path in "$ROOT"/repeatability_40_44 "$ROOT"/pick_transfer_{40,41,42,43,44} "$ROOT"/integrated_mission_{01,02,03} "$ROOT"/integrated_summary_01_03.json "$OUT"/campaign.log; do
  [[ ! -e "$path" ]] || { echo "Existing campaign evidence: $path" >&2; exit 2; }
done
exec > >(tee -a "$OUT/campaign.log") 2>&1
echo "V2 release campaign: offline tests, 5 stationary trials, 3 integrated nominal missions"
python3 -m unittest discover -s research/v2 -v
if git -c safe.directory="$PWD" rev-parse HEAD > "$OUT/source_commit.txt" 2>/dev/null; then
  git -c safe.directory="$PWD" diff --stat > "$OUT/source_diff_stat.txt"
  git -c safe.directory="$PWD" status --short > "$OUT/source_status.txt"
else
  echo "Git metadata unavailable inside container; source hashes below" > "$OUT/source_commit.txt"
fi
find experiments/v2/physical_robot research/v2 -type f -name '*.py' -print0 | sort -z | xargs -0 sha256sum > "$OUT/source_sha256.txt"
set +e
python3 experiments/v2/physical_robot/repeat_stationary_transfer.py --execute-simulation --first 40 --last 44
rc_stationary=$?
set -e
# Continue after valid observed failures, but NOT after interruptions/cleanup failures.
python3 - "$ROOT/repeatability_40_44/summary.json" <<'PY'
import json,sys
d=json.load(open(sys.argv[1]))
if d['attempted_trials']!=5 or not d['all_cleanup_ok'] or d['counts'].get('interrupted',0):
    raise SystemExit('Incomplete stationary campaign or cleanup failure; refuse further simulation')
PY
set +e
python3 experiments/v2/physical_robot/run_integrated_mission.py --execute-simulation --gui
rc_integrated=$?
set -e
python3 scripts/v2_release_report.py
printf 'Stationary runner status: %s\nIntegrated runner status: %s\n' "$rc_stationary" "$rc_integrated"
echo "Read $OUT/README.md. Non-pass trials remain in the release evidence."
if [[ "$rc_stationary" != 0 || "$rc_integrated" != 0 ]]; then
  echo "Campaign has non-pass results. Release only with accurate documented limitations."
  exit 2
fi
