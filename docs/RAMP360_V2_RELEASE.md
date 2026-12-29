# Final publication checklist — V2.0 research release

The 29 December 2026 campaign has been executed. All 200 offline tests passed. V7 completed 1/5 stationary transfers (5/5 lifts); integrated missions completed 0/3. All eight runners reported successful process cleanup. This is a freeze of the observed simulation research, not a successful integrated validation. **No further experiment is required to publish this research release; further testing would be required to claim reliable end-to-end integration.**

## 1. Commit the tested source and all observed evidence

From the Ubuntu host, with the simulator stopped:

```bash
cd ~/my_personal_projects/RAMP-360
git branch --show-current
git status --short
```

The intended branch is `research/v2-adaptive-risk`. Do not replace the tested source with older GitHub files. The archive identifies the base commit and dirty-worktree source hashes in `results/v2_research/final_release/source_commit.txt`, `source_status.txt` and `source_sha256.txt`. The user may verify the Python sources in place with `sha256sum -c results/v2_research/final_release/source_sha256.txt`.

If Docker-created evidence is unwritable, fix ownership only on the two result directories:

```bash
sudo chown -R "$(id -u):$(id -g)" \
  results/v2_research/physical_robot results/v2_research/final_release
```

Stage the V2 source, earlier and final simulation logs, validation scripts, docs and CI definitions. Review the staged diff, preserve failures and avoid adding unrelated files or generated caches:

```bash
git add README.md README_V2.md \
  docs/RAMP360_V2_VALIDATION.md docs/RAMP360_V2_RELEASE.md docs/RAMP360_V2_RELEASE_NOTES.md \
  .github/workflows/ci.yml experiments/v2/physical_robot research/v2 \
  scripts/run_v2_release_validation.sh scripts/v2_release_report.py \
  results/v2_research/physical_robot results/v2_research/final_release
git diff --cached --stat
git status --short
git commit -m "Release RAMP-360 V2 research: record final manipulation and integrated mission evidence"
git push origin research/v2-adaptive-risk
```

Include recorded videos only if intended and available; do not mislabel aborted demonstrations. Check the entire staged file list for unintended or oversized files before committing.

## 2. Verify GitHub CI and publish

- Wait for CI on the pushed evidence-bearing commit. The user-local campaign has 200 passing offline tests; GitHub Actions has not yet been verified.
- Review/merge the research branch into main if desired; tag the actual reviewed commit with the final evidence, not stale main.
- Verify that `README_V2.md`, the final campaign plots, raw trial reports and release notes are visible.
- Tag and push the actual release commit:

```bash
git tag -a v2.0.0 -m "RAMP-360 V2.0 - simulation research release"
git push origin v2.0.0
```

Use GitHub Releases → Draft a new release, select tag `v2.0.0`, title **RAMP-360 V2.0 — Reliability-Aware Mobile Manipulation**, and copy [release notes](RAMP360_V2_RELEASE_NOTES.md). If GitHub CLI is installed and authenticated, alternatively use:

```bash
gh release create v2.0.0 --verify-tag \
  --title "RAMP-360 V2.0 - Reliability-Aware Mobile Manipulation" \
  --notes-file docs/RAMP360_V2_RELEASE_NOTES.md
```

The final-evidence archive may optionally be attached to the GitHub release. The evidence is about 50 MiB compressed; the largest extracted file is under 7 MB. Do not commit the archive in addition to the raw data unless desired.

## 3. Reproduction and limitations

The archive already contains the final eight runs. Do **not** rerun with the same IDs or delete failed evidence. For an independent research campaign in a fresh evidence workspace, the original entry point is:

```bash
docker exec -it ramp360_dev bash
cd /root/ramp_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
bash scripts/run_v2_release_validation.sh --execute-simulation
```

The command exits nonzero when a trial fails. The frozen campaign intentionally preserves that outcome. Improvements for a later version: explicitly wait for all required Nav2 lifecycle nodes to enter ACTIVE before sending a goal and redesign/revalidate the final support transfer. Do not claim that these issues were fixed in V2.0. Full autonomous contact-based pick-and-place and hardware validation remain open research. No new runtime source is changed by this publication documentation.
