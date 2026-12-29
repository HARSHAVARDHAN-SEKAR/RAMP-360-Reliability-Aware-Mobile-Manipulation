# Stationary transfer: original batch 10–14 and proposed correction

Evidence: original `results/v2_research/physical_robot/repeatability_10_14/summary.json` and individual `pick_transfer_10`–`14` reports/traces. All five trials ran; two passed (40% observed nominal success), three failed and all launched process groups cleaned up. Four reached lowering after lifting. No original outcome is replaced.

| Trial | Outcome | Minimum payload rise (mm) | Max horizontal placement error (mm) | Tilt at first sampled touchdown (deg) |
|---|---|---:|---:|---:|
| 10 | pass | 114.43 | 19.76 | 17.34 |
| 11 | pass | 118.94 | 5.43 | 4.34 |
| 12 | lower settle timeout | 116.12 | — | 1.51 |
| 13 | opening timestamp fault | — | — | — |
| 14 | lower settle timeout | 114.65 | — | 12.10 |

For runs 12 and 14, the original trajectory cancellation was accepted and
the action returned canceled (status 5). Neither report reached
`touchdown_verified`. At the final recorded lowering sample, the age of the
last support-hit receipt was 4.978 s and 4.984 s in simulation, respectively.
The fingers retained bilateral contact, and maximum sampled loaded displacement
was 0.096 mm and 0.106 mm, respectively (guard: 1 mm).
The support collision pair was the expected target/counter pair. This is
consistent with initial grazing contact followed by loss of support contact;
the available telemetry does not establish contact load or physical force.

Run 13 recorded clock 4.650 s, joint stamp 4.530 s, base stamp 4.520 s,
and joint age 0.120 s, exceeding the existing 0.100 s tolerance. No
approach trace was written, indicating no logged opening effort command.

## Intervention (new cohort 15–19)

1. `--confirmed-touchdown`: confirm new expected support-hit observations
   spanning 0.10 simulation seconds with no gap greater than 0.04 s and
   at least three observed messages. A single burst cannot confirm merely
   by aging. Continue only the original slow, validated lower trajectory
   until confirmation or its original endpoint. No added downward motion
   or modified collision allowance. If the endpoint is reached, wait
   stationary for the existing settle gate; never release without verified
   fresh support and stationary arm.
2. `--stable-startup`: before effort commands, require aligned advancing
   feedback for at least 0.5 simulation seconds and 0.5 wall seconds.
   Only before the *first* opening command, allow up to 0.6 wall seconds,
   0.35 simulation seconds and 512 callbacks for recovery from a stamp
   skew. Restart the uncommanded ramp at the recovered sample. The original
   stamp tolerances and commanded-motion recovery bounds remain unchanged.

The old 10–14 protocol remains selectable. The corrected cohort automatically
opts into both changes; its configuration and report provenance are checked.
Loaded displacement, bilateral contact, effort limits, center gains,
planning scene, motion speeds, post-touchdown settle and placement evaluation
thresholds remain unchanged. The support detection uses contact-receipt
timing, not calibrated force. This is simulation-only. Offline tests verify
the gates but do not establish that the revised controller will pass in Gazebo.
The two simultaneous interventions address different failure stages;
the cohort is not a controlled ablation of their independent effects.

Run from the sourced workspace:

```bash
python3 -m unittest discover -s research/v2 -v
python3 experiments/v2/physical_robot/repeat_stationary_transfer.py \
    --execute-simulation --first 15 --last 19
```

Preserve both cohorts, including failures. Do not mix their counts when
reporting protocol-specific success fractions.
