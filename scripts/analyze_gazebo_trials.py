#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Summarise the Gazebo pick-and-place missions (one CSV row per mission, written by
ramp_supervisor/mission_supervisor_node).

    python3 scripts/analyze_gazebo_trials.py --methods results/gazebo/gazebo_trials.csv \
        --faults results/gazebo/faults.csv --arrivals results/gazebo/arrivals.csv

Writes summary.md (and faults.png) next to the --methods CSV.  Every number is computed from
the CSVs; rates carry 95 % Wilson intervals.

Outcome classes
  success          box picked AND placed inside the place region (ground truth)
  safe refusal     the robot stopped before acting: planner refusal, failed runtime check
                   (localisation, partial view, box not found, unreliable from here) or a
                   protective stop it did not resume from
  failed attempt   the robot acted and failed: missed grasp, arm or descent blocked, Nav2
                   failure, box placed outside the region, or reported success when the box
                   was not where it should be (false_success)
"""
import argparse
import math
import pathlib

import numpy as np
import pandas as pd

INFRA = {"error"}
REFUSAL = {"refused", "place_refused", "localisation_degraded", "partial_view", "not_detected",
           "unreliable_here", "place_unreliable_here", "protective_stop", "safety_timeout",
           "look_unplannable"}
ORDER = ["sequential", "reachability", "robust"]
LABEL = {"sequential": "A sequential", "reachability": "B reachability", "robust": "C robust"}
MODES = ["none", "refuse", "recover"]
FAULTS = ["stale_prior", "kidnap", "intruder"]
FAULT_LABEL = {"none": "no fault", "stale_prior": "stale task request (box moved 25 cm)",
               "kidnap": "localisation kidnap (0.34 m, 0.15 rad)",
               "intruder": "person enters the protective zone"}

TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
CLASS_COLOR = {"success": "#00b894", "safe refusal": "#f2a600", "failed attempt": "#e0457b"}


def wilson(k, n, z=1.96):
    if n == 0:
        return float("nan"), float("nan")
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def pct(k, n):
    lo, hi = wilson(k, n)
    return f"{100 * k / n:.0f} % [{100 * lo:.0f}–{100 * hi:.0f}]" if n else "—"


def classify(o):
    if o == "success":
        return "success"
    if o in REFUSAL:
        return "safe refusal"
    if o in INFRA:
        return "error"
    return "failed attempt"


KEY = ["scenario", "method", "recovery", "fault", "seed"]


def load(path):
    """One row per trial key: an infrastructure error that was re-run keeps the re-run."""
    df = pd.read_csv(path).sort_values("wall_time")
    keep = []
    for _, g in df.groupby(KEY, sort=False):
        ok = g[~g["outcome"].isin(INFRA)]
        keep.append((ok if len(ok) else g).iloc[-1])
    out = pd.DataFrame(keep).reset_index(drop=True)
    out["cls"] = out["outcome"].map(classify)
    return out, int(df["outcome"].isin(INFRA).sum())


def methods_section(df, n_infra):
    L = ["## G1 — base-placement methods (no runtime checks)", "",
         f"{len(df)} missions: {', '.join(sorted(df['scenario'].unique()))} × seeds; the supervisor "
         "runs with `recovery:=none`, so the outcome is decided by where each method parks the base. "
         f"Infrastructure errors re-run: {n_infra}.", "",
         "| method | missions | **pick and place** | picked | safe refusal | failed attempts | "
         "mission time (s) | driven (m) |", "|---|---|---|---|---|---|---|---|"]
    for m in ORDER:
        g = df[df["method"] == m]
        if g.empty:
            continue
        n = len(g)
        s = int((g["cls"] == "success").sum())
        ok = g[g["cls"] == "success"]
        t = f"{ok['mission_s'].mean():.0f}" if len(ok) else "—"
        dist = f"{ok['nav_dist'].mean():.1f}" if len(ok) else "—"
        L.append(f"| {LABEL[m]} | {n} | **{pct(s, n)}** | {int(g['picked'].sum())} | "
                 f"{int((g['cls'] == 'safe refusal').sum())} | {int((g['cls'] == 'failed attempt').sum())} | "
                 f"{t} | {dist} |")
    L += ["", "Mission time and distance are means over successful missions (simulated time).", "",
          "### By scenario", "", "| scenario | method | missions | success | outcomes |", "|---|---|---|---|---|"]
    for sc in sorted(df["scenario"].unique()):
        for m in ORDER:
            g = df[(df["scenario"] == sc) & (df["method"] == m)]
            if g.empty:
                continue
            oc = ", ".join(f"{k} {v}" for k, v in g["outcome"].value_counts().items())
            L.append(f"| {sc} | {LABEL[m]} | {len(g)} | {int((g['cls'] == 'success').sum())} | {oc} |")
    L.append("")
    return L


def faults_section(df, n_infra):
    L = ["## G2 — the supervisor under injected faults (method C)", "",
         f"{len(df)} missions. Each fault is injected by the test harness (`fault:=...`); the three "
         "supervisor modes run the same tree: `none` = no checks (the original pipeline), "
         "`refuse` = checks, stop safely when one fails, `recover` = checks plus recovery. "
         f"Infrastructure errors re-run: {n_infra}.", "",
         "| fault | mode | missions | **success** | safe refusal | failed attempts | recovery actions "
         "(mean per mission) | recovery time (s) | arm moving with a person in the zone (s) |",
         "|---|---|---|---|---|---|---|---|---|"]
    for f in [x for x in ["none"] + FAULTS if x in set(df["fault"])]:
        for mode in MODES:
            g = df[(df["fault"] == f) & (df["recovery"] == mode)]
            if g.empty:
                continue
            n = len(g)
            s = int((g["cls"] == "success").sum())
            acts = []
            for col, name in [("n_replans", "re-plan"), ("n_relooks", "re-look"),
                              ("n_relocalisations", "re-localise"), ("n_safety_resumes", "resume"),
                              ("n_regrasps", "re-grasp")]:
                v = g[col].mean()
                if v > 0:
                    acts.append(f"{name} {v:.1f}")
            rec = g[g["recovery_s"] > 0]["recovery_s"]
            rec_s = f"{rec.mean():.0f}" if len(rec) else "—"
            L.append(f"| {FAULT_LABEL[f]} | {mode} | {n} | **{pct(s, n)}** | "
                     f"{int((g['cls'] == 'safe refusal').sum())} | {int((g['cls'] == 'failed attempt').sum())} | "
                     f"{', '.join(acts) or '—'} | {rec_s} | {g['safety_violation_s'].mean():.1f} |")
    L += ["", "Outcome counts per cell:", ""]
    for f in [x for x in ["none"] + FAULTS if x in set(df["fault"])]:
        for mode in MODES:
            g = df[(df["fault"] == f) & (df["recovery"] == mode)]
            if len(g):
                oc = ", ".join(f"{k} {v}" for k, v in g["outcome"].value_counts().items())
                L.append(f"- {f} / {mode}: {oc}")
    L.append("")
    return L


def faults_figure(df, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    faults = [f for f in FAULTS if f in set(df["fault"])]
    if not faults:
        return False
    fig, axes = plt.subplots(1, len(faults), figsize=(3.6 * len(faults), 3.4), sharey=True)
    axes = np.atleast_1d(axes)
    for ax, f in zip(axes, faults):
        x = np.arange(len(MODES))
        bottom = np.zeros(len(MODES))
        for cls in ["success", "safe refusal", "failed attempt"]:
            vals = []
            for mode in MODES:
                g = df[(df["fault"] == f) & (df["recovery"] == mode)]
                vals.append(100 * (g["cls"] == cls).mean() if len(g) else 0)
            vals = np.array(vals)
            ax.bar(x, vals, bottom=bottom, width=0.62, color=CLASS_COLOR[cls], label=cls,
                   edgecolor="white", linewidth=2)
            for xi, v, b in zip(x, vals, bottom):
                if v >= 12:
                    ax.text(xi, b + v / 2, f"{v:.0f}%", ha="center", va="center", fontsize=8.5, color=TEXT)
            bottom += vals
        ax.set_xticks(x, MODES)
        ax.set_title(FAULT_LABEL[f].split(" (")[0], loc="left", fontsize=10, color=TEXT)
        if f == "intruder":
            g = df[(df["fault"] == f) & (df["recovery"] == "none")]
            if len(g):
                ax.text(0.0, -0.17, f"none: the arm kept moving for {g['safety_violation_s'].mean():.1f} s "
                        "with a person in the zone", transform=ax.transAxes, fontsize=8.5, color=TEXT)
        ax.set_ylim(0, 100)
        ax.grid(True, axis="y", color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color("#bbbbbb")
        ax.tick_params(colors=TEXT2, labelsize=9)
    axes[0].set_ylabel("missions (%)", color=TEXT2)
    axes[-1].legend(frameon=False, fontsize=8.5, loc="upper left", bbox_to_anchor=(1.0, 1.0))
    fig.suptitle("Supervisor mode vs injected fault (method C, Gazebo)", x=0.01, ha="left",
                 fontsize=11, color=TEXT)
    fig.tight_layout()
    fig.savefig(path, dpi=150, facecolor="white", bbox_inches="tight")
    return True


def measurement_section(frames, arrivals):
    df = pd.concat(frames, ignore_index=True)
    L = ["## What was measured along the way", ""]
    d = df[(df["det_ok"] == 1) & (df["det_err_xy"] >= 0) & (df["det_partial"] == 0)]
    if len(d):
        L += [f"**Wrist-camera detector** ({len(d)} complete views of the box on the counter): error "
              f"relative to the base median {1000 * d['det_err_xy'].median():.1f} mm, 95th percentile "
              f"{1000 * d['det_err_xy'].quantile(0.95):.1f} mm; height median {1000 * d['det_err_z'].median():.1f} mm; "
              f"yaw median {math.degrees(d['det_err_yaw'].median()):.1f} deg. The spread is narrow "
              f"(5th–95th percentile {1000 * d['det_err_xy'].quantile(0.05):.1f}–{1000 * d['det_err_xy'].quantile(0.95):.1f} mm), "
              "so most of it is a constant offset rather than noise; its source (depth projection, transform "
              "timing) was not isolated. In the map frame the same detections are off by median "
              f"{100 * d['det_err_map_xy'].median():.1f} cm — that is AMCL's error, which the grasp does not see "
              "because it uses the box relative to the base.", ""]
    handled = (df["fault"] == "none") | (df["recovery"] != "none")
    g = df[(df["grasp_err_xy"] >= 0) & (df["det_ok"] == 1) & (df["det_partial"] == 0)
           & (df["det_used_prior"] == 0) & handled]
    if len(g):
        L += [f"**Grasp** ({len(g)} descents from a complete detection, excluding the faults left "
              f"unhandled on purpose): TCP to box median {1000 * g['grasp_err_xy'].median():.1f} mm, "
              f"95th percentile {1000 * g['grasp_err_xy'].quantile(0.95):.1f} mm, "
              f"{int((g['grasp_err_xy'] > 0.02).sum())} beyond the gripper's 20 mm tolerance.", ""]
    p = df[df["released"] == 1]
    if len(p):
        agree = int((p["place_verified"] == p["placed_true"]).sum())
        L += [f"**Placement** ({len(p)} releases): box centre to target median "
              f"{100 * p['place_err_xy'].median():.1f} cm, max {100 * p['place_err_xy'].max():.1f} cm "
              f"(zone ±15 cm); {int(p['placed_true'].sum())} inside the zone. The camera check agreed with "
              f"ground truth in {agree} of {len(p)}; it measures through the same AMCL estimate the robot "
              "placed with, so it cannot see the localisation part of the placement error.", ""]
    if arrivals is not None and len(arrivals):
        a = arrivals
        dx, dy = a["reached_x"] - a["goal_x"], a["reached_y"] - a["goal_y"]
        app = np.arctan2(a["goal_y"] - a["from_y"], a["goal_x"] - a["from_x"])
        along = np.cos(app) * dx + np.sin(app) * dy
        loc = np.hypot(a["believed_x"] - a["reached_x"], a["believed_y"] - a["reached_y"])
        L += [f"**Nav2 arrivals** ({len(a)}, every drive of every mission): along the approach mean "
              f"{100 * along.mean():+.1f} cm, short in {int((along < 0).sum())} of {len(a)}; "
              f"position error median {100 * np.median(np.hypot(dx, dy)):.1f} cm. AMCL error at arrival: "
              f"median {100 * np.median(loc):.1f} cm, RMS {100 * math.sqrt(np.mean(loc ** 2)):.1f} cm.", "",
              "**Refit vs the model these missions ran with.** With the EKF in the loop the stop-short is "
              f"larger ({100 * along.mean():+.1f} cm) than the −8.4 cm fitted earlier without it, which "
              "`ramp_core.yaml` still holds, so the planner under-estimated the bias here. To close the loop "
              "again: `scripts/fit_exec_noise.py results/gazebo/arrivals.csv` and "
              "`scripts/fit_perception_error.py results/gazebo/*.csv` print the new `noise:` and detector "
              "values; paste them, rebuild, re-run.", ""]
    return L


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--methods", type=pathlib.Path, required=True)
    ap.add_argument("--faults", type=pathlib.Path)
    ap.add_argument("--arrivals", type=pathlib.Path)
    args = ap.parse_args()
    out_dir = args.methods.parent
    dm, n_infra_m = load(args.methods)
    frames = [dm]
    L = ["# Gazebo pick-and-place missions — generated summary", "",
         "Generated by `scripts/analyze_gazebo_trials.py`. Do not edit by hand. Rates: 95 % Wilson "
         "intervals. Success = box picked and placed inside the ±15 cm zone (Gazebo ground truth).", ""]
    L += methods_section(dm, n_infra_m)
    if args.faults and args.faults.exists():
        df_, n_infra_f = load(args.faults)
        frames.append(df_)
        L += faults_section(df_, n_infra_f)
        if faults_figure(df_, out_dir / "faults.png"):
            L += ["![supervisor modes under faults](faults.png)", ""]
    arrivals = pd.read_csv(args.arrivals) if args.arrivals and args.arrivals.exists() else None
    L += measurement_section(frames, arrivals)
    (out_dir / "summary.md").write_text("\n".join(L))
    print(f"wrote {out_dir / 'summary.md'}")


if __name__ == "__main__":
    main()
