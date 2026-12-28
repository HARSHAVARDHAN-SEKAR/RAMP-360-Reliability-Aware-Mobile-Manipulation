#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Fill the result tables in README.md from the generated CSVs (no hand-typed numbers).

    python3 scripts/update_readme.py

Re-run after re-running the benchmark or the Gazebo trials.
"""
import pathlib
import re

import sys

import numpy as np
import pandas as pd

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent))
REPO = pathlib.Path(__file__).resolve().parents[1]
LABEL = {"A_sequential": "A sequential", "B_reachability": "B reachability",
         "C_robust": "C robust (p_min 0.8)", "sequential": "A sequential",
         "reachability": "B reachability", "robust": "C robust"}


def replace_block(text: str, name: str, body: str) -> str:
    begin, end = f"<!--{name}:BEGIN-->", f"<!--{name}:END-->"
    block = f"{begin}\n{body.strip()}\n{end}"
    if begin in text:
        return re.sub(re.escape(begin) + r".*?" + re.escape(end), lambda _: block, text, flags=re.S)
    return text.replace(f"<!--{name}-->", block)


def kinematic_table() -> str:
    agg = pd.read_csv(REPO / "results" / "kinematic" / "summary.csv")
    agg = agg[agg["mode"] == "closed_loop"]
    levels = [0.03, 0.06, 0.15]
    head = "| method | " + " | ".join(f"σ = {100 * s:.0f} cm / {s:.2f} rad" for s in levels) + " |"
    lines = [head, "|---|" + "---|" * len(levels)]
    for m in ["A_sequential", "B_reachability", "C_robust"]:
        cells = []
        for s in levels:
            r = agg[(agg["method"] == m) & (np.isclose(agg["exec_sigma"], s))].iloc[0]
            cells.append(f"{100 * r.completed:.0f} % done · {100 * r.failed_attempt:.0f} % failed")
        lines.append(f"| {LABEL[m]} | " + " | ".join(cells) + " |")
    trade = pd.read_csv(REPO / "results" / "kinematic" / "threshold_tradeoff.csv")
    cells = []
    for s in levels:
        r = trade[np.isclose(trade["exec_sigma"], s) & np.isclose(trade["p_min"], 0.0)].iloc[0]
        cells.append(f"{100 * r.completed:.0f} % done · {100 * r.failed:.0f} % failed")
    lines.append("| C robust, never refuse (p_min 0) | " + " | ".join(cells) + " |")
    lines.append("")
    lines.append("*done* = object grasped; *failed* = the robot tried and collided, missed or could not "
                 "reach; the rest were refused. σ is the standard deviation of where the base really "
                 "stops relative to its goal. 480 tasks per cell. The last row is the same decisions as C "
                 "without refusals (exact: refused goals were also executed in the benchmark).")

    meas = REPO / "results" / "kinematic_measured" / "summary.csv"
    if meas.exists():
        m = pd.read_csv(meas)
        lines += ["", "**At the arrival error measured in Gazebo** (stops 8.4 cm short along the approach, "
                  "3.4 cm / 3.9° spread; [`experiments/benchmark_measured.yaml`](experiments/benchmark_measured.yaml)):", "",
                  "| method | done | failed | refused |", "|---|---|---|---|"]
        names = {"A_sequential": "A sequential", "B_reachability": "B reachability",
                 "C_fixed_model": "C robust, zero-mean model (no bias term)",
                 "C_robust": "C robust, measured model"}
        for key in ["A_sequential", "B_reachability", "C_fixed_model", "C_robust"]:
            r = m[m["method"] == key]
            if r.empty:
                continue
            r = r.iloc[0]
            lines.append(f"| {names[key]} | {100 * r.completed:.0f} % | {100 * r.failed_attempt:.0f} % | "
                         f"{100 * r.refused:.0f} % |")
    return "\n".join(lines)


def _dedupe(df):
    df = df.sort_values("wall_time")
    keep = []
    for _, g in df.groupby(["scenario", "method", "seed"], sort=False):
        ok = g[g["outcome"] != "error"]
        keep.append((ok if len(ok) else g).iloc[-1])
    return pd.DataFrame(keep).reset_index(drop=True)


def gazebo_block() -> str:
    import analyze_gazebo_trials as ag   # same classification and intervals as summary.md
    g1 = REPO / "results" / "gazebo" / "gazebo_trials.csv"
    g2 = REPO / "results" / "gazebo" / "faults.csv"
    arrivals = REPO / "results" / "gazebo" / "arrivals.csv"
    if not g1.exists():
        return ("*Not run yet: `scripts/run_gazebo_trials.sh` (protocol in `docs/experiments.md`). The earlier "
                "pick-only results are in `results/gazebo/archive_v2_pick_only/`.*")
    df, _ = ag.load(g1)
    n_sc = df["scenario"].nunique()
    n_seed = df["seed"].nunique()
    lines = [f"**G1 — where each method parks the base.** {len(df)} pick-and-place missions "
             f"({n_sc} scenes × {n_seed} seeds per method), supervisor without runtime checks "
             "(`recovery:=none`), real detector, Gazebo ground truth for scoring.", "",
             "| method | **picked and placed** | picked | safe refusal | failed attempt |",
             "|---|---|---|---|---|"]
    for m in ag.ORDER:
        g = df[df["method"] == m]
        if g.empty:
            continue
        n = len(g)
        s_ = int((g["cls"] == "success").sum())
        lines.append(f"| {ag.LABEL[m]} | **{ag.pct(s_, n)}** | {int(g['picked'].sum())}/{n} | "
                     f"{int((g['cls'] == 'safe refusal').sum())} | {int((g['cls'] == 'failed attempt').sum())} |")
    lines += ["", "Rates with 95 % Wilson intervals. *Safe refusal*: the robot stopped before acting; "
              "*failed attempt*: it acted and failed (missed, blocked, could not drive there, box outside the "
              "drop zone)."]
    why = []
    for m in ag.ORDER:
        g = df[(df["method"] == m) & (df["cls"] != "success")]
        if len(g):
            why.append(f"{ag.LABEL[m].split()[0]}: " + ", ".join(f"`{k}` {v}" for k, v in g["outcome"].value_counts().items()))
    if why:
        lines += ["", "What went wrong — " + "; ".join(why) + "."]
    if g2.exists():
        d2, _ = ag.load(g2)
        per = d2.groupby(["fault", "recovery"]).size()
        cells = f"{int(per.min())}" if per.min() == per.max() else f"{int(per.min())}–{int(per.max())}"
        lines += ["", f"**G2 — the supervisor under injected faults** (method C, {cells} "
                  "missions per cell). Picked and placed / missions, then what happened to the rest:", "",
                  "| injected fault | no checks (`none`) | checks, stop safely (`refuse`) | checks + recovery (`recover`) |",
                  "|---|---|---|---|"]
        for f in ag.FAULTS:
            cells = []
            for mode in ag.MODES:
                g = d2[(d2["fault"] == f) & (d2["recovery"] == mode)]
                if g.empty:
                    cells.append("—")
                    continue
                s_ = int((g["cls"] == "success").sum())
                r_ = int((g["cls"] == "safe refusal").sum())
                f_ = int((g["cls"] == "failed attempt").sum())
                rest = ", ".join(x for x in [f"{r_} refused" if r_ else "", f"{f_} failed" if f_ else ""] if x)
                cells.append(f"**{s_}/{len(g)}**" + (f" ({rest})" if rest else ""))
            lines.append(f"| {ag.FAULT_LABEL[f]} | " + " | ".join(cells) + " |")
        lines += ["", "![supervisor modes under faults](results/gazebo/faults.png)"]
        it = d2[d2["fault"] == "intruder"]
        if len(it):
            v_none = it[it["recovery"] == "none"]["safety_violation_s"].mean()
            v_enf = it[it["recovery"] != "none"]["safety_violation_s"].mean()
            lines += ["", f"With a person in the protective zone, the arm kept moving for {v_none:.1f} s on average "
                      f"without the safety monitor, and for {v_enf:.2f} s (the time to stop) with it."]
        rec = d2[(d2["recovery"] == "recover") & (d2["recovery_s"] > 0)]
        if len(rec):
            lines.append(f"Recoveries cost {rec['recovery_s'].median():.0f} s of simulated time (median).")
    if arrivals.exists():
        a = pd.read_csv(arrivals)
        if len(a) and "from_x" in a:
            dx, dy = a["reached_x"] - a["goal_x"], a["reached_y"] - a["goal_y"]
            app = np.arctan2(a["goal_y"] - a["from_y"], a["goal_x"] - a["from_x"])
            along = np.cos(app) * dx + np.sin(app) * dy
            loc = np.hypot(a["believed_x"] - a["reached_x"], a["believed_y"] - a["reached_y"])
            lines += ["", f"Across all {len(a)} Nav2 arrivals of these missions (EKF + AMCL, goal checker "
                      f"5 cm / 0.05 rad), the base stopped short along its approach in **{int((along < 0).sum())} "
                      f"of {len(a)}**, by {100 * -along.mean():.1f} cm on average; AMCL's error at arrival had a "
                      f"median of {100 * np.median(loc):.1f} cm."]
    lines += ["", "Everything per scene, the detector, grasp and placement errors, and every outcome: "
              "[`results/gazebo/summary.md`](results/gazebo/summary.md)."]
    return "\n".join(lines)


def main():
    readme = REPO / "README.md"
    text = readme.read_text()
    text = replace_block(text, "KINEMATIC_TABLE", kinematic_table())
    text = replace_block(text, "GAZEBO_RESULTS", gazebo_block())
    readme.write_text(text)
    print("README.md tables updated")


if __name__ == "__main__":
    main()
