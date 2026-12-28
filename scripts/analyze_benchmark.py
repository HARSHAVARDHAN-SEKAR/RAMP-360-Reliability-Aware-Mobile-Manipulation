#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Summarise a ramp_benchmark run: tables (Markdown + CSV) and figures (PNG).

    python3 scripts/analyze_benchmark.py results/kinematic

Every number in the generated summary.md is computed here from episodes.csv; nothing is
typed in by hand.  Intervals are 95 % Wilson score intervals over episodes.
"""
from __future__ import annotations

import argparse
import math
import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402
import yaml  # noqa: E402

# Categorical slots 1-4 of the validated reference palette (light mode).  Order is fixed:
# colour follows the method, never its rank.  Slots 2-4 are below 3:1 contrast on white,
# so every line is also direct-labelled and has its own marker + dash pattern.
METHODS = ["A_sequential", "B_reachability", "C_robust", "C_fixed_model"]
LABEL = {
    "A_sequential": "A  sequential",
    "B_reachability": "B  reachability",
    "C_robust": "C  robust",
    "C_fixed_model": "C  robust, fixed model",
}
COLOR = {
    "A_sequential": "#257de0",
    "B_reachability": "#f47230",
    "C_robust": "#00b894",
    "C_fixed_model": "#f2a600",
}
MARKER = {"A_sequential": "o", "B_reachability": "s", "C_robust": "D", "C_fixed_model": "^"}
DASH = {"A_sequential": "-", "B_reachability": "-", "C_robust": "-", "C_fixed_model": (0, (4, 2))}
TEXT = "#191919"
TEXT2 = "#666666"
GRID = "#e6e6e6"

OUTCOME_ORDER = ["completed", "refused", "collision", "missed or unreachable"]
OUTCOME_COLOR = dict(zip(OUTCOME_ORDER, ["#257de0", "#f47230", "#00b894", "#f2a600"]))


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float, float]:
    if n == 0:
        return float("nan"), float("nan"), float("nan")
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, max(0.0, c - h), min(1.0, c + h)


def pct(p: float) -> str:
    return "n/a" if p != p else f"{100 * p:.1f}"


def ci_str(k: int, n: int) -> str:
    p, lo, hi = wilson(k, n)
    return f"{pct(p)} [{pct(lo)}, {pct(hi)}]"


def outcome(row) -> str:
    if row.success:
        return "completed"
    if not row.attempted:
        return "refused"
    if row.fail_reason in ("base_collision", "arm_collision"):
        return "collision"
    return "missed or unreachable"


def style_axes(ax):
    ax.grid(True, axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.tick_params(colors=TEXT2, labelsize=9)
    ax.xaxis.label.set_color(TEXT2)
    ax.yaxis.label.set_color(TEXT2)


def line_panel(ax, agg, mode, metric, title, ylim):
    sub = agg[agg["mode"] == mode]
    ends = []
    for m in METHODS:
        d = sub[sub["method"] == m].sort_values("exec_sigma")
        if d.empty:
            continue
        x = 100 * d["exec_sigma"]
        ax.fill_between(x, 100 * d[f"{metric}_lo"], 100 * d[f"{metric}_hi"],
                        color=COLOR[m], alpha=0.12, linewidth=0)
        ax.plot(x, 100 * d[metric], color=COLOR[m], linewidth=1.6, linestyle=DASH[m],
                marker=MARKER[m], markersize=6, markeredgecolor="white", markeredgewidth=1.2)
        ends.append([float(x.iloc[-1]), 100 * float(d[metric].iloc[-1]), m])
    # Direct labels at the right end, nudged apart so they never overlap.
    ends.sort(key=lambda e: e[1])
    min_gap = (ylim[1] - ylim[0]) * 0.065
    for i in range(1, len(ends)):
        ends[i][1] = max(ends[i][1], ends[i - 1][1] + min_gap)
    for x, y, m in ends:
        y_true = 100 * float(sub[sub["method"] == m].sort_values("exec_sigma")[metric].iloc[-1])
        ax.annotate(LABEL[m], xy=(x, y_true), xytext=(x + 1.6, y), textcoords="data",
                    va="center", fontsize=8.5, color=TEXT, annotation_clip=False,
                    arrowprops=dict(arrowstyle="-", color="#999999", linewidth=0.7,
                                    shrinkA=0, shrinkB=4))
    if title:
        ax.set_title(title, loc="left", fontsize=10.5, color=TEXT)
    ax.set_ylim(*ylim)
    style_axes(ax)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("results", type=pathlib.Path)
    ap.add_argument("--label", action="append", default=[], metavar="METHOD=TEXT",
                    help="override a method label, e.g. C_fixed_model='C, zero-bias model'")
    args = ap.parse_args()
    for kv in args.label:
        k, v = kv.split("=", 1)
        LABEL[k] = v
    out = args.results
    df = pd.read_csv(out / "episodes.csv")
    info = yaml.safe_load(open(out / "run_info.yaml")) if (out / "run_info.yaml").exists() else {}
    plots = out / "plots"
    plots.mkdir(exist_ok=True)

    df["failed_attempt"] = (df["attempted"] == 1) & (df["success"] == 0)
    df["outcome"] = df.apply(outcome, axis=1)

    # ------------------------------------------------------------------ aggregates
    rows = []
    for (mode, level, sigma, method), g in df.groupby(["mode", "level", "exec_sigma", "method"]):
        n = len(g)
        k_succ = int(g["success"].sum())
        k_fail = int(g["failed_attempt"].sum())
        k_ref = int((g["attempted"] == 0).sum())
        n_att = int(g["attempted"].sum())
        p, lo, hi = wilson(k_succ, n)
        pf, flo, fhi = wilson(k_fail, n)
        pa, _, _ = wilson(k_succ, n_att)
        rows.append(dict(mode=mode, level=level, exec_sigma=sigma, method=method, n=n,
                         completed=p, completed_lo=lo, completed_hi=hi,
                         failed_attempt=pf, failed_attempt_lo=flo, failed_attempt_hi=fhi,
                         refused=k_ref / n, success_given_attempt=pa,
                         k_completed=k_succ, k_failed=k_fail, k_refused=k_ref, n_attempted=n_att))
    agg = pd.DataFrame(rows)
    agg.to_csv(out / "summary.csv", index=False)

    # ------------------------------------------------------------------ figures 1 + 2
    # Closed loop only: in open loop every method fails (see the table in summary.md), so
    # a second panel would be a row of zeros.
    multi_level = agg["exec_sigma"].nunique() >= 2
    for metric, ylabel, title, fname in ([] if not multi_level else [
        ("completed", "Tasks completed  [%]",
         "Task completion vs. base arrival error  (closed loop, shaded: 95% CI)",
         "completion_vs_arrival_error.png"),
        ("failed_attempt", "Attempts that failed  [% of tasks]",
         "Failed attempts (collision, miss, unreachable) vs. base arrival error",
         "failed_attempts_vs_arrival_error.png"),
    ]):
        fig, ax = plt.subplots(figsize=(8.2, 4.4))
        top = 105 if metric == "completed" else max(5.0, 100 * float(
            agg[agg["mode"] == "closed_loop"][f"{metric}_hi"].max()) * 1.12)
        line_panel(ax, agg, "closed_loop", metric, "", (0, top))
        sig = sorted(agg["exec_sigma"].unique())
        ax.set_xticks([100 * v for v in sig])
        ax.set_xticklabels([f"{100 * v:.0f} cm\n{v:.2f} rad" for v in sig])
        ax.set_xlabel("Nav2 arrival error σ (position, heading)")
        ax.set_ylabel(ylabel)
        ax.set_title(title, loc="left", fontsize=11, color=TEXT)
        handles = [plt.Line2D([], [], color=COLOR[m], linestyle=DASH[m], marker=MARKER[m],
                              markersize=6, markeredgecolor="white", linewidth=1.6) for m in METHODS]
        ax.legend(handles, [LABEL[m] for m in METHODS], frameon=False, fontsize=8.5,
                  loc="lower left" if metric == "completed" else "upper left", labelcolor=TEXT)
        fig.tight_layout(rect=(0, 0, 0.84, 1))
        fig.savefig(plots / fname, dpi=160)
        plt.close(fig)

    # ------------------------------------------------------------------ figure 3: outcomes
    lvl = "L3" if "L3" in set(df["level"]) else sorted(set(df["level"]))[-1]
    sub = df[(df["mode"] == "closed_loop") & (df["level"] == lvl)]
    fig, ax = plt.subplots(figsize=(9.5, 3.2))
    ylabels = []
    for i, m in enumerate(reversed(METHODS)):
        g = sub[sub["method"] == m]
        if g.empty:
            continue
        left = 0.0
        for oc in OUTCOME_ORDER:
            frac = 100 * float((g["outcome"] == oc).mean())
            if frac > 0:
                ax.barh(i, frac, left=left, height=0.62, color=OUTCOME_COLOR[oc],
                        edgecolor="white", linewidth=2)
                if frac >= 7:
                    ax.text(left + frac / 2, i, f"{frac:.0f}%", ha="center", va="center",
                            fontsize=8.5, color=TEXT)
            left += frac
        ylabels.append(LABEL[m])
    ax.set_yticks(range(len(ylabels)))
    ax.set_yticklabels(ylabels, color=TEXT, fontsize=9)
    ax.set_xlim(0, 100)
    ax.set_xlabel("Share of tasks  [%]")
    style_axes(ax)
    ax.grid(False)
    handles = [plt.Rectangle((0, 0), 1, 1, color=OUTCOME_COLOR[o]) for o in OUTCOME_ORDER]
    ax.legend(handles, OUTCOME_ORDER, ncol=4, frameon=False, fontsize=8.5,
              loc="lower left", bbox_to_anchor=(0, 1.0), labelcolor=TEXT)
    sig = float(sub["exec_sigma"].iloc[0]) if len(sub) else float("nan")
    ax.set_title(f"Outcomes at arrival error σ = {100 * sig:.0f} cm / {sig:.2f} rad (closed loop)",
                 loc="left", fontsize=11, color=TEXT, pad=26)
    fig.tight_layout()
    fig.savefig(plots / "outcomes_closed_loop.png", dpi=160)
    plt.close(fig)

    # ------------------------------------------------------------------ figure 5: threshold trade-off
    # C's goal does not depend on p_min (it is the argmax of predicted success), and refused
    # goals were shadow-executed, so the outcome for ANY threshold is known exactly.
    cl = df[df["mode"] == "closed_loop"]
    thresholds = [0.0, 0.3, 0.5, 0.6, 0.7, 0.8, 0.9, 0.95]
    trade = []
    for lv, g in cl[cl["method"] == "C_robust"].groupby("level"):
        has = g["est_success"] >= 0
        res = g["success"].where(g["attempted"] == 1, g["shadow_success"])
        for t in thresholds:
            att = has & (g["est_success"] >= t)
            trade.append(dict(level=lv, exec_sigma=float(g["exec_sigma"].iloc[0]), p_min=t,
                              completed=float((att & (res == 1)).mean()),
                              failed=float((att & (res == 0)).mean())))
    trade = pd.DataFrame(trade)
    trade.to_csv(out / "threshold_tradeoff.csv", index=False)
    by_sigma = trade.groupby("level")["exec_sigma"].first().sort_values()
    show = [lv for lv, sg in by_sigma.items() if sg > 0][:4] or list(by_sigma.index[:1])
    fig, axes = plt.subplots(1, len(show), figsize=(3.3 * len(show), 3.9), sharex=True, sharey=True)
    axes = [axes] if len(show) == 1 else list(axes)
    for ax, lv in zip(axes, show):
        t = trade[trade["level"] == lv]
        ax.plot(100 * t["failed"], 100 * t["completed"], color=COLOR["C_robust"], linewidth=1.6,
                marker=MARKER["C_robust"], markersize=5, markeredgecolor="white", markeredgewidth=1)
        for _, r in t.iterrows():
            if r.p_min in (0.0, 0.8, 0.95):
                ax.annotate(f"{r.p_min:g}", (100 * r.failed, 100 * r.completed), xytext=(5, -11),
                            textcoords="offset points", fontsize=7.5, color=TEXT2)
        for m in ("A_sequential", "B_reachability"):
            g = cl[(cl["level"] == lv) & (cl["method"] == m)]
            ax.plot(100 * ((g["attempted"] == 1) & (g["success"] == 0)).mean(), 100 * g["success"].mean(),
                    linestyle="none", marker=MARKER[m], markersize=8, color=COLOR[m],
                    markeredgecolor="white", markeredgewidth=1.2)
        sig = float(t["exec_sigma"].iloc[0])
        ax.set_title(f"{lv}: arrival σ = {100 * sig:.0f} cm / {sig:.2f} rad", loc="left", fontsize=9.5, color=TEXT)
        ax.set_xlabel("Failed attempts  [% of tasks]")
        style_axes(ax)
        ax.grid(True, axis="x", color=GRID, linewidth=0.8)
    axes[0].set_ylabel("Tasks completed  [%]")
    axes[0].set_xlim(-2, 62)
    axes[0].set_ylim(0, 100)
    handles = [plt.Line2D([], [], color=COLOR["C_robust"], marker=MARKER["C_robust"], linewidth=1.6,
                          markersize=5, markeredgecolor="white"),
               plt.Line2D([], [], color=COLOR["B_reachability"], marker=MARKER["B_reachability"],
                          linestyle="none", markersize=8, markeredgecolor="white"),
               plt.Line2D([], [], color=COLOR["A_sequential"], marker=MARKER["A_sequential"],
                          linestyle="none", markersize=8, markeredgecolor="white")]
    fig.legend(handles, ["C  robust (point labels: refusal threshold p_min)", LABEL["B_reachability"],
                         LABEL["A_sequential"]], ncol=3, frameon=False, fontsize=8.5,
               loc="upper left", bbox_to_anchor=(0.01, 0.94), labelcolor=TEXT)
    fig.suptitle("Completed vs. failed attempts (closed loop).  Up and to the left is better.",
                 x=0.01, ha="left", fontsize=11.5, color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(plots / "tradeoff_vs_threshold.png", dpi=160)
    plt.close(fig)

    # ------------------------------------------------------------------ figure 4: calibration
    c = df[(df["method"] == "C_robust") & (df["est_success"] >= 0)].copy()
    c["observed"] = c.apply(lambda r: r.success if r.attempted else r.shadow_success, axis=1)
    c = c[c["observed"] >= 0]
    bins = [0.0, 0.5, 0.65, 0.8, 0.9, 0.95, 1.0001]
    c["bin"] = pd.cut(c["est_success"], bins, right=False)
    cal = []
    for b, g in c.groupby("bin", observed=True):
        k, n = int(g["observed"].sum()), len(g)
        p, lo, hi = wilson(k, n)
        cal.append(dict(bin=str(b), predicted=float(g["est_success"].mean()), observed=p,
                        lo=lo, hi=hi, n=n))
    cal = pd.DataFrame(cal)
    fig, ax = plt.subplots(figsize=(4.8, 4.4))
    ax.plot([0, 1], [0, 1], color="#bbbbbb", linewidth=1, linestyle=(0, (3, 3)))
    if not cal.empty:
        ax.errorbar(cal["predicted"], cal["observed"],
                    yerr=[cal["observed"] - cal["lo"], cal["hi"] - cal["observed"]],
                    fmt="o", color=COLOR["C_robust"], ecolor=COLOR["C_robust"], elinewidth=1.4,
                    markersize=7, markeredgecolor="white", markeredgewidth=1.2, capsize=0)
        for _, r in cal.iterrows():
            ax.annotate(f"n={r.n}", (r.predicted, r.observed), xytext=(7, -10),
                        textcoords="offset points", fontsize=7.5, color=TEXT2)
    ax.axvline(0.8, color=TEXT2, linewidth=0.8)
    ax.text(0.79, 0.04, "refusal threshold p_min", rotation=90, ha="right", va="bottom",
            fontsize=7.5, color=TEXT2)
    ax.set_xlim(0, 1.02)
    ax.set_ylim(0, 1.02)
    ax.set_xlabel("Predicted P(success)  (planner's Monte Carlo)")
    ax.set_ylabel("Observed success rate")
    ax.set_title("Is method C's prediction honest?", loc="left", fontsize=11, color=TEXT)
    style_axes(ax)
    fig.tight_layout()
    fig.savefig(plots / "calibration_C_robust.png", dpi=160)
    plt.close(fig)

    # ------------------------------------------------------------------ summary.md
    lines = ["# Kinematic benchmark — generated summary", ""]
    lines.append("Generated by `scripts/analyze_benchmark.py` from `episodes.csv`. "
                 "Do not edit by hand; re-run the script instead.")
    lines.append("")
    if info:
        lines.append(f"- run: {info.get('timestamp', '?')}, seed {info.get('seed')}, "
                     f"{info.get('n_scenarios')} scenarios × {info.get('episodes_per_scenario')} "
                     f"episodes, {info.get('rows')} rows, {info.get('wall_time_s', 0):.0f} s on "
                     f"{info.get('threads')} threads")
    n_scen = df["scenario"].nunique()
    n_solv = int(df.groupby("scenario")["solvable"].first().sum())
    lines.append(f"- {n_solv} of {n_scen} scenarios are solvable (some candidate is nominally "
                 "feasible for the true object); the rest should be refused.")
    lines.append("- Arrival-error levels (σ, biases) are defined in the experiment YAML "
                 f"(`{pathlib.Path(info.get('experiment', 'experiments/...')).name}`).")
    lines.append("- Values are % of tasks, with 95 % Wilson intervals. "
                 "**Completed** = object grasped. **Failed attempts** = the robot tried and "
                 "collided, missed or could not reach. Refusals are neither.")
    lines.append("")
    for mode, title in [("closed_loop", "Closed loop (re-perceive after arrival)"),
                        ("open_loop", "Open loop (reach for the pre-drive estimate)")]:
        s = agg[agg["mode"] == mode].sort_values(["exec_sigma", "method"])
        if s.empty:
            continue
        lines += [f"## {title}", "",
                  "| level (arrival σ) | method | completed % | failed attempts % | refused % | success when attempted % |",
                  "|---|---|---|---|---|---|"]
        for _, r in s.iterrows():
            lines.append(
                f"| {r.level} ({100 * r.exec_sigma:.1f} cm) | {LABEL[r.method]} | "
                f"{ci_str(r.k_completed, r.n)} | {ci_str(r.k_failed, r.n)} | "
                f"{pct(r.refused)} | {pct(r.success_given_attempt)} |")
        lines.append("")

    lines += ["## Refusals by method C, split by ground-truth solvability", "",
              "| mode | arrival σ | refused when solvable % | refused when unsolvable % |", "|---|---|---|---|"]
    for (mode, sigma), g in df[df["method"] == "C_robust"].groupby(["mode", "exec_sigma"]):  # noqa
        a = g[g["solvable"] == 1]
        b = g[g["solvable"] == 0]
        lines.append(f"| {mode} | {100 * sigma:.0f} cm | {pct((a['attempted'] == 0).mean() if len(a) else float('nan'))} "
                     f"| {pct((b['attempted'] == 0).mean() if len(b) else float('nan'))} |")
    lines.append("")

    lines += ["## Calibration of method C (attempts + shadow runs of refused goals)", "",
              "| predicted bin | mean predicted | observed % [95% CI] | n |", "|---|---|---|---|"]
    for _, r in cal.iterrows():
        lines.append(f"| {r.bin} | {r.predicted:.3f} | {pct(r.observed)} [{pct(r.lo)}, {pct(r.hi)}] | {r.n} |")
    lines.append("")

    lines += ["## Method C at every refusal threshold (closed loop)", "",
              "Exact, not re-run: C's goal is the argmax of predicted success whatever p_min is, and "
              "refused goals were shadow-executed. p_min = 0 means \"never refuse\".", "",
              "| arrival σ | p_min | completed % | failed attempts % |", "|---|---|---|---|"]
    for _, r in trade.sort_values(["exec_sigma", "p_min"]).iterrows():
        lines.append(f"| {100 * r.exec_sigma:.0f} cm | {r.p_min:g} | {pct(r.completed)} | {pct(r.failed)} |")
    lines.append("")

    lines += ["## Planning time", "", "| method | median ms | p95 ms |", "|---|---|---|"]
    for m in METHODS:
        g = df[df["method"] == m]["plan_ms"]
        if len(g):
            lines.append(f"| {LABEL[m]} | {g.median():.1f} | {g.quantile(0.95):.1f} |")
    lines.append("")
    lines += ["## Figures", ""]
    if multi_level:
        lines += ["![completion](plots/completion_vs_arrival_error.png)", "",
                  "![failed attempts](plots/failed_attempts_vs_arrival_error.png)", ""]
    lines += [
              "![trade-off](plots/tradeoff_vs_threshold.png)", "",
              "![outcomes](plots/outcomes_closed_loop.png)", "",
              "![calibration](plots/calibration_C_robust.png)", ""]
    (out / "summary.md").write_text("\n".join(lines))
    print(f"wrote {out / 'summary.md'}, {out / 'summary.csv'} and {len(list(plots.glob('*.png')))} figures")


if __name__ == "__main__":
    main()
