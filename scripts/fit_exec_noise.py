#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Fit the planner's arrival-error model to what Nav2 really did.

    python3 scripts/fit_exec_noise.py ~/ramp_results/goal_error.csv [more.csv ...]
    python3 scripts/fit_exec_noise.py results/gazebo/arrivals.csv      # mission arrivals

Accepts the goal_error_study CSV and the supervisor's arrivals CSV (every Nav2 arrival of
every mission: goal_*, reached_* = ground truth, believed_* = AMCL, from_* = drive start).

Errors are expressed in the GOAL frame (x = along the goal heading), which is how
ramp_core composes them (goal (+) error).  The model is bias + zero-mean Gaussian, so the
fit reports the mean (bias) and the standard deviation AROUND it.  Prints a YAML snippet for
the `noise:` section of ramp_core.yaml and a level to add to experiments/benchmark.yaml.
"""
import argparse
import math

import numpy as np
import pandas as pd


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--start", help="x,y of the scenario start (only for CSVs without from_x/from_y)")
    args = ap.parse_args()
    frames = []
    for p in args.csv:
        d = pd.read_csv(p)
        if "reached_x" in d:   # supervisor arrivals.csv -> study column names
            d = d.rename(columns={f"reached_{k}": f"true_{k}" for k in ("x", "y", "yaw")})
            d = d.rename(columns={f"believed_{k}": f"amcl_{k}" for k in ("x", "y", "yaw")})
            d["result"] = "succeeded"
        if "from_x" not in d or d["from_x"].isna().all():
            # Older study files: the robot came from the previous arrival (first goal: start).
            prev = d[["true_x", "true_y"]].shift(1)
            if args.start:
                sx, sy = (float(v) for v in args.start.split(","))
                prev.iloc[0] = [sx, sy]
            d["from_x"], d["from_y"] = prev["true_x"], prev["true_y"]
        frames.append(d)
    df = pd.concat(frames, ignore_index=True)
    n_all = len(df)
    df = df[(df["result"] == "succeeded") & df["true_x"].notna() & df["from_x"].notna()]
    if df.empty:
        raise SystemExit("no successful goals with ground truth in the input")

    dx, dy = df["true_x"] - df["goal_x"], df["true_y"] - df["goal_y"]
    app = np.arctan2(df["goal_y"] - df["from_y"], df["goal_x"] - df["from_x"])
    along_app = np.cos(app) * dx + np.sin(app) * dy
    b_app = float(along_app.mean())
    # Residual after removing the approach bias, in the goal frame.
    rx, ry = dx - b_app * np.cos(app), dy - b_app * np.sin(app)
    c, s = np.cos(df["goal_yaw"]), np.sin(df["goal_yaw"])
    ex, ey = c * rx + s * ry, -s * rx + c * ry
    eth = wrap(df["true_yaw"] - df["goal_yaw"])
    sig_xy = math.sqrt((float(ex.var(ddof=1)) + float(ey.var(ddof=1))) / 2)
    b_th, sig_th = float(eth.mean()), float(eth.std(ddof=1))
    loc_xy = np.hypot(df["amcl_x"] - df["true_x"], df["amcl_y"] - df["true_y"])
    loc_yaw = wrap(df["amcl_yaw"] - df["true_yaw"])
    r = np.hypot(dx, dy)

    print(f"{len(df)} of {n_all} goals succeeded and have ground truth")
    print(f"along the APPROACH direction: mean {100 * b_app:+.1f} cm, stopped short in "
          f"{100 * (along_app < 0).mean():.0f} % of arrivals")
    print(f"residual spread (goal frame): along {100 * ex.std(ddof=1):.1f} cm, sideways "
          f"{100 * ey.std(ddof=1):.1f} cm; heading bias {math.degrees(b_th):+.1f} deg, SD "
          f"{math.degrees(sig_th):.1f} deg")
    print(f"radial error: median {100 * np.median(r):.1f} cm, p95 {100 * np.percentile(r, 95):.1f} cm,"
          f" max {100 * r.max():.1f} cm")
    print(f"localisation error at arrival: median {100 * np.median(loc_xy):.1f} cm,"
          f" heading RMS {math.degrees(np.sqrt(np.mean(loc_yaw ** 2))):.1f} deg")
    print()
    print("# --- paste into src/ramp_core/config/ramp_core.yaml, section noise: ---")
    print(f"  exec_sigma_xy: {sig_xy:.3f}")
    print(f"  exec_sigma_yaw: {sig_th:.3f}")
    print(f"  exec_bias_approach: {b_app:.3f}")
    print(f"  exec_bias_yaw: {b_th:.3f}")
    print(f"  loc_sigma_xy: {float(np.sqrt(np.mean(loc_xy ** 2) / 2)):.3f}")
    print(f"  loc_sigma_yaw: {float(np.sqrt(np.mean(loc_yaw ** 2))):.3f}")
    print()
    print("# --- add to experiments/benchmark.yaml, levels: ---")
    print(f"  - {{name: measured, exec_sigma_xy: {sig_xy:.3f}, exec_sigma_yaw: {sig_th:.3f}, "
          f"exec_bias_approach: {b_app:.3f}, exec_bias_yaw: {b_th:.3f}}}")


if __name__ == "__main__":
    main()
