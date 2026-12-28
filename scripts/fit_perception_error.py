#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Fit the wrist-camera detector's error model and the closed-loop grasp error from missions.

    python3 scripts/fit_perception_error.py results/gazebo/gazebo_trials.csv [more.csv ...]

Uses the supervisor's mission rows (Gazebo ground truth, complete views only):
  det_err_xy   detector error relative to the base      -> box_detector.yaml sigma_xy
  det_err_z    height error                              -> sigma_z
  det_err_yaw  yaw error (modulo 90 deg)                 -> sigma_yaw
  grasp_err_xy TCP vs box at the grasp: detector + arm   -> ramp_core.yaml noise.rel_sigma

A radial error r of an isotropic 2-D Gaussian with per-axis sigma has E[r^2] = 2 sigma^2, so the
per-axis sigma is RMS(r) / sqrt(2).
"""
import argparse
import math

import numpy as np
import pandas as pd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    args = ap.parse_args()
    df = pd.concat([pd.read_csv(p) for p in args.csv], ignore_index=True)
    d = df[(df["det_ok"] == 1) & (df["det_partial"] == 0) & (df["det_err_xy"] >= 0)]
    # Grasps from a complete detection, excluding missions where an injected fault was left
    # unhandled on purpose (recovery:=none with a fault): those misses measure the fault.
    handled = (df.get("fault", "none") == "none") | (df.get("recovery", "none") != "none")
    g = df[(df["grasp_err_xy"] >= 0) & (df["det_ok"] == 1) & (df["det_partial"] == 0)
           & (df["det_used_prior"] == 0) & handled]
    if d.empty:
        raise SystemExit("no complete detections with ground truth")
    s_xy = math.sqrt(np.mean(d["det_err_xy"] ** 2) / 2)
    s_z = math.sqrt(np.mean(d["det_err_z"] ** 2))
    s_yaw = math.sqrt(np.mean(d["det_err_yaw"] ** 2))
    print(f"detector: {len(d)} complete views")
    print(f"  radial error  median {1000 * d['det_err_xy'].median():.1f} mm, "
          f"95th pct {1000 * d['det_err_xy'].quantile(0.95):.1f} mm  -> sigma_xy {1000 * s_xy:.1f} mm per axis")
    print(f"  height error  RMS {1000 * s_z:.1f} mm;  yaw error RMS {math.degrees(s_yaw):.1f} deg")
    print(f"  in the map frame (includes AMCL): median {100 * d['det_err_map_xy'].median():.1f} cm")
    out = ["", "# ramp_perception/config/box_detector.yaml",
           f"    sigma_xy: {max(s_xy, 0.002):.4f}", f"    sigma_z: {max(s_z, 0.002):.4f}",
           f"    sigma_yaw: {max(s_yaw, 0.01):.3f}"]
    if len(g):
        rel = math.sqrt(np.mean(g["grasp_err_xy"] ** 2) / 2)
        print(f"grasp: {len(g)} descents, TCP-to-box median {1000 * g['grasp_err_xy'].median():.1f} mm, "
              f"max {1000 * g['grasp_err_xy'].max():.1f} mm -> rel_sigma {1000 * rel:.1f} mm per axis")
        out += ["", "# ramp_core.yaml, noise: (re-perception + arm execution, closed loop)",
                f"  rel_sigma: {rel:.4f}"]
    print("\n".join(out))


if __name__ == "__main__":
    main()
