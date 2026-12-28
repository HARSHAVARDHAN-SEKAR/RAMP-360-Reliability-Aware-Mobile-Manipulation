#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Measure where Nav2 really stops.

Sends N goals drawn from the same distribution as the planner's candidates (rings around
random points on the counter, facing them +/- 60 deg, footprint clear of the furniture) and
logs, for each: the goal, the ground-truth pose reached, and AMCL's belief.

    ros2 launch ramp_bringup goal_error_study.launch.py scenario:=demo_open n_goals:=40
    python3 scripts/fit_exec_noise.py ~/ramp_results/goal_error_demo_open.csv

The fitted sigmas replace the assumed `noise.exec_*` values in ramp_core.yaml, so the robust
planner reasons with the arrival error this stack actually produces.

With return_to_start:=true (default) the robot drives back to the scenario start before
every goal, so each goal is approached the way a pick mission approaches it (one long drive
from the start).  The arrival error depends on the approach: Nav2's stateful goal checker
accepts the first pose inside its tolerance, so the robot stops short ALONG ITS APPROACH.
"""
from __future__ import annotations

import csv
import math
import os
import random
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformException, TransformListener

FOOT_HALF = (0.30 + 0.05, 0.25 + 0.05)   # footprint half-extents + admission margin
BASE_HEIGHT = 0.40


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def rect_overlaps_box(cx, cy, th, hl, hw, bmin, bmax) -> bool:
    u = (math.cos(th), math.sin(th))
    v = (-u[1], u[0])
    bc = ((bmin[0] + bmax[0]) / 2, (bmin[1] + bmax[1]) / 2)
    bh = ((bmax[0] - bmin[0]) / 2, (bmax[1] - bmin[1]) / 2)
    d = (bc[0] - cx, bc[1] - cy)
    for L in ((1, 0), (0, 1), u, v):
        r1 = hl * abs(u[0] * L[0] + u[1] * L[1]) + hw * abs(v[0] * L[0] + v[1] * L[1])
        r2 = bh[0] * abs(L[0]) + bh[1] * abs(L[1])
        if abs(d[0] * L[0] + d[1] * L[1]) > r1 + r2:
            return False
    return True


def admissible(sc, x, y, th) -> bool:
    hl, hw = FOOT_HALF
    for sx in (-1, 1):
        for sy in (-1, 1):
            px = x + math.cos(th) * sx * hl - math.sin(th) * sy * hw
            py = y + math.sin(th) * sx * hl + math.cos(th) * sy * hw
            if not (sc["bounds_min"][0] < px < sc["bounds_max"][0] and
                    sc["bounds_min"][1] < py < sc["bounds_max"][1]):
                return False
    for b in sc["boxes"]:
        if b["max"][2] <= 0.0 or b["min"][2] >= BASE_HEIGHT:
            continue
        if rect_overlaps_box(x, y, th, hl, hw, b["min"], b["max"]):
            return False
    return True


def sample_goals(sc, n, rng):
    counter = next(b for b in sc["boxes"] if b["name"] == "counter")
    goals = []
    while len(goals) < n:
        ox = rng.uniform(counter["min"][0] + 0.3, counter["max"][0] - 0.3)
        oy = counter["min"][1] + rng.uniform(0.08, 0.50)
        r = rng.uniform(0.45, 1.05)
        beta = rng.uniform(-math.pi, 0.0)            # in front of the counter
        x, y = ox + r * math.cos(beta), oy + r * math.sin(beta)
        th = wrap(math.atan2(oy - y, ox - x) + math.radians(rng.uniform(-60, 60)))
        if admissible(sc, x, y, th):
            goals.append((x, y, th))
    return goals


class Study:
    def __init__(self):
        self.nav = BasicNavigator()
        node = self.nav
        node.declare_parameter("scenario_file", "")
        node.declare_parameter("n_goals", 30)
        node.declare_parameter("seed", 1)
        node.declare_parameter("results_csv", "")
        node.declare_parameter("return_to_start", True)
        node.declare_parameter("ground_truth_relative", False)
        self.sc = yaml.safe_load(open(node.get_parameter("scenario_file").value))
        self.n = int(node.get_parameter("n_goals").value)
        self.return_to_start = bool(node.get_parameter("return_to_start").value)
        self.rng = random.Random(int(node.get_parameter("seed").value))
        out = node.get_parameter("results_csv").value or os.path.expanduser(
            "~/ramp_results/goal_error.csv")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        self.out = out
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, node, spin_thread=True)
        self.gt = None
        self.gt_relative = bool(node.get_parameter("ground_truth_relative").value)
        self.gt_checked = False
        self.gt_valid = False
        node.create_subscription(Odometry, "/ramp/ground_truth/odom", self.on_gt, 10)

    def on_gt(self, m: Odometry):
        p = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        s = self.sc["start"]
        if self.gt_relative:   # Gazebo Harmonic reports world poses; see the parameter
            c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
            p = (s["x"] + c * p[0] - sn * p[1], s["y"] + sn * p[0] + c * p[1], wrap(s["yaw"] + p[2]))
        if not self.gt_checked:
            # First message must match the spawn pose, otherwise another simulation is
            # publishing here (e.g. a Gazebo server that outlived an earlier launch).
            self.gt_checked = True
            self.gt_valid = math.hypot(p[0] - s["x"], p[1] - s["y"]) < 0.5
            if not self.gt_valid:
                self.nav.get_logger().error(
                    f"ground truth {p[:2]} does not match the spawn pose: is another simulation "
                    "running? Refusing to record.")
        self.gt = p if self.gt_valid else None

    def believed(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        except TransformException:
            return None

    def start_pose(self) -> PoseStamped:
        s = self.sc["start"]
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(s["x"]), float(s["y"])
        p.pose.orientation.z, p.pose.orientation.w = math.sin(s["yaw"] / 2), math.cos(s["yaw"] / 2)
        return p

    def go(self, pose: PoseStamped):
        self.nav.goToPose(pose)
        while not self.nav.isTaskComplete():
            time.sleep(0.1)
        return self.nav.getResult()

    def settle(self, seconds: float = 1.5):
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:   # keep callbacks flowing
            rclpy.spin_once(self.nav, timeout_sec=0.05)

    def run(self):
        t0 = time.monotonic()
        while not self.gt_checked and time.monotonic() - t0 < 30.0:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
        if not self.gt_valid:
            raise RuntimeError("no valid ground truth (see the error above)")
        # BasicNavigator publishes its own initial pose while waiting for AMCL, and that pose
        # defaults to the map origin - give it the real start pose first.
        self.nav.setInitialPose(self.start_pose())
        self.nav.waitUntilNav2Active(localizer="amcl")
        goals = sample_goals(self.sc, self.n, self.rng)
        new = not os.path.exists(self.out)
        with open(self.out, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["goal_x", "goal_y", "goal_yaw", "result", "nav_s",
                            "true_x", "true_y", "true_yaw", "amcl_x", "amcl_y", "amcl_yaw",
                            "from_x", "from_y"])
            for i, (x, y, th) in enumerate(goals):
                if self.return_to_start and i > 0:
                    self.go(self.start_pose())
                    self.settle()
                frm = self.gt
                ps = PoseStamped()
                ps.header.frame_id = "map"
                ps.header.stamp = self.nav.get_clock().now().to_msg()
                ps.pose.position.x, ps.pose.position.y = x, y
                ps.pose.orientation.z, ps.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
                t0 = time.monotonic()
                self.nav.goToPose(ps)
                while not self.nav.isTaskComplete():
                    time.sleep(0.1)
                res = self.nav.getResult()
                self.settle()
                gt, bel = self.gt, self.believed()
                ok = "succeeded" if res == TaskResult.SUCCEEDED else str(res)
                w.writerow([x, y, th, ok, round(time.monotonic() - t0, 2),
                            *(gt if gt else (float("nan"),) * 3),
                            *(bel if bel else (float("nan"),) * 3),
                            *(frm[:2] if frm else (float("nan"),) * 2)])
                f.flush()
                self.nav.get_logger().info(f"goal {i + 1}/{len(goals)}: {ok}")
        self.nav.get_logger().info(f"wrote {self.out}")


def main():
    # BasicNavigator spins its own node inside goToPose/isTaskComplete, so no executor here.
    rclpy.init()
    study = Study()
    try:
        study.run()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
