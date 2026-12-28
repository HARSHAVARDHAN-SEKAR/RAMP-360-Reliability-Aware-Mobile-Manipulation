#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Check that the URDF and the planner's internal model describe the same robot.

The base-placement planner (ramp_core) uses its own DH kinematics plus a mount transform
and TCP offset from ramp_core.yaml.  MoveIt and Gazebo use the URDF.  If the two drift
apart, the planner reasons about a robot that does not exist.  This script:

  1. walks the URDF chain base_footprint -> tcp_link for random joint values, and
  2. computes the same TCP pose from the DH parameters + ramp_core.yaml,
  3. reports the largest position / tool-axis / tool-x-axis discrepancy, and
  4. does the same for the wrist camera (URDF wrist_camera_link vs ramp_core's look model:
     camera_forward along tool x, camera_behind_tcp along tool z).  The tool x axis and the
     camera matter for look poses: the planner turns the camera offset with the gripper yaw.

    xacro src/ramp_description/urdf/ramp.urdf.xacro > /tmp/ramp.urdf
    python3 scripts/check_model_consistency.py /tmp/ramp.urdf src/ramp_core/config/ramp_core.yaml

Exit status 1 if the discrepancy exceeds 1 mm / 0.1 deg.
"""
from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ARM_JOINTS = ["ur_shoulder_pan_joint", "ur_shoulder_lift_joint", "ur_elbow_joint",
              "ur_wrist_1_joint", "ur_wrist_2_joint", "ur_wrist_3_joint"]
# UR5e DH (same numbers as ramp_core/src/ur_kinematics.cpp)
DH_D = [0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996]
DH_A = [0.0, -0.425, -0.3922, 0.0, 0.0, 0.0]
DH_ALPHA = [math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0]


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, a):
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def T(R=np.eye(3), p=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def urdf_chain(path, root, tip):
    joints = {}
    for j in ET.parse(path).getroot().findall("joint"):
        child = j.find("child").get("link")
        joints[child] = j
    chain = []
    link = tip
    while link != root:
        j = joints[link]
        chain.append(j)
        link = j.find("parent").get("link")
    return list(reversed(chain))


def urdf_fk(chain, q):
    M = np.eye(4)
    for j in chain:
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else [0, 0, 0])]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else [0, 0, 0])]
        M = M @ T(rpy_to_R(*rpy), xyz)
        name = j.get("name")
        if j.get("type") in ("revolute", "continuous") and name in q:
            ax = j.find("axis")
            axis = [float(v) for v in ax.get("xyz").split()] if ax is not None else [1, 0, 0]
            M = M @ T(axis_angle(axis, q[name]))
    return M


def dh(theta, d, a, alpha):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d], [0, 0, 0, 1]])


def core_fk(cfg, qs):
    r = cfg["robot"]
    mount = T(axis_angle([0, 0, 1], r["arm_mount_yaw"]), r["arm_mount"])
    M = mount
    for i in range(6):
        M = M @ dh(qs[i], DH_D[i], DH_A[i], DH_ALPHA[i])
    return M @ T(p=(0, 0, r["tcp_offset"]))


# Same numbers as ramp_core LookParams (include/ramp_core/grasp_check.hpp).
CAMERA_FORWARD = 0.055
CAMERA_BEHIND_TCP = 0.125


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("core_yaml")
    ap.add_argument("--samples", type=int, default=500)
    args = ap.parse_args()
    cfg = yaml.safe_load(open(args.core_yaml))
    chain = urdf_chain(args.urdf, "base_footprint", "tcp_link")
    cam_chain = urdf_chain(args.urdf, "base_footprint", "wrist_camera_link")
    rng = np.random.default_rng(0)
    worst_p = worst_z = worst_x = worst_cam = 0.0
    for _ in range(args.samples):
        qs = rng.uniform(-math.pi, math.pi, 6)
        A = urdf_fk(chain, dict(zip(ARM_JOINTS, qs)))
        B = core_fk(cfg, qs)
        worst_p = max(worst_p, float(np.linalg.norm(A[:3, 3] - B[:3, 3])))
        cosang = float(np.clip(A[:3, 2] @ B[:3, 2], -1, 1))
        worst_z = max(worst_z, math.degrees(math.acos(cosang)))
        cosx = float(np.clip(A[:3, 0] @ B[:3, 0], -1, 1))
        worst_x = max(worst_x, math.degrees(math.acos(cosx)))
        C = urdf_fk(cam_chain, dict(zip(ARM_JOINTS, qs)))
        cam_core = B @ np.array([CAMERA_FORWARD, 0.0, -CAMERA_BEHIND_TCP, 1.0])
        worst_cam = max(worst_cam, float(np.linalg.norm(C[:3, 3] - cam_core[:3])))
    print(f"URDF vs ramp_core over {args.samples} random configurations:")
    print(f"  max TCP position difference : {1000 * worst_p:.4f} mm")
    print(f"  max tool-axis difference    : {worst_z:.4f} deg")
    print(f"  max tool x-axis difference  : {worst_x:.4f} deg")
    print(f"  max camera position diff.   : {1000 * worst_cam:.4f} mm")
    ok = worst_p < 1e-3 and worst_z < 0.1 and worst_x < 0.1 and worst_cam < 1e-3
    print("  CONSISTENT" if ok else "  MISMATCH - fix ramp_core.yaml or the xacro")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
