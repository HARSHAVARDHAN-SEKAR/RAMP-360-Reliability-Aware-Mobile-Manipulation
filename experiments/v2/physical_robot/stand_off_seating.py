# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Experimental stationary load transfer from a nominal sub-mm clearance."""
import math
from support_touchdown import arm_at_rest

STAND_OFF_M=.00025
MIN_CLEARANCE_M=.00010
MAX_CLEARANCE_M=.00040
MAX_ARM_DRIFT_RAD=.0001

def config(profile='original'):
    if profile=='original':
        nominal,minimum,maximum=STAND_OFF_M,MIN_CLEARANCE_M,MAX_CLEARANCE_M
    elif profile=='tight':
        nominal,minimum,maximum=.00010,.00004,.00016
    else:
        raise ValueError('Unknown stand-off profile')
    return dict(nominal_stand_off_m=nominal,
                min_proxy_clearance_m=minimum,
                max_endpoint_proxy_clearance_m=maximum,
                max_stationary_arm_drift_rad=MAX_ARM_DRIFT_RAD,
                early_support_policy='abort',
                first_support_phase='seat')

def check_clearance(clearance,terminal=False,profile='original'):
    cfg=config(profile)
    if (not math.isfinite(clearance) or clearance<cfg['min_proxy_clearance_m'] or
            (terminal and clearance>cfg['max_endpoint_proxy_clearance_m'])):
        raise RuntimeError('Stand-off nominal proxy clearance outside required range')
    return clearance

def stand_off_at_rest(positions,velocities,reference=None):
    return arm_at_rest(positions,velocities,reference) and (
        reference is None or
        max(abs(a-b) for a,b in zip(positions,reference))<=MAX_ARM_DRIFT_RAD)
