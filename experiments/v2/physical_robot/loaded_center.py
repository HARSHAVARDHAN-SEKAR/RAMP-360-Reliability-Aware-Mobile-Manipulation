# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Simulation-only differential effort control; positive finger coordinates open."""
import math
from dataclasses import dataclass
from transfer_diagnostics import jaw_displacement
from grasp_preload import validate_preload

NOMINAL_EFFORT_N = 3.0
CENTER_KP = 150.0  # N/m
CENTER_KD = 1.0    # N s/m
CENTER_CAP_N = 0.5
MAX_CENTER_EFFORT_N = NOMINAL_EFFORT_N + CENTER_CAP_N


@dataclass(frozen=True)
class CenterProfile:
    kp_n_m: float
    kd_ns_m: float


# Preserve the original experiment. Low-bandwidth is an explicit opt-in
# for a growing oscillation observed at the nominal 50 Hz command rate.
CENTER_PROFILES = {
    'baseline': CenterProfile(CENTER_KP, CENTER_KD),
    'low-bandwidth': CenterProfile(40.0, 3.0),
}


def center_profile(name):
    try:
        return CENTER_PROFILES[name]
    except (KeyError, TypeError) as exc:
        raise ValueError('Unknown centre control profile') from exc


def center_active(enabled, phase):
    return enabled and phase in ('transport', 'lower')


def center_efforts(reference, current, velocities, profile='baseline', nominal_closing_n=NOMINAL_EFFORT_N):
    """Keep mean closing command at the fixed experimental preload.

    This is joint-position feedback, not measured force or payload pose feedback.
    Caller must independently check fresh bilateral contact and the displacement guard.
    """
    nominal = validate_preload(nominal_closing_n)
    d = jaw_displacement(reference, current)
    if len(velocities) != 2 or not all(map(math.isfinite, velocities)):
        raise ValueError('Invalid jaw velocity pair')
    c_dot = (velocities[1] - velocities[0]) / 2.0
    gains = center_profile(profile)
    raw = gains.kp_n_m * d['center_change_m'] + gains.kd_ns_m * c_dot
    if not math.isfinite(raw):
        raise ValueError('Nonfinite centre correction')
    delta = max(-CENTER_CAP_N, min(CENTER_CAP_N, raw))
    return [-nominal + delta, -nominal - delta], delta
