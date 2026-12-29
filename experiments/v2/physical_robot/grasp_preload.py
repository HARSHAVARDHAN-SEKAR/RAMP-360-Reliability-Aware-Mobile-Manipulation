# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Two fixed, simulation-only nominal closing-command profiles."""
BASELINE_CLOSING_N=3.0
HIGH_CLOSING_N=4.0
CLOSE_RATE_N_S=.75
PROFILE_NAME='higher_preload_4n'


def validate_preload(value):
    # No arbitrary escalation via CLI; keep old and new experiments distinct.
    value=float(value)
    if value not in (BASELINE_CLOSING_N,HIGH_CLOSING_N):
        raise ValueError('Only 3 N and 4 N simulation preload profiles are supported')
    return value


def close_ramp_duration(nominal):
    return validate_preload(nominal)/CLOSE_RATE_N_S


def profile():
    return {'name':PROFILE_NAME,'nominal_closing_n':HIGH_CLOSING_N,
            'baseline_closing_n':BASELINE_CLOSING_N,'closing_ramp_rate_n_s':CLOSE_RATE_N_S,
            'closing_ramp_duration_sim_s':close_ramp_duration(HIGH_CLOSING_N),
            'command_cap_n':HIGH_CLOSING_N+.5,
            'finger_contact_wrenches':'diagnostic_only'}
