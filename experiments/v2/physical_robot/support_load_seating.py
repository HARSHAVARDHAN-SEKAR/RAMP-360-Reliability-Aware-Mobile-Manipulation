# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Simulation-only, stationary, closed-finger load transfer.

All loads are reported Gazebo target/counter body wrenches. A stationary
resting-box check is mandatory before using them in control. No object GT.
"""
import math
from grasp_preload import validate_preload

STOP_WEIGHT_FRACTION=.20
MIN_SEAT_N=.80
SEAT_RATE_N_S=.75
SEAT_TIMEOUT_SIM_S=4.5
LOAD_MIN_FRACTION=.80
LOAD_MAX_FRACTION=1.30
LOAD_OVERLOAD_FRACTION=2.5
LOAD_STABLE_SIM_S=.20
LOAD_GAP_SIM_S=.04
RELEASE_MIN_FRACTION=.60
CLOSE_N=3.0
CENTER_CAP_N=.5


def config(nominal_closing_n=CLOSE_N):
    nominal=validate_preload(nominal_closing_n)
    # Preserve the same remaining settling allowance at the minimum squeeze.
    timeout=SEAT_TIMEOUT_SIM_S+(nominal-CLOSE_N)/SEAT_RATE_N_S
    cfg=dict(stop_weight_fraction=STOP_WEIGHT_FRACTION,
                min_seating_mean_closing_n=MIN_SEAT_N,seating_rate_n_s=SEAT_RATE_N_S,
                seating_timeout_sim_s=timeout,stable_load_min_fraction=LOAD_MIN_FRACTION,
                stable_load_max_fraction=LOAD_MAX_FRACTION,overload_fraction=LOAD_OVERLOAD_FRACTION,
                stable_load_sim_s=LOAD_STABLE_SIM_S,load_max_gap_sim_s=LOAD_GAP_SIM_S,
                release_min_fraction=RELEASE_MIN_FRACTION)
    if nominal!=CLOSE_N: cfg['starting_mean_closing_n']=nominal
    return cfg



def fresh_load(sim,stamp,z):
    return (stamp is not None and z is not None and all(map(math.isfinite,(sim,stamp,z)))
            and 0<=sim-stamp<=LOAD_GAP_SIM_S+1e-12)


def supporting_stop(sim,stamp,z,weight):
    return fresh_load(sim,stamp,z) and z>=STOP_WEIGHT_FRACTION*weight


def seat_efforts(mean,correction,nominal_closing_n=CLOSE_N):
    """Both fingers remain closing; no command exceeds existing cap."""
    nominal=validate_preload(nominal_closing_n)
    if not all(map(math.isfinite,(mean,correction))) or not MIN_SEAT_N<=mean<=nominal:
        raise ValueError('Invalid seating mean or correction')
    cap=min(CENTER_CAP_N,mean-.2)
    d=max(-cap,min(cap,correction))
    return [-mean+d,-mean-d],d


class LoadSeating:
    def __init__(self,sim,weight,nominal_closing_n=CLOSE_N):
        if not math.isfinite(sim+weight) or weight<=0:
            raise ValueError('Invalid initial seating parameters')
        self.start=self.prev=sim
        self.weight=weight
        self.nominal=validate_preload(nominal_closing_n)
        self.timeout=config(self.nominal)['seating_timeout_sim_s']
        self.mean=self.nominal
        self.first=self.last=None
        self.samples=0
        self.verified=False
        self.verified_sim_s=None
        self.min_mean=self.nominal
        self.max_z=None
        self.last_z=None

    def reset(self):
        self.first=self.last=None
        self.samples=0

    def update(self,sim,stamp,z):
        """Reduce squeeze only after arm rest and known contact, gated upstream.

        In-band positive load freezes squeeze while distinct observations
        confirm stability. Missing support is allowed only during bounded
        seating with closed jaws; the caller checks bilateral hold and rest.
        """
        dt=sim-self.prev
        if not math.isfinite(dt) or dt<0 or dt>.10+1e-12:
            raise RuntimeError('Invalid seating feedback interval')
        if sim-self.start>self.timeout and not self.verified:
            raise RuntimeError('Load transfer did not establish sustained support')
        self.prev=sim
        valid=fresh_load(sim,stamp,z)
        self.last_z=z if valid else None
        if valid:
            self.max_z=z if self.max_z is None else max(self.max_z,z)
            if z>LOAD_OVERLOAD_FRACTION*self.weight:
                raise RuntimeError('Excessive stationary support reaction during seating')
        in_band=valid and LOAD_MIN_FRACTION*self.weight<=z<=LOAD_MAX_FRACTION*self.weight
        if self.verified:
            if not in_band:
                raise RuntimeError('Verified seating load lost before release')
            return self.mean
        if in_band:
            if self.first is None or stamp<self.last or stamp-self.last>LOAD_GAP_SIM_S+1e-12:
                self.first=self.last=stamp; self.samples=1
            elif stamp>self.last:
                self.last=stamp; self.samples+=1
            if self.last-self.first+1e-12>=LOAD_STABLE_SIM_S and self.samples>=3:
                self.verified=True
                self.verified_sim_s=sim
        else:
            self.reset()
            # Do not reduce squeeze against a compressed or overloaded support.
            if not valid or z<LOAD_MIN_FRACTION*self.weight:
                self.mean=max(MIN_SEAT_N,self.mean-SEAT_RATE_N_S*dt)
                self.min_mean=min(self.min_mean,self.mean)
        return self.mean

    def report(self):
        return {**config(self.nominal),'weight_n':self.weight,'started_sim_s':self.start,
                'verified':self.verified,'verified_sim_s':self.verified_sim_s,
                'min_mean_closing_n':self.min_mean,'final_mean_closing_n':self.mean,
                'max_stationary_reported_z_n':self.max_z,'last_reported_z_n':self.last_z,
                'stable_load_span_sim_s':self.last-self.first if self.first is not None else 0.,
                'stable_load_observations':self.samples}
