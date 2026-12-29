# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Bounded synchronization of stationary-open feedback; no ROS commands."""
import math

OPEN_RETRY_WALL_S=.10
OPEN_RETRY_SIM_S=.05
OPEN_RETRY_CALLBACKS=64
INITIAL_RETRY_WALL_S=.6
INITIAL_RETRY_SIM_S=.35
INITIAL_RETRY_CALLBACKS=512
STARTUP_STABLE_SIM_S=.5
STARTUP_STABLE_WALL_S=.5


class FeedbackStampSkew(RuntimeError):
    def __init__(self,snapshot):
        super().__init__('Stale simulated feedback stamps')
        self.snapshot=snapshot


def check_feedback_stamps(clock,joint,base):
    """Apply the existing clock/joint/base stamp tolerances, in seconds."""
    joint_age=clock-joint
    base_age=clock-base
    snapshot=dict(clock_sim_s=clock,joint_stamp_s=joint,base_stamp_s=base,
                  joint_age_sim_s=joint_age,base_age_sim_s=base_age)
    snapshot['joint_within_limit']=(math.isfinite(joint_age) and -.05<=joint_age<=.10)
    snapshot['base_within_limit']=(math.isfinite(base_age) and abs(base_age)<=.2)
    if not (snapshot['joint_within_limit'] and snapshot['base_within_limit']):
        raise FeedbackStampSkew({k:(None if isinstance(v,float) and not math.isfinite(v) else v)
                                 for k,v in snapshot.items()})
    return snapshot


def recover_open_feedback(first,feedback,spin,sim_now,wall_now, *,
                          initial_uncommanded=False):
    """Retry a transient stamp mismatch without sending any command.

    Caller must restrict this to stationary initial opening, not loaded motion.
    Non-stamp faults propagate immediately. Bounds apply in wall and sim time
    as well as callback count; the original stamp tolerances remain unchanged.
    """
    wall_budget=INITIAL_RETRY_WALL_S if initial_uncommanded else OPEN_RETRY_WALL_S
    sim_budget=INITIAL_RETRY_SIM_S if initial_uncommanded else OPEN_RETRY_SIM_S
    callback_budget=INITIAL_RETRY_CALLBACKS if initial_uncommanded else OPEN_RETRY_CALLBACKS
    wall_start=wall_now()
    sim_start=sim_now()
    last=first
    def in_budget():
        return (0<=wall_now()-wall_start<=wall_budget and
                0<=sim_now()-sim_start<=sim_budget)
    for count in range(1,callback_budget+1):
        if not in_budget(): break
        spin()
        if not in_budget(): break
        try:
            result=feedback()
        except FeedbackStampSkew as exc:
            last=exc
            continue
        if not in_budget(): break
        return result,count
    raise last


class StartupFeedbackGate:
    """Before any effort command, require a sustained advancing aligned stream.

    Caller resets the gate on any feedback or interface failure. Existing
    stamp tolerances and commanded-motion recovery bounds are unchanged.
    """
    def __init__(self):
        self.first=None
        self.previous=None
        self.resets=0

    def reset(self):
        if self.first is not None:
            self.resets+=1
        self.first=self.previous=None

    def update(self,clock,joint,base,wall):
        try:
            check_feedback_stamps(clock,joint,base)
        except FeedbackStampSkew:
            self.reset()
            return False
        if not math.isfinite(wall):
            self.reset()
            return False
        values=(clock,joint,base,wall)
        if self.previous is not None and any(a<b for a,b in zip(values,self.previous)):
            self.reset()
        if self.first is None:
            self.first=values
        self.previous=values
        return (clock-self.first[0]>=STARTUP_STABLE_SIM_S and
                joint-self.first[1]>=.25 and base-self.first[2]>=.25 and
                wall-self.first[3]>=STARTUP_STABLE_WALL_S)

    def report(self):
        return {'passed':False,'required_sim_s':STARTUP_STABLE_SIM_S,
                'required_wall_s':STARTUP_STABLE_WALL_S,'resets':self.resets}
