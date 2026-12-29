# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Simulation-only placement contact: exact pair, fresh receipt, no GT control."""
import math
import xml.etree.ElementTree as ET

SUPPORT_TOPIC='/ramp/placement/support_contact'
SUPPORT_COLLISION='scene::counter::c'
PAYLOAD_COLLISION='target_box::link::c'
SUPPORT_CONFIG={'topic':SUPPORT_TOPIC,'support_collision':SUPPORT_COLLISION,
                'payload_collision':PAYLOAD_COLLISION}
CONTACT_AGE_S=.10
CONTACT_WALL_AGE_S=.5
SETTLED_S=.10
CONFIRM_DURATION_S=.10
CONFIRM_MAX_GAP_S=.04
CONFIRM_MIN_MESSAGES=3


def configure_sensor(world, bridge):
    """Instrument the actual counter collision without changing its dynamics."""
    scene=world.find("./world/model[@name='scene']")
    box=world.find("./world/model[@name='target_box']")
    link=None if scene is None else scene.find("link[@name='counter']")
    payload=None if box is None else box.find("link[@name='link']/collision[@name='c']")
    if (link is None or link.find("collision[@name='c']/geometry/box") is None
            or payload is None or payload.find('geometry/box') is None):
        raise ValueError('Expected scene::counter::c and target_box::link::c box collisions')
    if link.find("sensor[@name='placement_contact']") is not None or any(
            x.get('ros_topic_name')==SUPPORT_TOPIC or x.get('gz_topic_name')==SUPPORT_TOPIC
            for x in bridge):
        raise ValueError('Duplicate support contact instrumentation')
    s=ET.SubElement(link,'sensor',name='placement_contact',type='contact')
    ET.SubElement(s,'always_on').text='true'
    ET.SubElement(s,'update_rate').text='100'
    c=ET.SubElement(s,'contact')
    ET.SubElement(c,'collision').text='c'
    ET.SubElement(c,'topic').text=SUPPORT_TOPIC
    bridge.append({'ros_topic_name':SUPPORT_TOPIC,'gz_topic_name':SUPPORT_TOPIC,
                   'ros_type_name':'ros_gz_interfaces/msg/Contacts',
                   'gz_type_name':'gz.msgs.Contacts','direction':'GZ_TO_ROS'})


def _matches(name, expected):
    parts=tuple(name.replace('::','/').split('/'))
    suffix=tuple(expected.split('::'))
    return parts==suffix or parts==('ramp',)+suffix or parts==('world','ramp')+suffix


def is_support_pair(a,b):
    return ((_matches(a,SUPPORT_COLLISION) and _matches(b,PAYLOAD_COLLISION))
            or (_matches(b,SUPPORT_COLLISION) and _matches(a,PAYLOAD_COLLISION)))


def validate_lower_scale(value,touchdown=False):
    value=float(value)
    if not math.isfinite(value) or not 4.<=value<=24.:
        raise ValueError('Lower time scale must be finite and between 4 and 24')
    if touchdown and value<12.:
        raise ValueError('Support touchdown requires a lower time scale >= 12')
    return value


class SupportContact:
    def __init__(self):
        self.messages=0
        self.hit_messages=0
        self.pairs=set()
        self.unexpected=False
        self.stamp=-math.inf
        self.wall=-math.inf
        self.hit=False

    def observe(self,pairs,sim,wall):
        self.messages+=1
        self.pairs.update(pairs)
        matches=[is_support_pair(a,b) for a,b in pairs]
        self.unexpected |= any(not matched for matched in matches)
        self.hit=any(matches)
        self.hit_messages+=int(self.hit)
        self.stamp=sim
        self.wall=wall

    def fresh_hit(self,sim,wall):
        return (self.hit and not self.unexpected and
                0<=sim-self.stamp<=CONTACT_AGE_S and
                0<=wall-self.wall<=CONTACT_WALL_AGE_S)

    def report(self):
        return {'messages':self.messages,'hit_messages':self.hit_messages,
                'observed_pairs':sorted(self.pairs),'unexpected_pair':self.unexpected}


def arm_at_rest(positions,velocities,reference=None):
    if (len(positions)!=6 or len(velocities)!=6 or
            not all(map(math.isfinite,(*positions,*velocities))) or
            max(map(abs,velocities))>.01):
        return False
    return (reference is None or
            (len(reference)==6 and all(map(math.isfinite,reference)) and
             max(abs(a-b) for a,b in zip(positions,reference))<=.002))


class TouchdownSettle:
    """Require fresh support and a stopped arm, not a trajectory time alone."""
    def __init__(self):
        self.start=None
        self.first_hits=None
        self.reference=None

    def update(self,sim,hit,hits,positions,velocities):
        settled=hit and arm_at_rest(positions,velocities)
        if not settled:
            self.start=self.first_hits=self.reference=None
            return False
        if self.start is None or max(abs(a-b) for a,b in zip(positions,self.reference))>.002:
            self.start=sim
            self.first_hits=hits
            self.reference=tuple(positions)
            return False
        return sim-self.start>=SETTLED_S and hits-self.first_hits>=2


class TouchdownConfirmation:
    """Reject brief contact bursts while following the original lower path.

    Times refer to the current simulated clock at contact receipt, not measured
    contact force. Count only new hits, and require a span of observed messages.
    No extra downward waypoint, new trajectory, or ground-truth control.
    """
    def __init__(self):
        self.first_contact=None
        self.start=None
        self.last=None
        self.hits=None
        self.messages=0
        self.episodes=0
        self.confirmed_sim_s=None
        self.max_span_s=0.

    def reset_episode(self):
        self.start=self.last=self.hits=None
        self.messages=0

    def update(self,sim,hit,hit_stamp,hit_count):
        if not (hit and math.isfinite(sim) and math.isfinite(hit_stamp) and
                0<=sim-hit_stamp<=CONFIRM_MAX_GAP_S):
            self.reset_episode()
            return False
        if self.first_contact is None:
            self.first_contact=hit_stamp
        if (self.start is None or hit_stamp<self.last or
                hit_stamp-self.last>CONFIRM_MAX_GAP_S or hit_count<self.hits):
            self.start=self.last=hit_stamp
            self.hits=hit_count
            self.messages=1
            self.episodes+=1
        elif hit_count>self.hits:
            self.last=hit_stamp
            self.hits=hit_count
            # One observation per callback/poll, not inferred hidden hits.
            self.messages+=1
        span=self.last-self.start
        self.max_span_s=max(self.max_span_s,span)
        if span+1e-12>=CONFIRM_DURATION_S and self.messages>=CONFIRM_MIN_MESSAGES:
            self.confirmed_sim_s=sim
            return True
        return False

    def report(self):
        return {'first_contact_sim_s':self.first_contact,
                'confirmed_sim_s':self.confirmed_sim_s,
                'episodes':self.episodes,'max_observed_contact_span_s':self.max_span_s,
                'required_span_s':CONFIRM_DURATION_S,'max_gap_s':CONFIRM_MAX_GAP_S,
                'min_observations':CONFIRM_MIN_MESSAGES}
