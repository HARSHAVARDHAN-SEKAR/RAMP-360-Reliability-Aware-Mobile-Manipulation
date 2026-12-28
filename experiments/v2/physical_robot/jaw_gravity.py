# Copyright 2026 Harshavardhan Coimbatore Sekar
# SPDX-License-Identifier: Apache-2.0
"""Nominal level-base gravity feedforward for the physical finger joints."""
import math
import xml.etree.ElementTree as ET
import numpy as np
from probe import BoundedPI


def rotation(axis, angle):
    a=np.asarray(axis,dtype=float)
    norm=np.linalg.norm(a)
    if not math.isfinite(norm) or norm<1e-12 or not math.isfinite(angle):
        raise ValueError('Invalid rotation')
    x,y,z=a/norm
    K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+math.sin(angle)*K+(1-math.cos(angle))*(K@K)


def origin_rotation(joint):
    elem=joint.find('origin')
    r,p,y=map(float,elem.get('rpy','0 0 0').split() if elem is not None else (0,0,0))
    return rotation([0,0,1],y)@rotation([0,1,0],p)@rotation([1,0,0],r)


class FingerGravity:
    def __init__(self, urdf, names, base='base_footprint'):
        root=ET.parse(urdf).getroot()
        by_child={j.find('child').get('link'):j for j in root.findall('joint')}
        by_name={j.get('name'):j for j in root.findall('joint')}
        self.models=[]
        for name in names:
            j=by_name[name]
            if j.get('type')!='prismatic': raise ValueError('Expected prismatic finger')
            child=j.find('child').get('link')
            mass=float(root.find(f"link[@name='{child}']/inertial/mass").get('value'))
            if not math.isfinite(mass) or not 0<mass<=.2: raise ValueError('Unexpected finger mass')
            chain=[]; seen=set(); link=child
            while link!=base:
                if link in seen or link not in by_child: raise ValueError('Missing/cyclic base-to-finger chain')
                seen.add(link); k=by_child[link]; kind=k.get('type')
                if kind not in ('fixed','revolute','continuous','prismatic'): raise ValueError('Unsupported joint type')
                ax=k.find('axis'); a=np.array(list(map(float,ax.get('xyz','1 0 0').split() if ax is not None else (1,0,0))))
                norm=np.linalg.norm(a)
                if not math.isfinite(norm) or norm<1e-12: raise ValueError('Invalid joint axis')
                chain.append((k.get('name'),kind,origin_rotation(k),a/norm)); link=k.find('parent').get('link')
            self.models.append((mass,list(reversed(chain))))
    def efforts(self, state):
        out=[]
        for mass,chain in self.models:
            R=np.eye(3)
            for name,kind,origin,axis in chain:
                R=R@origin
                if kind in ('revolute','continuous'): R=R@rotation(axis,state[name][0])
            # Gravity is -Z in the nominal level base; positive command balances it.
            out.append(float(mass*9.81*(R@chain[-1][3])[2]))
        return out


class GravityPI(BoundedPI):
    def step(self,target,q,v,dt,bias=0.):
        if not all(math.isfinite(x) for x in (target,q,v,dt,bias)) or not 0<=dt<=.10 or abs(bias)>self.cap:
            raise ValueError('Invalid feedback or gravity bias')
        error=target-q; bound=min(1.5,self.cap)
        candidate=max(-bound,min(bound,self.integral_n+self.ki*error*dt))
        raw=bias+self.kp*error+candidate-self.kd*v
        if not ((raw>self.cap and error>0) or (raw<-self.cap and error<0)):
            self.integral_n=candidate
        return max(-self.cap,min(self.cap,bias+self.kp*error+self.integral_n-self.kd*v))
