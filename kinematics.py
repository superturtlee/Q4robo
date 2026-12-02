"""Dimensions and body/leg frames read from the supplied Arduino source snapshots.

No servo commands or hardware communication. Angles returned in radians.
"""
from pathlib import Path
import math
import json
import re
import numpy as np

ROOT=Path(__file__).resolve().parent
config=json.loads((ROOT/'parameters.json').read_text())
SOURCE=ROOT/config['dimension_source']
text=SOURCE.read_text()
L=np.array([float(v.strip()) for v in re.search(r'float\s+L\[3\]\s*=\s*\{([^}]+)\}',text).group(1).split(',')])
BODY_A=float(re.search(r'int\s+a\s*=\s*([\d.]+)',text).group(1))
BODY_B=float(re.search(r'int\s+b\s*=\s*([\d.]+)',text).group(1))
assert BODY_A==BODY_B, 'Four mirror axes require square hip-center layout.'
HALF_B=math.atan2(BODY_A,BODY_B)
HIP_CENTERS=np.array([[-BODY_B/2,BODY_A/2,0],[BODY_B/2,BODY_A/2,0],
                      [-BODY_B/2,-BODY_A/2,0],[BODY_B/2,-BODY_A/2,0]])
LEG_ANGLES=np.array([math.pi-HALF_B,HALF_B,math.pi+HALF_B,-HALF_B])
pose_text=(ROOT/config['pose_source']).read_text()
DEFAULT_TARGETS=np.array([[float(x.strip()) for x in re.search(r'float\s+Pi'+str(n)+r'\[3\]\s*=\s*\{([^}]+)\}',pose_text).group(1).split(',')] for n in range(1,5)])

def rotation(leg):
    a=LEG_ANGLES[leg-1];c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1.]])

def body_to_leg(leg,point):
    return rotation(leg).T@(np.asarray(point)-HIP_CENTERS[leg-1])

def leg_to_body(leg,point):
    return HIP_CENTERS[leg-1]+rotation(leg)@np.asarray(point)

def fk_local(q):
    q0,q1,q2=q
    radius=L[0]+L[1]*math.cos(q1)+L[2]*math.cos(q1+q2)
    return np.array([radius*math.cos(q0),radius*math.sin(q0),L[1]*math.sin(q1)+L[2]*math.sin(q1+q2)])

def ik_local(point):
    """The source's ud_temp=0 (alpha) branch, in a stable atan2 form."""
    x,y,z=point;r=math.hypot(x,y)-L[0]
    c=(r*r+z*z-L[1]**2-L[2]**2)/(2*L[1]*L[2])
    if abs(c)>1+1e-10:raise ValueError('Unreachable foot target')
    q2=-math.acos(max(-1,min(1,c)))
    q1=math.atan2(z,r)-math.atan2(L[2]*math.sin(q2),L[1]+L[2]*math.cos(q2))
    return np.array([math.atan2(y,x),q1,q2])

def pose(targets=None):
    targets=DEFAULT_TARGETS if targets is None else np.asarray(targets)
    q=np.array([ik_local(body_to_leg(i+1,target)) for i,target in enumerate(targets)])
    assert np.max(np.abs(q[:,0]))<1e-10, 'CAD currently supports symmetric zero-yaw reference poses.'
    assert np.max(np.abs(q-q[0]))<1e-10, 'CAD reference pose must remain fourfold symmetric.'
    return q
