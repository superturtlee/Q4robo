"""Parametric, fourfold / four-mirror-axis quadruped reference CAD. Units: mm.
Run: .venv/bin/python build_model.py
Requires cadquery, trimesh, numpy. All hardware is simplified, unthreaded.
"""
from pathlib import Path
from collections import Counter
import csv
import json
import math
import numpy as np
import cadquery as cq
import trimesh
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
import kinematics as kin

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'exports'
OUT.mkdir(exist_ok=True)
P = json.loads((ROOT / 'parameters.json').read_text())
JOINT_ANGLES=kin.pose()
H=math.hypot(kin.BODY_A/2,kin.BODY_B/2)
S=H/108.0  # Estimated plate outline follows the measured hip centers.
P['upper_link_length']=float(kin.L[1])
P['lower_link_length']=float(kin.L[2])
P['upper_link_angle_deg']=math.degrees(JOINT_ANGLES[0,1])
P['lower_link_angle_deg']=math.degrees(sum(JOINT_ANGLES[0,1:]))
TOP = P['top_plate_z']
BOT = P['bottom_plate_z']
T = P['plate_thickness']
LT = P['link_plate_thickness']
A = (H+float(kin.L[0]),0.0)
def endpoint(p, length, angle):
    a = math.radians(angle)
    return p[0] + length * math.cos(a), p[1] + length * math.sin(a)
B = endpoint(A, P['upper_link_length'], P['upper_link_angle_deg'])
C = endpoint(B, P['lower_link_length'], P['lower_link_angle_deg'])

COLORS = {
    'plate': (0.67, 0.70, 0.73), 'black': (0.09, 0.11, 0.13),
    'servo': (0.19, 0.21, 0.24), 'silver': (0.78, 0.81, 0.84),
    'gold': (0.79, 0.60, 0.17), 'rubber': (0.56, 0.72, 0.28),
    'pcb': (0.06, 0.29, 0.24), 'blue': (0.10, 0.44, 0.66)
}
assembly = cq.Assembly(name='Q4_reference_quadruped_mm')
parts = []
def add(name, shape, material, group='chassis', kind=None):
    shape = shape.val() if isinstance(shape, cq.Workplane) else shape
    if group=='chassis':
        shape=shape.rotate((0,0,0),(0,0,1),45)
    if not shape.isValid():
        raise ValueError(f'Invalid BREP: {name}')
    assembly.add(shape, name=name, color=cq.Color(*COLORS[material]))
    parts.append(dict(name=name, shape=shape, material=material, group=group,
                      kind=kind or name, volume=shape.Volume()))

def box(x,y,z,dx,dy,dz, radius=0):
    w = cq.Workplane('XY').box(dx,dy,dz).translate((x,y,z))
    if radius:
        w = w.edges('|Z').fillet(radius)
    return w.val()

def cyl(r, length, p, axis=(0,0,1)):
    return cq.Solid.makeCylinder(r, length, cq.Vector(*p), cq.Vector(*axis))

def ring(r, bore, length, p, axis=(0,0,1)):
    return cyl(r,length,p,axis).cut(cyl(bore,length,p,axis))

def body_plate(z):
    def q(x,y): return (x*S,y*S)
    w = cq.Workplane('XY',origin=(0,0,z)).moveTo(*q(110,-23))
    w = (w.threePointArc(q(130,0),q(110,23))
         .threePointArc(q(57,57),q(23,110))
         .threePointArc(q(0,130),q(-23,110))
         .threePointArc(q(-57,57),q(-110,23))
         .threePointArc(q(-130,0),q(-110,-23))
         .threePointArc(q(-57,-57),q(-23,-110))
         .threePointArc(q(0,-130),q(23,-110))
         .threePointArc(q(57,-57),q(110,-23)).close().extrude(T))
    # Four identical cable slots, yaw-shaft holes, and spacer mounting holes.
    for a in range(0,360,90):
        cut = cq.Workplane('XY',origin=(0,0,z-1)).center(65*S,0).slot2D(34*S,5,90).extrude(T+2).val()
        w = w.cut(cut.rotate((0,0,0),(0,0,1),a))
        for x,y,r in [(H,0,6),(48*S,48*S,1.7),(48*S,-48*S,1.7),(83*S,16*S,1.7),(83*S,-16*S,1.7)]:
            w = w.cut(cyl(r,T+2,(x,y,z-1)).rotate((0,0,0),(0,0,1),a))
    return w.val()

def socket_head(p, axis=(0,0,1), r=3, h=2.4):
    # Simplified cylindrical socket, no modeled screw threads.
    return ring(r,1.2,h,p,axis)

def link_plate(p0,p1,r0,r1,y,slot=True):
    x0,z0=p0; x1,z1=p1
    dx,dz=x1-x0,z1-z0
    length=math.hypot(dx,dz)
    nx,nz=-dz/length,dx/length
    poly=[(x0+nx*r0,z0+nz*r0),(x1+nx*r1,z1+nz*r1),
          (x1-nx*r1,z1-nz*r1),(x0-nx*r0,z0-nz*r0)]
    wp=lambda: cq.Workplane('XZ',origin=(0,y+LT/2,0))
    w=wp().polyline(poly).close().extrude(LT)
    for x,z,r in [(x0,z0,r0),(x1,z1,r1)]:
        w=w.union(wp().center(x,z).circle(r).extrude(LT))
    for x,z in [p0,p1]:
        w=w.cut(cyl(3.2,LT+2,(x,y-LT/2-1,z),(0,1,0)))
    if slot:
        mx,mz=(x0+x1)/2,(z0+z1)/2
        w=w.cut(wp().center(mx,mz).slot2D(length*0.38,5,math.degrees(math.atan2(dz,dx))).extrude(LT))
    return w.val()

def tapered_shin(side, cover=False):
    # A short parallel root clears the knee servo. Flat tapered webs then
    # converge toward a single central pointed toe, not a transverse roller.
    angle=math.radians(P['lower_link_angle_deg'])
    nx,nz=-math.sin(angle),math.cos(angle)
    start=endpoint(B,20,P['lower_link_angle_deg'])
    end=endpoint(B,P['lower_link_length']-20,P['lower_link_angle_deg'])
    offset=3.2 if cover else 0
    y0=side*(P['lower_link_half_spacing']+offset)
    y1=side*(P['foot_socket_half_spacing']+(1.5 if cover else 0))
    def section(point,y,r):
        x,z=point
        pts=[cq.Vector(x+nx*r,y-LT/2,z+nz*r),cq.Vector(x+nx*r,y+LT/2,z+nz*r),
             cq.Vector(x-nx*r,y+LT/2,z-nz*r),cq.Vector(x-nx*r,y-LT/2,z-nz*r)]
        return cq.Wire.makePolygon(pts,close=True)
    web=cq.Solid.makeLoft([section(start,y0,8 if cover else 10),section(end,y1,3 if cover else 4)],ruled=True)
    if cover:return web
    root=link_plate(B,start,13,10,y0,False)
    return root.fuse(web).clean()

print('Building chassis...', flush=True)
add('top_plate', body_plate(TOP), 'plate', kind='top_plate')
add('bottom_plate', body_plate(BOT), 'plate', kind='bottom_plate')
# Eight standoffs, mirrored about the local radial plane, then repeated.
for a in range(0,360,90):
    for side in [-1,1]:
        x,y=83*S,side*16*S
        def rot(sh):return sh.rotate((0,0,0),(0,0,1),a)
        add(f'standoff_{a}_{side}',rot(ring(3.5,1.7,TOP-BOT-T,(x,y,BOT+T))),'gold',kind='M3_standoff')
        add(f'top_bolt_{a}_{side}',rot(socket_head((x,y,TOP+T))),'silver',kind='M3_head')
        add(f'bottom_bolt_{a}_{side}',rot(socket_head((x,y,BOT-2.4))),'silver',kind='M3_head')
# Four symmetric electronics mounting posts and a square central PCB.
for x in [-48*S,48*S]:
    for y in [-48*S,48*S]:
        add(f'pcb_post_{x}_{y}',ring(3.5,1.7,10,(x,y,BOT+T)),'gold',kind='PCB_post')
        add(f'body_bolt_{x}_{y}',socket_head((x,y,TOP+T)),'silver',kind='M3_head')
pcb=box(0,0,BOT+14,104*S,104*S,1.6,3)
for x in [-48*S,48*S]:
    for y in [-48*S,48*S]:
        pcb=pcb.cut(cyl(1.7,4,(x,y,BOT+12)))
add('controller_board_envelope',pcb,'pcb')
add('controller_chip_envelope',box(0,0,BOT+17,24,24,4,1),'black')
for a in range(0,360,90):
    add(f'controller_connector_{a}',box(38*S,0,BOT+19,8,30,8).rotate((0,0,0),(0,0,1),a),'black',kind='connector_envelope')
# A square top panel detail retains all four symmetry axes.
add('center_cover',box(0,0,TOP+T+0.7,32,32,1.4,4),'black')
add('center_inlay',box(0,0,TOP+T+1.5,22,22,0.2,2),'blue')

print('Building one leg and rotating four copies...', flush=True)
leg=[]
def lp(name,shape,mat,kind=None):leg.append((name,shape,mat,kind or name))
# Generic smart servo envelope: no claim of vendor-specific mounting geometry.
sx,sy,sz=P['servo_case']
lp('yaw_servo',box(H,0,TOP-sz/2,sx,sy,sz,1.2),'servo','yaw_servo_envelope')
for side in [-1,1]:
    lp(f'yaw_ear_{side}',box(H+side*(sx/2+3),0,TOP-6,6,sy+6,3),'black','servo_mount_ear')
    for yy in [-7,7]:
        lp(f'yaw_mount_bolt_{side}_{yy}',socket_head((H+side*(sx/2+3),yy,TOP-4.5)),'silver','M3_head')
lp('yaw_shaft',cyl(5.5,11,(H,0,TOP-5)),'silver','yaw_shaft')
lp('yaw_rotor',ring(19,3,3,(H,0,TOP+T)),'black','yaw_rotor')
lp('yaw_hub',ring(8,3.2,2,(H,0,TOP+T+3)),'gold','yaw_hub')
lp('yaw_center_bolt',socket_head((H,0,TOP+T+5),r=3.1),'silver','M3_head')
# Top bridge and two vertical cheeks carry shoulder actuator.
bridge=box((H+A[0])/2,0,TOP+T+1.5,A[0]-H,42,3)
bridge=bridge.cut(cyl(9,5,(H,0,TOP+T-1)))
lp('yaw_bridge',bridge,'black','yaw_bridge')
for side in [-1,1]:
    cheek=box(A[0]-8,side*21, (TOP+T+A[1])/2,39,3,TOP+T-A[1]+8)
    cheek=cheek.cut(cyl(6,5,(A[0],side*21-2.5,A[1]),(0,1,0)))
    lp(f'shoulder_cheek_{side}',cheek,'black','shoulder_cheek')
lp('shoulder_servo',box(A[0],0,A[1],sx,sz,sy,1),'servo','pitch_servo_envelope')
lp('knee_servo',box(B[0],0,B[1],sx,sz,sy,1),'servo','pitch_servo_envelope')
for side in [-1,1]:
    uy=side*P['upper_link_half_spacing']
    ly=side*P['lower_link_half_spacing']
    lp(f'upper_link_{side}',link_plate(A,B,14,14,uy),'black','upper_link_plate')
    lp(f'lower_link_{side}',tapered_shin(side),'black','lower_link_plate')
    for label,pt,yy in [('shoulder',A,uy),('knee',B,uy)]:
        x,z=pt
        lp(f'{label}_hub_{side}',ring(7.5,3.2,2,(x,side*(abs(yy)+LT/2),z),(0,side,0)),'gold','pitch_hub')
        lp(f'{label}_bolt_{side}',socket_head((x,side*(abs(yy)+LT/2+2),z),(0,side,0),r=3.1),'silver','M3_head')
    # Tapered protective rail along distal leg, matching the reference's long shins.
    lp(f'shin_cover_{side}',tapered_shin(side,True),'servo','shin_cover')
for label,pt in [('shoulder',A),('knee',B)]:
    lp(f'{label}_axle',cyl(3,60,(pt[0],-30,pt[1]),(0,1,0)),'silver','pitch_axle')
# Cross ties at intermediate points hold the paired plates apart.
for label,p0,p1,spacing,fraction in [('upper',A,B,P['upper_link_half_spacing'],0.29),('lower',B,C,P['lower_link_half_spacing'],0.76)]:
    x=p0[0]+(p1[0]-p0[0])*fraction
    z=p0[1]+(p1[1]-p0[1])*fraction
    if label=='lower':
        f=(P['lower_link_length']*fraction-20)/(P['lower_link_length']-40)
        spacing=P['lower_link_half_spacing']*(1-f)+P['foot_socket_half_spacing']*f
    lp(f'{label}_cross_tie',box(x,0,z,9,2*spacing-LT,9,1),'black',f'{label}_cross_tie')
    for side in [-1,1]:
        lp(f'{label}_tie_bolt_{side}',socket_head((x,side*(spacing+LT/2),z),(0,side,0)),'silver','M3_head')
foot_direction=cq.Vector(math.cos(math.radians(P['lower_link_angle_deg'])),0,math.sin(math.radians(P['lower_link_angle_deg'])))
foot_origin=cq.Vector(C[0],0,C[1])
# L[2] ends at the undeformed rubber/ground contact, not at a metal core.
# Put the spherical cap center exactly one radius above that contact point.
rubber_end=foot_origin+cq.Vector(0,0,P['rubber_tip_radius'])
rubber_start=rubber_end-foot_direction*P['rubber_length']
shoe=cq.Solid.makeCone(7,3,16,rubber_start-foot_direction*13,foot_direction)
lp('pointed_toe_core',shoe,'black','pointed_toe_core')
rubber=cq.Solid.makeCone(P['rubber_base_radius'],P['rubber_tip_radius'],P['rubber_length'],rubber_start,foot_direction)
cap=cq.Solid.makeSphere(P['rubber_tip_radius'],rubber_end,angleDegrees1=-90,angleDegrees2=90)
rubber=rubber.fuse(cap).cut(cyl(3.8,4,rubber_start.toTuple(),foot_direction.toTuple())).clean()
lp('rubber_point_cushion',rubber,'rubber','rubber_point_cushion')

for i,a in enumerate(np.degrees(kin.LEG_ANGLES),1):
    for name,shape,mat,kind in leg:
        shape=shape.val() if isinstance(shape,cq.Workplane) else shape
        add(f'leg_{i}_{name}',shape.rotate((0,0,0),(0,0,1),a),mat,f'leg_{i}',kind)

print(f'Exporting {len(parts)} components...',flush=True)
assembly.export(str(OUT/'quadruped_assembly.step'))
# Separate STEP sources, grouped by geometry/part family for editing.
source=OUT/'part_sources'; source.mkdir(exist_ok=True)
for obsolete in ['foot_axle.step','rubber_foot.step']:
    (source/obsolete).unlink(missing_ok=True)
seen=set()
for p in parts:
    if p['kind'] not in seen:
        cq.exporters.export(p['shape'],str(source/(p['kind']+'.step')))
        seen.add(p['kind'])
with (OUT/'bom.csv').open('w',newline='',encoding='utf-8-sig') as f:
    writer=csv.writer(f); writer.writerow(['part_family','quantity','note'])
    for k,n in sorted(Counter(p['kind'] for p in parts).items()):
        writer.writerow([k,n,'reference geometry; mm; no modeled threads'])

# Tessellation is for viewing only. STEP retains exact BREP cylinders and holes.
scene=trimesh.Scene()
meshdata=[]
for p in parts:
    verts,faces=p['shape'].tessellate(0.28,0.14)
    v=np.array([[v.x,v.y,v.z] for v in verts])
    f=np.array(faces)
    color=np.array([*COLORS[p['material']],1.0])*255
    mesh=trimesh.Trimesh(v,f,process=False)
    mesh.visual.face_colors=color.astype(np.uint8)
    scene.add_geometry(mesh,node_name=p['name'],geom_name=p['name'])
    meshdata.append(dict(name=p['name'],group=p['group'],material=p['material'],
                         vertices=np.round(v,4).flatten().tolist(),indices=f.flatten().tolist()))
scene.export(str(OUT/'quadruped_preview.glb'))
(ROOT/'preview'/'mesh_data.json').write_text(json.dumps(dict(colors=COLORS,parts=meshdata,
    leg_angles_rad=kin.LEG_ANGLES.tolist(),foot_targets=kin.DEFAULT_TARGETS.tolist()),separators=(',',':')))

# Validate exact solids, exported STEP round-trip and symmetry of every component.
# Use multisets of centroids, volumes and bounding dimensions. Local plate geometry
# is constructed symmetrically; these checks catch missing or misplaced instances.
def fingerprint(shape):
    c=shape.Center()
    # Ignore cached display tessellation when comparing exact CAD extents.
    bb=Bnd_Box(); BRepBndLib.AddOptimal_s(shape.wrapped,bb,False,False)
    x0,y0,z0,x1,y1,z1=bb.Get()
    return tuple(round(x,3) for x in (c.x,c.y,c.z,shape.Volume(),x1-x0,y1-y0,z1-z0))
print('Reading exported STEP for validation...',flush=True)
imported=cq.importers.importStep(str(OUT/'quadruped_assembly.step'))
solids=imported.solids().vals()
# Validate the delivered STEP solids, independent of mutable display caches.
baseline=Counter(fingerprint(s) for s in solids)
symmetry={}
for angle in [90,180,270]:
    symmetry[f'rotation_{angle}']=baseline==Counter(fingerprint(s.rotate((0,0,0),(0,0,1),angle)) for s in solids)
for name,normal in [('X',(0,1,0)),('Y',(1,0,0)),('diagonal_xy',(1,-1,0)),('diagonal_neg_xy',(1,1,0))]:
    symmetry[f'mirror_{name}']=baseline==Counter(fingerprint(s.mirror(normal)) for s in solids)
bb=imported.val().BoundingBox()
named={p['name']:p['shape'] for p in parts}
chains=[]
for i in range(1,5):
    yaw_center=named[f'leg_{i}_yaw_shaft'].Center()
    hip=np.array([yaw_center.x,yaw_center.y,0.0])
    shoulder=np.array(named[f'leg_{i}_shoulder_axle'].Center().toTuple())
    knee=np.array(named[f'leg_{i}_knee_axle'].Center().toTuple())
    foot=kin.rotation(i)@np.array([C[0],0,C[1]])
    lengths=[np.linalg.norm(shoulder-hip),np.linalg.norm(knee-shoulder),np.linalg.norm(foot-knee)]
    foot_shape=named[f'leg_{i}_rubber_point_cushion']
    surface_distance=foot_shape.distance(cq.Vertex.makeVertex(*foot))
    bbox=Bnd_Box();BRepBndLib.AddOptimal_s(foot_shape.wrapped,bbox,False,False)
    contact_z=bbox.Get()[2]
    fk=kin.leg_to_body(i,kin.fk_local(JOINT_ANGLES[i-1]))
    row={'leg':i,'hip':hip.tolist(),'shoulder':shoulder.tolist(),'knee':knee.tolist(),
         'foot_contact':foot.tolist(),'axis_distances_mm':lengths,
         'joint_angles_deg':np.degrees(JOINT_ANGLES[i-1]).tolist(),
         'target_error_mm':float(np.linalg.norm(foot-kin.DEFAULT_TARGETS[i-1])),
         'fk_error_mm':float(np.linalg.norm(foot-fk)),
         'contact_surface_distance_mm':surface_distance,'lowest_rubber_z_mm':contact_z}
    assert np.max(np.abs(hip-kin.HIP_CENTERS[i-1]))<1e-7
    assert np.max(np.abs(np.array(lengths)-kin.L))<1e-7
    assert abs(shoulder[2])<1e-7
    assert row['target_error_mm']<1e-7 and row['fk_error_mm']<1e-7
    assert surface_distance<1e-7 and abs(contact_z-foot[2])<1e-6
    chains.append(row)
(OUT/'joint_coordinates.json').write_text(json.dumps(chains,indent=2))
report={
    'units':'mm','assumption':'Joint-center dimensions from Arduino code; housing, plate outline and hardware remain reference geometry.',
    'coordinate_frame':'Arduino body frame: hip origins (+/-55,+/-55,0); no display translation.',
    'body_joint_spacing_mm':[kin.BODY_B,kin.BODY_A],
    'source_link_lengths_mm':kin.L.tolist(),
    'pose_source':'move_body.ino setup(): four feet at (+/-150,+/-150,-50), alpha IK branch',
    'component_count':len(parts),'exported_solid_count':len(solids),
    'all_source_shapes_valid':all(p['shape'].isValid() for p in parts),
    'all_imported_solids_valid':all(s.isValid() for s in solids),
    'symmetry_component_fingerprints':symmetry,
    'foot_contact_z':round(rubber.BoundingBox().zmin,3),
    'foot_type':'Converging pointed toe with rounded conical rubber cushion',
    'overall_bounds_mm':{'x':round(bb.xlen,2),'y':round(bb.ylen,2),'z':round(bb.zlen,2)},
    'kinematic_chain_checks':chains,
    'servo_count':12,'kinematic_dof_per_leg':3,
    'notes':['Servo envelopes are generic.','STEP contains solids, not motion constraints.',
             'Collision-free joint ranges, torque, wiring, fits and fastener lengths are not verified.']
}
(OUT/'validation.json').write_text(json.dumps(report,indent=2))
assert all(symmetry.values()),symmetry
assert report['all_imported_solids_valid']
assert len(solids)==len(parts)
print(json.dumps(report,indent=2),flush=True)
