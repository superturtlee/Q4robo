"""Articulated MuJoCo model, same dimensions/frames and CAD visual meshes."""
from pathlib import Path
import json
import math
import sys
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent))
import kinematics as kin

def vec(v):return ' '.join(f'{x:.10g}' for x in v)

def make_model():
    p=json.loads((ROOT/'physics.json').read_text())
    xml=ET.Element('mujoco',model='Q4_code_dimensions')
    ET.SubElement(xml,'compiler',angle='radian',inertiafromgeom='true')
    ET.SubElement(xml,'option',timestep=str(p['timestep_s']),gravity=f"0 0 {p['gravity_m_s2']}",integrator='implicitfast',cone='elliptic')
    default=ET.SubElement(xml,'default')
    ET.SubElement(default,'joint',damping='0.035',armature='0.00015',limited='false')
    ET.SubElement(default,'geom',friction=f"{p['foot_friction']} 0.005 0.0001",solref='0.008 1',solimp='0.9 0.95 0.001',condim='3')
    world=ET.SubElement(xml,'worldbody')
    # Higher priority makes the ground coefficient control foot/ground contact
    # even below the foot material coefficient (MuJoCo otherwise takes max).
    ET.SubElement(world,'geom',name='ground',type='plane',size='5 5 .1',rgba='.78 .82 .86 1',
                  priority='1',friction=f"{p.get('ground_friction',1.0)} 0.005 0.0001")
    trunk=ET.SubElement(world,'body',name='trunk',pos=f"0 0 {p['initial_body_height_m']}")
    ET.SubElement(trunk,'freejoint',name='floating_base')
    ET.SubElement(trunk,'geom',name='trunk_collision',type='box',pos='0 0 -.004',size='.064 .064 .023',mass=str(p['body_mass_kg']),rgba='.65 .68 .7 1')
    l0,l1,l2=kin.L/1000
    reference_q=kin.pose()[0]
    for i in range(1,5):
        angle=kin.LEG_ANGLES[i-1]
        hip=ET.SubElement(trunk,'body',name=f'hip_{i}',pos=vec(kin.HIP_CENTERS[i-1]/1000),quat=vec([math.cos(angle/2),0,0,math.sin(angle/2)]))
        ET.SubElement(hip,'joint',name=f'j{i}_yaw',axis='0 0 1')
        ET.SubElement(hip,'geom',type='capsule',fromto=f'0 0 0 {l0} 0 0',size='.010',mass=str(p['hip_mass_kg']),rgba='.15 .17 .19 1')
        upper=ET.SubElement(hip,'body',name=f'upper_{i}',pos=f'{l0} 0 0')
        ET.SubElement(upper,'joint',name=f'j{i}_shoulder',axis='0 -1 0')
        ET.SubElement(upper,'geom',type='capsule',fromto=f'0 0 0 {l1} 0 0',size='.008',mass=str(p['upper_mass_kg']),rgba='.15 .17 .19 1')
        lower=ET.SubElement(upper,'body',name=f'lower_{i}',pos=f'{l1} 0 0')
        ET.SubElement(lower,'joint',name=f'j{i}_knee',axis='0 -1 0')
        ET.SubElement(lower,'geom',type='capsule',fromto=f'0 0 0 {l2-.016} 0 0',size='.005',mass=str(p['lower_mass_kg']),rgba='.15 .17 .19 1')
        # CAD tip's spherical center is above the kinematic contact in the
        # reference stance. Preserve its local rigid attachment to the shin.
        qsum=reference_q[1]+reference_q[2];r=p['foot_radius_m']
        toe=[l2+r*math.sin(qsum),0,r*math.cos(qsum)]
        ET.SubElement(lower,'geom',name=f'foot_{i}',type='sphere',pos=vec(toe),size=str(r),mass='.004',rgba='.5 .75 .23 1')
        ET.SubElement(lower,'site',name=f'tip_{i}',pos=f'{l2} 0 0',size='.001')
    actuator=ET.SubElement(xml,'actuator')
    for i in range(1,5):
        for name in ['yaw','shoulder','knee']:
            # Native position/velocity feedback participates in MuJoCo's
            # implicit integration. Explicit Python velocity damping can
            # inject energy into these small-inertia links at a 2 ms step.
            ET.SubElement(actuator,'position',name=f'm{i}_{name}',joint=f'j{i}_{name}',
                          kp=str(p['servo_kp_nm_rad']),kv=str(p['servo_kd_nm_s_rad']),
                          forcelimited='true',forcerange=f"-{p['servo_torque_limit_nm']} {p['servo_torque_limit_nm']}")
    generated=ROOT/'generated';generated.mkdir(exist_ok=True)
    ET.indent(xml)
    path=generated/'quadruped.xml';ET.ElementTree(xml).write(path,encoding='unicode')
    model=mujoco.MjModel.from_xml_path(str(path))
    data=mujoco.MjData(model)
    data.qpos[7:]=kin.pose().reshape(-1)
    data.ctrl[:]=data.qpos[7:]
    mujoco.mj_forward(model,data)
    return model,data,p

def body_transform(data,body_id):
    mat=np.eye(4);mat[:3,:3]=data.xmat[body_id].reshape(3,3);mat[:3,3]=data.xpos[body_id]
    return mat

def visual_body(part):
    if part['group']=='chassis':return 'trunk'
    leg=int(part['group'].split('_')[1]);name=part['name'].split(f'leg_{leg}_',1)[1]
    if name.startswith(('yaw_servo','yaw_ear','yaw_mount_bolt')):return 'trunk'
    if name.startswith(('lower_link','shin_cover','lower_cross','lower_tie','pointed_toe','rubber_point')):return f'lower_{leg}'
    if name.startswith(('upper_link','upper_cross','upper_tie','knee_servo','knee_axle','knee_hub','knee_bolt')):return f'upper_{leg}'
    return f'hip_{leg}'

def prepare_visuals(model,data):
    raw=json.loads((ROOT.parent/'preview/mesh_data.json').read_text())
    origin=data.xpos[model.body('trunk').id].copy()
    parts=[]
    for part in raw['parts']:
        name=visual_body(part);bid=model.body(name).id
        v=np.array(part['vertices']).reshape(-1,3)/1000
        matrix=body_transform(data,bid);matrix[:3,3]-=origin
        local=(v-matrix[:3,3])@matrix[:3,:3]
        parts.append(dict(name=part['name'],body=name,vertices=np.round(local,7).reshape(-1).tolist(),indices=part['indices'],material=part['material']))
    output=dict(colors=raw['colors'],parts=parts,bodies=[model.body(i).name for i in range(1,model.nbody)])
    (ROOT/'generated/visuals.json').write_text(json.dumps(output,separators=(',',':')))
    return output

if __name__=='__main__':
    m,d,p=make_model();prepare_visuals(m,d)
    print(f'MuJoCo model: {m.nbody-1} bodies, {m.nu} motors, {m.nq} position coordinates; mass {m.body_mass.sum():.3f} kg')
