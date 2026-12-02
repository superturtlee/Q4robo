"""Meaningful checks: source FK, effective contact friction, and motion settling."""
from pathlib import Path
import json
import numpy as np
import mujoco
from model import make_model,kin
from engine import Simulation

ROOT=Path(__file__).resolve().parent
model,data,_=make_model()
for i in range(1,5):
    q=np.array([.12,.55,-1.8]);data.qpos[7+(i-1)*3:10+(i-1)*3]=q
    mujoco.mj_forward(model,data)
    site=data.site_xpos[model.site(f'tip_{i}').id]
    expected=kin.leg_to_body(i,kin.fk_local(q))/1000+data.qpos[:3]
    assert np.linalg.norm(site-expected)<1e-9,(i,site,expected)
sim=Simulation()
for coefficient in [.15,2.5]:
    sim.set_ground_friction(coefficient,persist=False);sim.data.qpos[2]=.049
    mujoco.mj_forward(sim.model,sim.data)
    contacts=[c for c in sim.data.contact if sim.model.geom('ground').id in [c.geom1,c.geom2]]
    assert len(contacts)==4
    assert all(np.allclose(c.friction[:2],coefficient) for c in contacts)
for invalid in [-1,6,float('nan')]:
    try:sim.set_ground_friction(invalid,persist=False)
    except ValueError:pass
    else:raise AssertionError('Invalid friction accepted')
reports=[]
for name in ['show_foot_tip_body.ino','trot_forward.ino','spin.ino','intermittent_forward.ino']:
    s=Simulation();s.start((ROOT/'examples'/name).read_text(),name,12,False);s.thread.join(20)
    if s.thread.is_alive():s.stop();raise AssertionError('Sketch did not finish')
    r=s.report();reports.append(r)
    assert r['status']=='finished' and r['finite_state'],r
    assert r['final_horizontal_speed_m_s']<.001,r
    assert r['final_joint_speed_max_rad_s']<.01,r
    print(name,': end speed',round(r['final_horizontal_speed_m_s']*1000,6),'mm/s')
(ROOT/'runs/check_simulation.json').write_text(json.dumps(dict(kinematics=True,contact_friction=True,runs=reports),indent=2,ensure_ascii=False))
print('PASS: source FK, contact friction bounds/effectiveness, four example runs and settling.')
