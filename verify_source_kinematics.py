"""Compile the original Arduino FK/IK with no-op hardware stubs and compare CAD.

No physical hardware is opened or controlled. Requires a local C++ compiler.
"""
from pathlib import Path
import json
import subprocess
import tempfile
import numpy as np
import kinematics as kin

ROOT=Path(__file__).resolve().parent
stub=r'''
#pragma once
#include <cmath>
#include <iostream>
#include <iomanip>
constexpr double PI=3.14159265358979323846;
float mockAngles[12];
struct DummySerial {
  void begin(int) {}
  template<class... T> void print(T...) {}
  template<class... T> void println(T...) {}
} Serial;
void delay(int) {}
struct A15_ST_LC {
  A15_ST_LC(int) {}
  float get_state(int id,int,int) {return mockAngles[id-1];}
  void set_angle(int,float,int) {}
};
'''
driver=r'''
int main() {
  std::cout << std::setprecision(12);
  for(int test=0;test<3;test++) {
    for(int leg=1;leg<=4;leg++) {
      float sx=(leg==1 || leg==3)?-1:1;
      float sy=(leg==3 || leg==4)?-1:1;
      float target[3];
      if(test==0){target[0]=sx*150;target[1]=sy*150;target[2]=-50;}
      if(test==1){target[0]=sx*160;target[1]=sy*130;target[2]=-75;}
      if(test==2){target[0]=sx*130;target[1]=sy*170;target[2]=-35;}
      leg_pose_body(leg,target,0,100,1); // calculate only
      for(int j=0;j<12;j++)mockAngles[j]=angle_i[j];
      show_foot_tip_body(); // reads mock angles, executes unmodified source FK
      int b=(leg-1)*3;
      std::cout << test << " " << leg;
      for(int j=0;j<3;j++)std::cout << " " << target[j];
      for(int j=0;j<3;j++)std::cout << " " << theta_i[b+j];
      for(int j=0;j<3;j++)std::cout << " " << P_i[b+j];
      std::cout << "\n";
    }
  }
}
'''
with tempfile.TemporaryDirectory(prefix='q4_kinematic_check_') as tmp:
    work=Path(tmp)
    (work/'servo_A15_ST_LC_arduino_lib_DR.h').write_text(stub)
    cpp=work/'check.cpp'
    cpp.write_text(kin.SOURCE.read_text()+driver)
    subprocess.run(['g++','-std=c++17','-O2','-I',str(work),str(cpp),'-o',str(work/'check')],check=True)
    result=subprocess.run([str(work/'check')],check=True,text=True,capture_output=True)
rows=[]
for line in result.stdout.splitlines():
    values=[float(x) for x in line.split()]
    test,leg=map(int,values[:2]);target=np.array(values[2:5]);q=np.array(values[5:8]);fk=np.array(values[8:11])
    pyq=kin.ik_local(kin.body_to_leg(leg,target))
    pyfk=kin.leg_to_body(leg,kin.fk_local(q))
    source_error=float(np.linalg.norm(fk-target))
    python_error=float(np.linalg.norm(pyfk-fk))
    angle_error=float(np.max(np.abs(q-pyq)))
    assert source_error<0.001,(test,leg,source_error)
    assert python_error<0.001,(test,leg,python_error)
    assert angle_error<1e-5,(test,leg,angle_error)
    rows.append(dict(test=test,leg=leg,target_mm=target.tolist(),source_fk_mm=fk.tolist(),
                     source_joint_angles_rad=q.tolist(),source_roundtrip_error_mm=source_error,
                     python_vs_source_fk_error_mm=python_error,python_vs_source_angle_error_rad=angle_error))
cad=json.loads((ROOT/'exports/joint_coordinates.json').read_text())
for row in rows[:4]:
    p=np.array(cad[row['leg']-1]['foot_contact'])
    assert np.linalg.norm(p-np.array(row['source_fk_mm']))<0.001
report=dict(method='Unmodified leg_control.ino compiled locally with no-op servo/Serial stubs; 3 poses x 4 legs.',
            count=len(rows),max_roundtrip_error_mm=max(r['source_roundtrip_error_mm'] for r in rows),
            cad_reference_pose_matches_original_source=True,results=rows)
(ROOT/'exports/source_kinematics_validation.json').write_text(json.dumps(report,indent=2))
print(f'PASS: {len(rows)} source FK/IK cases; maximum error {report["max_roundtrip_error_mm"]:.8f} mm; CAD reference feet match.')
