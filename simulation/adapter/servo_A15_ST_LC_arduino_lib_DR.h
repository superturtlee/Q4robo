#pragma once
#include "Arduino.h"
inline double servo_rpara[5]={};
inline int servo_sdata[20]={};
class A15_ST_LC {
public:
  explicit A15_ST_LC(byte){}
  void set_angle(int id,float angle,int steps){
    std::ostringstream s;s<<std::setprecision(10)<<"S 1 "<<steps<<" "<<id<<" "<<angle;
    sim_rpc(s.str());
  }
  void set_angles(int *ids,float *angles,int steps,int n){
    if(n<1||n>12){std::cerr<<"Invalid servo count: "<<n<<'\n';std::exit(2);}
    std::ostringstream s;s<<std::setprecision(10)<<"S "<<n<<" "<<steps;
    for(int i=0;i<n;i++)s<<" "<<ids[i]<<" "<<angles[i];
    sim_rpc(s.str());
  }
  float get_state(int id,int para,int){
    std::ostringstream s;s<<"G "<<id<<" "<<para;
    return sim_rpc(s.str());
  }
  void change_mode(int id,int mode){sim_rpc("M "+std::to_string(id)+" "+std::to_string(mode));}
  void set_id(int,int){std::cerr<<"[SIM] ID remapping unsupported; fixed IDs 1..12.\n";std::exit(2);}
};
