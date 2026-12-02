"""Compile trusted local Arduino sketches against a synchronous simulation adapter."""
from pathlib import Path
import hashlib
import re
import subprocess

ROOT=Path(__file__).resolve().parent
MAIN='''
int main(){
  std::cout<<std::setprecision(12);
  sim_rpc("B");
  setup();
  sim_rpc("E");
  while(true){loop();delay(1);}
}
'''
def compile_sketch(source: str, destination: Path):
    if len(source.encode())>1024*1024:raise ValueError('INO 文件不能超过 1 MB')
    destination.mkdir(parents=True,exist_ok=True)
    ino=destination/'input.ino';ino.write_text(source)
    # Arduino inserts function prototypes. Cover the ordinary free-function
    # signatures used by this resource pack; advanced C++ can declare its own.
    stripped=re.sub(r'/\*.*?\*/|//[^\n]*','',source,flags=re.S)
    prototypes=[]
    for m in re.finditer(r'^\s*((?:void|bool|int|float|double|long|unsigned long|String)\s+\w+\s*\([^{};]*\))\s*\{',stripped,re.M):
        prototypes.append(m.group(1)+';')
    cpp=destination/'sketch.cpp'
    cpp.write_text('#include "Arduino.h"\n'+ '\n'.join(prototypes)+'\n#line 1 "input.ino"\n'+source+'\n'+MAIN)
    executable=destination/'sketch'
    cmd=['g++','-std=c++17','-O2','-Wno-narrowing','-I',str(ROOT/'adapter'),str(cpp),'-o',str(executable)]
    result=subprocess.run(cmd,text=True,capture_output=True,timeout=30)
    (destination/'compile.log').write_text(result.stderr)
    if result.returncode:raise ValueError(result.stderr[-12000:])
    return executable,hashlib.sha256(source.encode()).hexdigest()
