"""Closed-loop Arduino process <-> MuJoCo; simulated delays advance physics."""
from pathlib import Path
from collections import deque
import json
import math
import re
import selectors
import subprocess
import threading
import time
import numpy as np
import mujoco
from model import make_model,body_transform,kin
from compiler import compile_sketch

ROOT=Path(__file__).resolve().parent
SIGNS=np.array([-1,-1,1, -1,1,-1, -1,1,-1, -1,-1,1])
DEFAULT_ZERO=np.array([150.1,129,138.1,134.6,137.8,137.8,135,137.2,127.4,124.2,128,141])

class Simulation:
    def __init__(self):
        self.lock=threading.RLock();self.stop_event=threading.Event()
        self.logs=deque(maxlen=180);self.thread=None;self.process=None
        self.status='ready';self.paused=False;self.speed=1.0;self.run_dir=None
        self.reset()

    def reset(self):
        self.stop()
        with self.lock:
            self.model,self.data,self.params=make_model()
            self.zero=DEFAULT_ZERO.copy();self.qstart=self.data.qpos[7:].copy()
            self.qtarget=self.qstart.copy();self.command=self.qstart.copy()
            self.start_time=np.zeros(12);self.duration=np.zeros(12);self.enabled=np.ones(12,dtype=bool)
            self.stop_event.clear();self.paused=False;self.status='ready';self.error=''
            self.setup_finished=False;self.command_count=0;self.clamp_count=0
            self.digital={2:0,3:0};self.analog={};self.name='';self.trace=[];self.logs.clear()
            self.initial_position=self.data.qpos[:3].copy();self.max_tilt=0.;self.max_contacts=0
            self.contact_frames=0;self.frame_count=0;self.source_hash=''
            self.friction_history=[dict(time_s=0.0,coefficient=self.params.get('ground_friction',1.0))]
            self.serial_rx=deque();self.serial_input_history=[]

    def serial_send(self,text,ending='newline'):
        endings={'none':'','newline':'\n','cr':'\r','crlf':'\r\n'}
        if ending not in endings:raise ValueError('无效的换行选项')
        payload=(text+endings[ending]).encode('utf-8')
        if len(payload)>4096:raise ValueError('单次串口输入不能超过 4096 字节')
        with self.lock:
            if self.status!='running':raise ValueError('请先启动 INO 程序再发送串口输入')
            if len(self.serial_rx)+len(payload)>16384:raise ValueError('串口缓冲区已满，程序尚未读取输入')
            self.serial_rx.extend(payload)
            self.serial_input_history.append(dict(time_s=round(self.data.time,6),text=text,ending=ending))
            self.log(f'[串口输入] {text}')
            return len(payload)

    def set_ground_friction(self,value,persist=True):
        value=float(value)
        if not math.isfinite(value) or not 0<=value<=5:
            raise ValueError('地面摩擦系数必须在 0–5 之间')
        with self.lock:
            if persist:
                path=ROOT/'physics.json';config=json.loads(path.read_text())
                config['ground_friction']=value
                temp=path.with_suffix('.json.tmp')
                temp.write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n');temp.replace(path)
            self.model.geom_friction[self.model.geom('ground').id,0]=value
            self.params['ground_friction']=value
            mujoco.mj_forward(self.model,self.data)
            self.friction_history.append(dict(time_s=round(self.data.time,6),coefficient=value))
            self.log(f'地面摩擦系数 μ = {value:.2f}，已即时生效。')

    def log(self,message):
        with self.lock:self.logs.append(str(message)[:2000])

    def stop(self):
        self.stop_event.set()
        if self.process and self.process.poll() is None:
            self.process.terminate()
        if self.thread and self.thread.is_alive() and self.thread!=threading.current_thread():
            self.thread.join(timeout=3)
        if self.process and self.process.poll() is None:
            self.process.kill();self.process.wait(timeout=2)
        self.process=None
        if self.status in ['running','paused','compiling']:self.status='stopped'

    def start(self,source,name='input.ino',seconds=30,realtime=True):
        self.reset()
        self.name=Path(name).name;self.limit=max(.1,min(float(seconds),300))
        self.realtime=realtime;self.status='compiling'
        tag=time.strftime('%Y%m%d_%H%M%S')+'_'+str(time.time_ns()%1000000)
        self.run_dir=ROOT/'runs'/tag;self.run_dir.mkdir(parents=True)
        try:
            # Reject dimension/calibration mismatches rather than silently
            # running a different robot or interpreting angle offsets wrongly.
            clean=re.sub(r'/\*.*?\*/|//[^\n]*','',source,flags=re.S)
            dims=re.search(r'float\s+L\[3\]\s*=\s*\{([^}]+)\}',clean)
            if dims and not np.allclose([float(v) for v in dims.group(1).split(',')],kin.L):
                raise ValueError('INO 连杆尺寸与当前模型不一致；当前 L = {36.5,100,123} mm')
            for key,expected in [('a',kin.BODY_A),('b',kin.BODY_B)]:
                match=re.search(r'int\s+'+key+r'\s*=\s*([\d.]+)',clean)
                if match and float(match.group(1))!=expected:raise ValueError(f'INO 躯干参数 {key} 与模型不一致')
            offsets=re.search(r'float\s+angle_0\[12\]\s*=\s*\{([^}]+)\}',clean)
            if offsets:
                zero=np.array([float(v) for v in offsets.group(1).split(',')])
                if len(zero)!=12 or not np.all(np.isfinite(zero)):raise ValueError('angle_0 必须包含 12 个有限数值')
                self.zero=zero
            executable,self.source_hash=compile_sketch(source,self.run_dir)
            self.process=subprocess.Popen([str(executable)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                          stderr=subprocess.PIPE,text=True,bufsize=1)
            self.status='running'
            self.log(f'已编译 {self.name}；MuJoCo 物理步长 {self.params["timestep_s"]*1000:.0f} ms')
            self.log('舵机 ID 1–12；编码器读取返回实际模拟角度。')
            self.thread=threading.Thread(target=self._run,daemon=True);self.thread.start()
        except Exception as exc:
            self.status='error';self.error=str(exc);self.log(self.error)
            raise

    def _stderr(self,process):
        with (self.run_dir/'serial.log').open('w') as file:
            for line in process.stderr:
                file.write(line);file.flush();self.log(line.rstrip())
                if file.tell()>2_000_000:
                    self.log('串口输出过多，已停止程序。');self.stop_event.set();break

    def _wait_unpaused(self):
        while self.paused and not self.stop_event.is_set():time.sleep(.02)
        return not self.stop_event.is_set()

    def _advance(self,seconds):
        if not math.isfinite(seconds) or seconds<0:raise ValueError('无效的 delay 时间')
        # Maintain a substep remainder so many short delays do not accumulate
        # rounding error. Physical integration always uses a fixed timestep.
        self.pending_time+=seconds
        dt=self.model.opt.timestep
        while self.pending_time>=dt-1e-12:
            if not self._wait_unpaused():return
            if self.data.time>=self.limit:self.stop_event.set();return
            start=time.monotonic()
            with self.lock:
                fraction=np.clip((self.data.time+dt-self.start_time)/np.maximum(self.duration,dt),0,1)
                self.command=self.qstart+(self.qtarget-self.qstart)*fraction
                kp=np.where(self.enabled,self.params['servo_kp_nm_rad'],0.)
                kd=np.where(self.enabled,self.params['servo_kd_nm_s_rad'],.04)
                self.model.actuator_gainprm[:,0]=kp
                self.model.actuator_biasprm[:,1]=-kp
                self.model.actuator_biasprm[:,2]=-kd
                self.data.ctrl[:]=self.command
                mujoco.mj_step(self.model,self.data)
                if not np.all(np.isfinite(self.data.qpos)):raise ValueError('物理状态出现非有限数值')
                self.pending_time-=dt
                if self.data.time-self.last_sample>=.02-1e-8:
                    self.last_sample=self.data.time;self._sample()
            if self.realtime:
                time.sleep(max(0,dt/max(.1,self.speed)-(time.monotonic()-start)))

    def _sample(self):
        tilt=math.degrees(math.acos(np.clip(self.data.xmat[self.model.body('trunk').id].reshape(3,3)[2,2],-1,1)))
        self.max_tilt=max(self.max_tilt,tilt);self.max_contacts=max(self.max_contacts,self.data.ncon)
        self.contact_frames+=int(self.data.ncon>0);self.frame_count+=1
        self.trace.append([round(self.data.time,5),*self.data.qpos.tolist(),int(self.data.ncon),tilt])

    def _indices(self,id):
        if id==121:return list(range(12))
        if 1<=id<=12:return [id-1]
        raise ValueError(f'舵机 ID {id} 不存在，模型使用 1–12')

    def _handle(self,line):
        fields=line.split();op=fields[0]
        if op=='B':return 0
        if op=='E':self.setup_finished=True;self.log('setup() 已执行完毕，继续执行 loop()。');return 0
        if op in ['D','U']:
            self._advance(float(fields[1])/(1000 if op=='D' else 1e6));return 0
        if op=='T':self._advance(.001);return self.data.time*1000
        if op in ['V','R','P']:
            # Polling Arduino serial loops still allow simulated time to pass.
            self._advance(.001)
            with self.lock:
                if op=='V':return len(self.serial_rx)
                if op=='P':return self.serial_rx[0] if self.serial_rx else -1
                return self.serial_rx.popleft() if self.serial_rx else -1
        if op=='S':
            n,steps=int(fields[1]),max(1,int(fields[2]))
            if len(fields)!=3+2*n:raise ValueError('舵机命令长度错误')
            for k in range(n):
                id=int(fields[3+2*k]);angle=float(fields[4+2*k])
                if not math.isfinite(angle):raise ValueError(f'舵机 {id} 收到 NaN/Inf；请检查 INO 的逆解工作空间')
                clipped=float(np.clip(angle,0,275))
                if clipped!=angle:
                    self.clamp_count+=1
                    if self.clamp_count<=3:self.log(f'舵机 {id} 目标 {angle:.2f}° 超出 0–275°，按原库截断。')
                for j in self._indices(id):
                    self.qstart[j]=self.command[j]
                    self.qtarget[j]=math.radians(clipped-self.zero[j])*SIGNS[j]
                    self.start_time[j]=self.data.time
                    self.duration[j]=max(steps*.01,abs(self.qtarget[j]-self.qstart[j])/math.radians(self.params['servo_speed_deg_s']))
                    self.enabled[j]=True
                self.command_count+=1
            return 0
        if op=='G':
            id,para=map(int,fields[1:]);j=self._indices(id)[0]
            self._advance(.002)
            actual=self.zero[j]+math.degrees(self.data.qpos[7+j])*SIGNS[j]
            target=self.zero[j]+math.degrees(self.qtarget[j])*SIGNS[j]
            return {0:actual,1:id,2:actual,3:target,4:max(0,(self.start_time[j]+self.duration[j]-self.data.time)/.01)}.get(para,-1)
        if op=='M':
            id,mode=map(int,fields[1:])
            if mode not in [1,2,3]:raise ValueError('当前不支持舵机轮子模式')
            for j in self._indices(id):
                self.enabled[j]=mode==2
                self.qtarget[j]=self.qstart[j]=self.data.qpos[7+j];self.duration[j]=0
            return 0
        if op in ['I','A']:
            self._advance(.001)
            return (self.digital if op=='I' else self.analog).get(int(fields[1]),0)
        if op=='O':return 0
        raise ValueError(f'未知仿真指令：{op}')

    def _run(self):
        process=self.process;self.pending_time=0.;self.last_sample=-1
        self._sample()
        reader=threading.Thread(target=self._stderr,args=(process,),daemon=True);reader.start()
        selector=selectors.DefaultSelector();selector.register(process.stdout,selectors.EVENT_READ)
        last_rpc=time.monotonic()
        try:
            while not self.stop_event.is_set():
                if not self._wait_unpaused():break
                events=selector.select(.2)
                if not events:
                    if process.poll() is not None:break
                    if time.monotonic()-last_rpc>10:raise ValueError('INO 连续 10 秒未调用仿真接口，可能存在死循环')
                    continue
                line=process.stdout.readline()
                if not line:break
                answer=self._handle(line)
                last_rpc=time.monotonic()
                if self.stop_event.is_set():break
                process.stdin.write(str(float(answer))+'\n');process.stdin.flush()
            if self.status!='error':
                if process.poll() not in [None,0,-15]:raise ValueError(f'INO 进程退出，状态码 {process.returncode}')
                self.status='finished' if self.data.time>=self.limit else 'stopped'
        except Exception as exc:
            self.error=str(exc);self.status='error';self.log(self.error)
        finally:
            selector.close()
            if process.poll() is None:
                process.terminate()
                try:process.wait(timeout=2)
                except subprocess.TimeoutExpired:process.kill();process.wait()
            reader.join(timeout=1)
            self._sample();self.save_report()

    def report(self):
        pos=self.data.qpos[:3]
        return dict(name=self.name,source_sha256=self.source_hash,status=self.status,error=self.error,
                    simulated_seconds=float(self.data.time),setup_finished=self.setup_finished,
                    servo_commands=self.command_count,servo_clamps=self.clamp_count,
                    initial_xyz_m=self.initial_position.tolist(),final_xyz_m=pos.tolist(),
                    displacement_xyz_m=(pos-self.initial_position).tolist(),
                    horizontal_displacement_m=float(np.linalg.norm(pos[:2]-self.initial_position[:2])),
                    final_horizontal_speed_m_s=float(np.linalg.norm(self.data.qvel[:2])),
                    final_joint_speed_max_rad_s=float(np.max(np.abs(self.data.qvel[6:]))),
                    servo_integration='MuJoCo native position actuator, implicit velocity feedback',
                    maximum_tilt_deg=self.max_tilt,maximum_contacts=int(self.max_contacts),
                    contact_sample_fraction=self.contact_frames/max(1,self.frame_count),
                    ground_friction_history=list(self.friction_history),
                    serial_inputs=list(self.serial_input_history),
                    finite_state=bool(np.all(np.isfinite(self.data.qpos))),physics=self.params)

    def save_report(self):
        if self.run_dir:
            (self.run_dir/'report.json').write_text(json.dumps(self.report(),indent=2,ensure_ascii=False))
            columns=['time','base_x','base_y','base_z','quat_w','quat_x','quat_y','quat_z']+[f'q{i}' for i in range(1,13)]+['contacts','tilt_deg']
            np.savetxt(self.run_dir/'trajectory.csv',np.array(self.trace),delimiter=',',header=','.join(columns),comments='')

    def snapshot(self):
        with self.lock:
            poses={self.model.body(i).name:body_transform(self.data,i).T.reshape(-1).tolist() for i in range(1,self.model.nbody)}
            feet=[]
            for i in range(1,5):
                gid=self.model.geom(f'foot_{i}').id
                touching=any(gid in [c.geom1,c.geom2] and self.model.geom('ground').id in [c.geom1,c.geom2] for c in self.data.contact)
                feet.append(dict(position=self.data.geom_xpos[gid].tolist(),contact=touching))
            return dict(status='paused' if self.paused and self.status=='running' else self.status,
                        time=round(self.data.time,3),name=self.name,setup_finished=self.setup_finished,
                        position=self.data.qpos[:3].tolist(),joint_deg=np.degrees(self.data.qpos[7:]).tolist(),
                        target_deg=np.degrees(self.qtarget).tolist(),contacts=int(self.data.ncon),
                        poses=poses,logs=list(self.logs),error=self.error,speed=self.speed,
                        ground_friction=self.params.get('ground_friction',1.0),
                        serial_pending_bytes=len(self.serial_rx),
                        base_speed_m_s=float(np.linalg.norm(self.data.qvel[:2])),feet=feet,
                        supporting_feet=sum(f['contact'] for f in feet),
                        run_dir=str(self.run_dir) if self.run_dir else None,commands=self.command_count)

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description='Run a local INO in headless MuJoCo')
    parser.add_argument('ino',type=Path);parser.add_argument('--seconds',type=float,default=12)
    parser.add_argument('--realtime',action='store_true')
    args=parser.parse_args();sim=Simulation()
    sim.start(args.ino.read_text(),args.ino.name,args.seconds,args.realtime)
    sim.thread.join();print(json.dumps(sim.report(),indent=2,ensure_ascii=False))
    print(f'Artifacts: {sim.run_dir}')
    raise SystemExit(1 if sim.status=='error' else 0)
