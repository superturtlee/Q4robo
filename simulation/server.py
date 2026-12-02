"""Local-only browser UI for trusted INO simulation."""
from pathlib import Path
import asyncio
import json
import threading
from contextlib import asynccontextmanager
from fastapi import FastAPI,HTTPException,Request
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel,Field
from engine import Simulation
from model import make_model,prepare_visuals

ROOT=Path(__file__).resolve().parent
sim=Simulation();control_lock=threading.Lock()
model,data,_=make_model();prepare_visuals(model,data)

@asynccontextmanager
async def lifespan(app):
    yield
    sim.stop()

app=FastAPI(lifespan=lifespan)

@app.middleware('http')
async def same_origin(request:Request,call_next):
    # A native compiler is intentionally exposed only to the local UI.
    host=request.headers.get('host','')
    if host.split(':')[0] not in ['127.0.0.1','localhost','testserver']:
        return __import__('fastapi').responses.JSONResponse({'detail':'Local access only'},status_code=403)
    if request.method=='POST':
        origin=request.headers.get('origin')
        if origin and origin not in [f'http://{host}',f'https://{host}']:
            return __import__('fastapi').responses.JSONResponse({'detail':'Origin rejected'},status_code=403)
    return await call_next(request)

@app.get('/')
def index():return FileResponse(ROOT/'web/index.html')

@app.get('/api/examples')
def examples():
    labels={'trot_forward.ino':'小跑步态','intermittent_forward.ino':'间歇步态','spin.ino':'原地转弯',
            'move_body.ino':'躯干姿态控制','show_foot_tip_body.ino':'读取足尖坐标','serial_control.ino':'串口控制示例'}
    return [dict(name=p.name,label=labels.get(p.name,p.stem)) for p in sorted((ROOT/'examples').glob('*.ino'))]

@app.get('/api/example/{name}')
def example(name:str):
    path=ROOT/'examples'/name
    if path.parent!=ROOT/'examples' or path.suffix!='.ino' or not path.is_file():raise HTTPException(404)
    return dict(name=name,source=path.read_text())

class RunRequest(BaseModel):
    source:str=Field(max_length=1_048_576)
    name:str='input.ino'
    seconds:float=Field(default=30,ge=.1,le=300)

@app.post('/api/run')
def run(payload:RunRequest):
    with control_lock:
        try:sim.start(payload.source,payload.name,payload.seconds,True)
        except Exception as exc:raise HTTPException(400,str(exc))
    return sim.snapshot()

@app.get('/api/state')
def state():return sim.snapshot()

class Control(BaseModel):
    action:str
    value:float=1

@app.post('/api/control')
def control(payload:Control):
    with control_lock:
        if payload.action=='pause':sim.paused=not sim.paused
        elif payload.action=='stop':sim.stop()
        elif payload.action=='reset':sim.reset()
        elif payload.action=='speed':sim.speed=max(.1,min(4,payload.value))
        elif payload.action=='friction':
            try:sim.set_ground_friction(payload.value)
            except ValueError as exc:raise HTTPException(400,str(exc))
        elif payload.action in ['pin2','pin3']:sim.digital[int(payload.action[-1])]=int(bool(payload.value))
        else:raise HTTPException(400,'Unknown control')
    return sim.snapshot()

@app.get('/api/report')
def report():return sim.report()

class SerialInput(BaseModel):
    text:str=Field(max_length=4096)
    ending:str='newline'

@app.post('/api/serial')
def serial_input(payload:SerialInput):
    try:count=sim.serial_send(payload.text,payload.ending)
    except ValueError as exc:raise HTTPException(400,str(exc))
    return dict(accepted_bytes=count,pending_bytes=len(sim.serial_rx))

app.mount('/static',StaticFiles(directory=ROOT/'web'),name='static')
app.mount('/model',StaticFiles(directory=ROOT/'generated'),name='model')

if __name__=='__main__':
    import argparse
    import uvicorn
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,default=8765)
    args=parser.parse_args();uvicorn.run(app,host='127.0.0.1',port=args.port)
