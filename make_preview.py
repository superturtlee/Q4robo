"""Generate offline interactive viewer and rendered orthographic views."""
from pathlib import Path
import json
import vtk
from PIL import Image, ImageDraw, ImageFont
import kinematics as kin

ROOT=Path(__file__).resolve().parent
D=json.loads((ROOT/'preview/mesh_data.json').read_text())
renderer=vtk.vtkRenderer()
renderer.SetBackground(0.91,0.93,0.95)
window=vtk.vtkRenderWindow()
window.SetOffScreenRendering(1)
window.SetSize(1500,1200)
window.SetMultiSamples(8)
window.AddRenderer(renderer)
for part in D['parts']:
    points=vtk.vtkPoints()
    v=part['vertices']
    for i in range(0,len(v),3): points.InsertNextPoint(*v[i:i+3])
    cells=vtk.vtkCellArray(); ix=part['indices']
    for i in range(0,len(ix),3):
        cells.InsertNextCell(3)
        for n in ix[i:i+3]:cells.InsertCellPoint(n)
    data=vtk.vtkPolyData(); data.SetPoints(points);data.SetPolys(cells)
    normals=vtk.vtkPolyDataNormals(); normals.SetInputData(data)
    normals.SetFeatureAngle(40);normals.SplittingOn();normals.Update()
    mapper=vtk.vtkPolyDataMapper();mapper.SetInputConnection(normals.GetOutputPort())
    actor=vtk.vtkActor();actor.SetMapper(mapper)
    prop=actor.GetProperty();prop.SetColor(*D['colors'][part['material']])
    prop.SetInterpolationToPhong();prop.SetAmbient(.25);prop.SetDiffuse(.7);prop.SetSpecular(.3);prop.SetSpecularPower(35)
    renderer.AddActor(actor)

camera=renderer.GetActiveCamera();camera.ParallelProjectionOn()
def render(name,pos,up,scale,target=(0,0,15)):
    camera.SetPosition(*pos);camera.SetFocalPoint(*target);camera.SetViewUp(*up);camera.SetParallelScale(scale)
    renderer.ResetCameraClippingRange();window.Render()
    snap=vtk.vtkWindowToImageFilter();snap.SetInput(window);snap.SetInputBufferTypeToRGB();snap.ReadFrontBufferOff();snap.Update()
    writer=vtk.vtkPNGWriter();writer.SetFileName(str(ROOT/'preview'/name));writer.SetInputConnection(snap.GetOutputPort());writer.Write()
render('isometric.png',(760,-1000,860),(0,0,1),205)
render('top.png',(0,0,1000),(0,1,0),180,(0,0,0))
render('front.png',(0,-1100,15),(0,0,1),180)

font_path='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
font=ImageFont.truetype(font_path,30)
small=ImageFont.truetype(font_path,22)
sheet=Image.new('RGB',(2300,1500),'#e8edf2');draw=ImageDraw.Draw(sheet)
draw.text((65,30),'Q4 四足机器人 · 运动学尺寸修正版',font=font,fill='#1d2938')
draw.text((65,80),'单位 mm  |  关节中心距依据资源包代码  |  四轴对称  |  STEP 装配',font=small,fill='#556476')
iso=Image.open(ROOT/'preview/isometric.png');iso.thumbnail((1500,1200));sheet.paste(iso,(0,180))
top=Image.open(ROOT/'preview/top.png');top.thumbnail((790,650));sheet.paste(top,(1490,155))
front=Image.open(ROOT/'preview/front.png');front.thumbnail((790,650));sheet.paste(front,(1490,825))
draw.text((1550,130),'俯视 · 4 条对称轴',font=small,fill='#293c50')
draw.text((1550,810),'正视',font=small,fill='#293c50')
draw.text((65,1420),'腿根中心距 110 × 110  |  连杆 36.5 / 100 / 123  |  足尖 (±150, ±150, −50)  |  尖足 + 橡胶缓冲',font=small,fill='#556476')
sheet.save(ROOT/'preview/overview.png')

three=(ROOT/'preview/vendor/three.min.js').read_text()
orbit=(ROOT/'preview/vendor/OrbitControls.js').read_text()
template='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>Q4 四足机器人 · 3D 模型</title>
<style>body{margin:0;background:#e8edf2;font:14px system-ui;color:#1c2d40}canvas{display:block}#ui{position:absolute;top:24px;left:24px;background:#fffE;padding:20px 24px;border-radius:14px;box-shadow:0 6px 35px #27374718;max-width:340px}h1{font-size:21px;margin:0 0 8px}p{line-height:1.6;color:#57687a}button{background:#edf2f7;border:1px solid #cbd5df;border-radius:6px;padding:7px 12px;margin:3px;cursor:pointer}label{display:block;margin:10px 0}input{vertical-align:middle}#footer{position:absolute;bottom:18px;left:24px;color:#57687a;font-size:12px}</style>
<div id="ui"><h1>Q4 · 运动学尺寸修正版</h1><p>腿根中心距 110 × 110 mm<br>髋偏置 / 大腿 / 膝至足尖：36.5 / 100 / 123 mm<br>四条俯视对称轴 · 足尖 Z = −50 mm</p>
<button onclick="view('iso')">立体</button><button onclick="view('top')">俯视</button><button onclick="view('front')">正视</button>
<label><input id="cover" type="checkbox" checked> 显示上层底盘</label>
<label><input id="axes" type="checkbox"> 显示四条对称轴</label>
<label>分解展示 <input id="explode" type="range" min="0" max="100" value="0"></label>
<p>拖动旋转 · 滚轮缩放 · 右键平移</p><small>运动学尺寸取自代码；外壳、板厚、安装孔位仍为参考几何。</small></div>
<div id="footer">STEP 保留独立实体；此页面用于外观与装配查看。可离线打开。</div>
<script>__THREE__</script><script>__ORBIT__</script><script>
const data=__DATA__;
const scene=new THREE.Scene();scene.background=new THREE.Color(0xe8edf2);
const camera=new THREE.PerspectiveCamera(38,innerWidth/innerHeight,1,6000);camera.up.set(0,0,1);
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setSize(innerWidth,innerHeight);renderer.setPixelRatio(Math.min(devicePixelRatio,2));document.body.appendChild(renderer.domElement);
renderer.outputEncoding=THREE.sRGBEncoding;
scene.add(new THREE.HemisphereLight(0xffffff,0x738498,1.1));
for(const pos of [[500,-600,900],[-600,200,500]]){const light=new THREE.DirectionalLight(0xffffff,.65);light.position.set(...pos);scene.add(light)}
const controls=new THREE.OrbitControls(camera,renderer.domElement);controls.target.set(0,0,15);controls.enableDamping=true;
const meshes=[];
for(const part of data.parts){const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(part.vertices,3));g.setIndex(part.indices);g.computeVertexNormals();
const c=data.colors[part.material];const m=new THREE.MeshStandardMaterial({color:new THREE.Color(...c),roughness:.48,metalness:part.material==='rubber'?.05:.3});const mesh=new THREE.Mesh(g,m);mesh.userData=part;mesh.name=part.name;scene.add(mesh);meshes.push(mesh)}
const axes=new THREE.Group();scene.add(axes);axes.visible=false;
for(let i=0;i<4;i++){let a=i*Math.PI/4;let pts=[new THREE.Vector3(-230*Math.cos(a),-230*Math.sin(a),21),new THREE.Vector3(230*Math.cos(a),230*Math.sin(a),21)];let g=new THREE.BufferGeometry().setFromPoints(pts);let l=new THREE.Line(g,new THREE.LineDashedMaterial({color:i%2?0xd19027:0x237fa8,dashSize:12,gapSize:7}));l.computeLineDistances();axes.add(l)}
function view(v){const positions={iso:[500,-650,550],top:[0,0,800],front:[0,-800,15]};camera.position.set(...positions[v]);camera.up.set(...(v==='top'?[0,1,0]:[0,0,1]));controls.target.set(0,0,15);controls.update()}
view('iso');
document.getElementById('cover').onchange=e=>{for(const m of meshes)if(['top_plate','center_cover','center_inlay'].includes(m.name)||m.name.startsWith('top_bolt')||m.name.startsWith('body_bolt'))m.visible=e.target.checked};
document.getElementById('axes').onchange=e=>axes.visible=e.target.checked;
document.getElementById('explode').oninput=e=>{let d=+e.target.value;for(const m of meshes){m.position.set(0,0,0);if(m.userData.group.startsWith('leg_')){let a=data.leg_angles_rad[+m.userData.group.slice(4)-1];m.position.set(d*Math.cos(a),d*Math.sin(a),0)}else if(['top_plate','center_cover','center_inlay'].includes(m.name)||m.name.startsWith('top_bolt')||m.name.startsWith('body_bolt'))m.position.z=d*.8;else if(m.name==='bottom_plate')m.position.z=-d*.4}};
onresize=()=>{camera.aspect=innerWidth/innerHeight;camera.updateProjectionMatrix();renderer.setSize(innerWidth,innerHeight)};
function animate(){requestAnimationFrame(animate);controls.update();renderer.render(scene,camera)}animate();
</script></html>'''
html=template.replace('__THREE__',three).replace('__ORBIT__',orbit).replace('__DATA__',json.dumps(D,separators=(',',':')))
(ROOT/'preview/viewer.html').write_text(html)
print('Preview images and offline viewer generated.')

# Dimensioned reference diagram: every labeled length comes from source code.
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np
fp=FontProperties(fname=font_path)
plt.rcParams['axes.unicode_minus']=False
fig,axs=plt.subplots(1,2,figsize=(15,7),layout='constrained')
fig.suptitle('运动学尺寸与坐标基准（mm）',fontproperties=fp,fontsize=20)
ax=axs[0]
hips=kin.HIP_CENTERS[:,:2];feet=kin.DEFAULT_TARGETS[:,:2]
order=[0,1,3,2,0]
ax.plot(hips[order,0],hips[order,1],color='#52788e',lw=2)
ax.scatter(hips[:,0],hips[:,1],color='#e0ad25',s=65,zorder=5)
ax.scatter(feet[:,0],feet[:,1],color='#488323',s=45,zorder=5)
for i,(h,f) in enumerate(zip(hips,feet),1):
    ax.plot([h[0],f[0]],[h[1],f[1]],'--',color='#78909c')
    ax.annotate(f'O{i} ({h[0]:.0f}, {h[1]:.0f})',h,xytext=(4,8),textcoords='offset points',fontsize=9)
ax.annotate('',(-55,-80),(55,-80),arrowprops=dict(arrowstyle='<->',color='#263e54'))
ax.text(0,-97,'b = 110',ha='center',fontsize=12)
ax.annotate('',(-82,-55),(-82,55),arrowprops=dict(arrowstyle='<->',color='#263e54'))
ax.text(-97,0,'a = 110',va='center',rotation=90,fontsize=12)
ax.axhline(0,color='#c9d3db',lw=.8);ax.axvline(0,color='#c9d3db',lw=.8)
ax.set(xlim=(-180,180),ylim=(-180,180),xlabel='Body X',ylabel='Body Y',aspect='equal')
ax.set_title('俯视：110 是腿根中心距，非底盘外廓',fontproperties=fp,fontsize=13)
ax=axs[1]
q=kin.pose()[0];l0,l1,l2=kin.L
pts=np.array([[0,0],[l0,0],[l0+l1*np.cos(q[1]),l1*np.sin(q[1])],
              [kin.fk_local(q)[0],kin.fk_local(q)[2]]])
ax.plot(pts[:,0],pts[:,1],'-o',color='#263e54',lw=4,markersize=7)
for i,label in enumerate(['L[0] = 36.5','L[1] = 100','L[2] = 123']):
    mid=(pts[i]+pts[i+1])/2
    offset=[(0,-18),(-25,12),(22,5)][i]
    ax.annotate(label,mid,xytext=offset,textcoords='offset points',ha='center',fontsize=12,color='#146488',bbox=dict(facecolor='white',edgecolor='none',alpha=.8))
for p,label,offset in zip(pts,['髋原点','肩关节','膝关节','橡胶足尖接触点'],[(-8,12),(4,-30),(-10,12),(-30,-20)]):
    ax.annotate(label,p,xytext=offset,textcoords='offset points',fontproperties=fp,fontsize=10)
ax.axhline(-50,color='#6b914d',ls='--',lw=1)
ax.axhline(0,color='#c9d3db',lw=.8)
ax.text(5,-67,f'θ1 = 0°    θ2 = {np.degrees(q[1]):.4f}°    θ3 = {np.degrees(q[2]):.4f}°',fontsize=10)
ax.set(xlim=(-15,190),ylim=(-80,100),xlabel='Leg radial x',ylabel='Body Z',aspect='equal')
ax.set_title('侧视：代码 α 分支；123 包含橡胶足尖',fontproperties=fp,fontsize=13)
for ax in axs:
    ax.spines[['top','right']].set_visible(False)
    ax.grid(alpha=.15)
fig.savefig(ROOT/'preview/kinematic_dimensions.png',dpi=180)
plt.close(fig)
