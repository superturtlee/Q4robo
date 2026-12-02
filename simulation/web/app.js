const $=id=>document.getElementById(id);
const scene=new THREE.Scene();scene.background=new THREE.Color(0xe9eef3);
scene.fog=new THREE.Fog(0xe9eef3,4,12);
const container=$('canvas'),camera=new THREE.PerspectiveCamera(40,1,.005,40);camera.up.set(0,0,1);
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.outputEncoding=THREE.sRGBEncoding;renderer.shadowMap.enabled=true;renderer.shadowMap.type=THREE.PCFSoftShadowMap;container.appendChild(renderer.domElement);
const orbit=new THREE.OrbitControls(camera,renderer.domElement);orbit.enableDamping=true;orbit.minDistance=.18;orbit.maxDistance=10;
scene.add(new THREE.HemisphereLight(0xffffff,0x6e8598,1.1));
const sun=new THREE.DirectionalLight(0xfffbf2,.9);sun.position.set(1,-1.5,3);sun.castShadow=true;sun.shadow.mapSize.set(2048,2048);sun.shadow.camera.left=-2;sun.shadow.camera.right=2;sun.shadow.camera.top=2;sun.shadow.camera.bottom=-2;sun.shadow.camera.near=.1;sun.shadow.camera.far=8;sun.shadow.bias=-.00015;scene.add(sun);scene.add(sun.target);
const fill=new THREE.DirectionalLight(0xcce8ff,.35);fill.position.set(-1,1,1);scene.add(fill);
const ground=new THREE.Mesh(new THREE.PlaneGeometry(20,20),new THREE.MeshStandardMaterial({color:0x8195a6,roughness:1}));ground.receiveShadow=true;ground.position.z=-.001;scene.add(ground);
const grid=new THREE.GridHelper(10,100,0x4e6c83,0x8299ac);grid.rotation.x=Math.PI/2;grid.position.z=.001;scene.add(grid);
const contactMarkers=Array.from({length:4},()=>{const m=new THREE.Mesh(new THREE.RingGeometry(.006,.01,32),new THREE.MeshBasicMaterial({color:0x18a86c,side:THREE.DoubleSide,transparent:true,opacity:.8}));m.visible=false;scene.add(m);return m});
const origin=new THREE.AxesHelper(.12);origin.position.z=.001;scene.add(origin);
const bodies={},meshes=[];let currentPosition=new THREE.Vector3(0,0,.052),lastPosition=currentPosition.clone(),loaded=false,lastLog='',pollBusy=false;
const pathPoints=[];const pathLine=new THREE.Line(new THREE.BufferGeometry(),new THREE.LineBasicMaterial({color:0x277d9b}));scene.add(pathLine);
let frictionInitialized=false,frictionTimer,frictionQueue=Promise.resolve();
function sendFriction(value){
  if(!Number.isFinite(value)||value<0||value>5){error('地面摩擦系数必须在 0–5 之间');return}
  $('friction').value=value;$('friction-number').value=value;
  clearTimeout(frictionTimer);
  frictionTimer=setTimeout(()=>{frictionQueue=frictionQueue.then(()=>api('/api/control',{action:'friction',value})).then(s=>{$('friction-live').textContent=`生效值：${s.ground_friction.toFixed(2)}`;clearError()}).catch(error)},120);
}
$('friction').oninput=e=>sendFriction(Number(e.target.value));
$('friction-number').onchange=e=>sendFriction(e.target.value===''?NaN:Number(e.target.value));
document.querySelectorAll('[data-friction]').forEach(b=>b.onclick=()=>sendFriction(Number(b.dataset.friction)));
function resize(){const w=container.clientWidth,h=container.clientHeight;camera.aspect=w/h;camera.updateProjectionMatrix();renderer.setSize(w,h)}
new ResizeObserver(resize).observe(container);
function view(which){const offset={iso:[.48,-.64,.48],top:[0,0,.9],front:[0,-.85,.09]}[which];camera.position.copy(currentPosition).add(new THREE.Vector3(...offset));camera.up.set(...(which==='top'?[0,1,0]:[0,0,1]));orbit.target.copy(currentPosition);orbit.update()}
document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>view(b.dataset.view));view('iso');
function animate(){requestAnimationFrame(animate);orbit.update();renderer.render(scene,camera)}animate();
async function api(path,body){const r=await fetch(path,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});let v=await r.json();if(!r.ok)throw new Error(typeof v.detail==='string'?v.detail:JSON.stringify(v));return v}
function error(e){$('error').hidden=false;$('error').textContent=e.message||String(e)}
function clearError(){$('error').hidden=true;$('error').textContent=''}
async function loadModel(){try{const d=await api('/model/visuals.json');for(const name of d.bodies){const g=new THREE.Group();g.matrixAutoUpdate=false;bodies[name]=g;scene.add(g)}for(const p of d.parts){const geometry=new THREE.BufferGeometry();geometry.setAttribute('position',new THREE.Float32BufferAttribute(p.vertices,3));geometry.setIndex(p.indices);geometry.computeVertexNormals();const material=new THREE.MeshStandardMaterial({color:new THREE.Color(...d.colors[p.material]),roughness:.5,metalness:p.material==='rubber'?.03:.3});const mesh=new THREE.Mesh(geometry,material);mesh.castShadow=true;mesh.receiveShadow=true;mesh.name=p.name;bodies[p.body].add(mesh);meshes.push(mesh)}loaded=true;$('loading').hidden=true;await poll()}catch(e){$('loading').textContent='模型加载失败';error(e)}}
const labels={ready:'准备就绪',running:'运行中',paused:'已暂停',compiling:'正在编译',finished:'运行完成',stopped:'已停止',error:'运行出错'};
async function poll(){if(pollBusy)return;pollBusy=true;try{const s=await api('/api/state');$('connection').textContent='本地仿真已连接';$('light').style.background='#6ac5aa';$('status').textContent=labels[s.status]||s.status;$('time').innerHTML=`${s.time.toFixed(2)} <em>s</em>`;$('height').innerHTML=`${(s.position[2]*1000).toFixed(1)} <em>mm</em>`;$('distance').innerHTML=`${(Math.hypot(s.position[0],s.position[1])*1000).toFixed(1)} <em>mm</em>`;$('contact').textContent=`${s.contacts} / ${s.commands}`;$('pause').textContent=s.status==='paused'?'继续':'暂停';
$('contact').textContent=`${s.supporting_feet} / 4`;$('velocity').innerHTML=`${(s.base_speed_m_s*1000).toFixed(1)} <em>mm/s</em>`;
for(let i=0;i<4;i++){contactMarkers[i].visible=s.feet[i].contact;contactMarkers[i].position.set(s.feet[i].position[0],s.feet[i].position[1],.0015)}
$('friction-live').textContent=`生效值：${s.ground_friction.toFixed(2)}`;if(!frictionInitialized){$('friction').value=s.ground_friction;$('friction-number').value=s.ground_friction;frictionInitialized=true}
lastPosition.copy(currentPosition);currentPosition.set(...s.position);if($('follow').checked){const delta=currentPosition.clone().sub(lastPosition);camera.position.add(delta);orbit.target.add(delta)}sun.position.copy(currentPosition).add(new THREE.Vector3(1,-1.5,3));sun.target.position.copy(currentPosition);
if(loaded){for(const [name,mat] of Object.entries(s.poses)){if(bodies[name])bodies[name].matrix.fromArray(mat)}}
if(s.time===0){pathPoints.length=0;pathLine.geometry.setFromPoints(pathPoints)}else if(!pathPoints.length||pathPoints[pathPoints.length-1].distanceTo(new THREE.Vector3(s.position[0],s.position[1],.001))>.004){pathPoints.push(new THREE.Vector3(s.position[0],s.position[1],.001));if(pathPoints.length>3000)pathPoints.shift();pathLine.geometry.setFromPoints(pathPoints)}
$('joints').innerHTML=Array.from({length:4},(_,i)=>`<tr><td>L${i+1}</td>${[0,1,2].map(j=>`<td>${s.joint_deg[i*3+j].toFixed(1)} <span class="target">/ ${s.target_deg[i*3+j].toFixed(1)}</span></td>`).join('')}</tr>`).join('');
const text=s.logs.join('\n');if(text!==lastLog){$('logs').textContent=text;lastLog=text;$('logs').scrollTop=$('logs').scrollHeight}if(s.error)error(s.error);
}catch(e){$('connection').textContent='连接断开';$('light').style.background='#d68c78'}finally{pollBusy=false}}
async function chooseExample(){try{const d=await api('/api/example/'+encodeURIComponent($('example').value));$('source').value=d.source;$('filename').textContent=d.name;clearError()}catch(e){error(e)}}
$('example').onchange=chooseExample;
$('file').onchange=async e=>{const f=e.target.files[0];if(!f)return;if(f.size>1048576){error('文件不能超过 1 MB');return}$('source').value=await f.text();$('filename').textContent=f.name;clearError()};
$('run').onclick=async()=>{clearError();$('run').disabled=true;$('run').textContent='正在编译…';try{await api('/api/run',{source:$('source').value,name:$('filename').textContent,seconds:Number($('seconds').value)});await api('/api/control',{action:'speed',value:Number($('speed').value)});await poll()}catch(e){error(e)}finally{$('run').disabled=false;$('run').textContent='编译并运行'}};
$('pause').onclick=async()=>{try{await api('/api/control',{action:'pause'});await poll()}catch(e){error(e)}};
$('stop').onclick=async()=>{try{await api('/api/control',{action:'stop'});await poll()}catch(e){error(e)}};
$('reset').onclick=async()=>{try{await api('/api/control',{action:'reset'});clearError();await poll()}catch(e){error(e)}};
$('speed').onchange=()=>api('/api/control',{action:'speed',value:Number($('speed').value)}).catch(error);
$('wire').onchange=e=>meshes.forEach(m=>m.material.wireframe=e.target.checked);
for(const pin of ['pin2','pin3'])$(pin).onchange=e=>api('/api/control',{action:pin,value:e.target.checked?1:0}).catch(error);
$('report').onclick=async()=>{try{const r=await api('/api/report');const url=URL.createObjectURL(new Blob([JSON.stringify(r,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download='Q4_simulation_report.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000)}catch(e){error(e)}};
$('serial-form').onsubmit=async e=>{e.preventDefault();const text=$('serial-input').value;try{const r=await api('/api/serial',{text,ending:$('serial-ending').value});$('serial-status').textContent=`已发送 ${r.accepted_bytes} 字节，等待程序读取。`;$('serial-input').value='';clearError()}catch(e){$('serial-status').textContent=e.message;error(e)}};
async function init(){const options=await api('/api/examples');for(const o of options){const opt=document.createElement('option');opt.value=o.name;opt.textContent=o.label+' · '+o.name;$('example').appendChild(opt)}$('example').value='trot_forward.ino';await chooseExample();await loadModel();setInterval(poll,50)}init().catch(error);
