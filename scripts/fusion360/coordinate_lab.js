import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { initSync, MotionSession, version } from 'ansatz';

const $ = id => document.getElementById(id);
const {examples, gallery, spatial} = JSON.parse($('scenes').textContent);
if (!gallery) document.querySelectorAll('nav a[href^="index"]').forEach(a=>a.remove());
if (!spatial) document.querySelector('nav a[href="stage-5.html"]').remove();
const axisName = {rotation:'绕轴旋转', slide:'轴向滑动', u:'平移 U', v:'平移 V',
  rx:'绕 X', ry:'绕 Y', rz:'绕 Z', null:'转角'};
const reasons = {singular:'闭环奇异边界', locked_coordinate:'闭环锁定此坐标', joint_limit:'关节限位', step_too_large:'运动步长过大',
  branch_change:'检测到跳支', not_converged:'未收敛', budget:'已达计算预算'};
const rad = Math.PI/180;
const scale = axis=>['slide','u','v'].includes(axis) ? .1 : rad;
const format = (v,axis)=>+v.toFixed(2)+(scale(axis)===rad?'°':' mm');
const on = id=>$(id).getAttribute('aria-pressed')==='true';
const press = (id,value)=>$(id).setAttribute('aria-pressed',String(value));
const row = (label,v)=>'<div class="row"><span>'+label+'</span><strong>'+v+'</strong></div>';
const vec = (...v)=>new T.Vector3(...v);
function read(env) {
  if (!env.ok) throw new Error(env.error.message);
  return env.result;
}
function button(id,label,fn,active) {
  const b=document.createElement('button');
  b.textContent=label;
  if (active!==undefined) b.setAttribute('aria-pressed',String(active));
  b.onclick=()=>action(fn);
  $(id).append(b);
  return b;
}

const area=$('viewport');
const renderer=new T.WebGLRenderer({alpha:true,antialias:true});
renderer.setPixelRatio(Math.min(2,devicePixelRatio));
area.append(renderer.domElement);
renderer.domElement.setAttribute('aria-label','三维装配体，可拖动旋转和缩放');
const world=new T.Scene(), camera=new T.OrthographicCamera();
let orbit;
const render=()=>renderer.render(world,camera);
const key=new T.DirectionalLight(0xfff7ee,2.38);
const fill=new T.DirectionalLight(0xe6f2ff,1.53);
world.add(key,fill,key.target,fill.target,new T.HemisphereLight(0xf7fbff,0xc5d6e3,1.67));

let scene,control,axis,lo,hi,session,report,result,initialDof,applied;
let playing=false,sign=1,last=0,framing;
const bodies=new Map(), assembly=new T.Group(), guides=new T.Group();
world.add(assembly,guides);
const marker=new T.Mesh(new T.SphereGeometry(1,20,14),
  new T.MeshStandardMaterial({color:0xffbf22,emissive:0x6b3d00,depthTest:false}));
const trail=new T.Line(new T.BufferGeometry(),
  new T.LineBasicMaterial({color:0xb9521c,transparent:true,opacity:.93,depthTest:false}));
const fromCenter=new T.Line(new T.BufferGeometry(),
  new T.LineBasicMaterial({color:0xc3820e,transparent:true,opacity:.9,depthTest:false}));
marker.material.transparent=true;
marker.renderOrder=6; fromCenter.renderOrder=4; trail.renderOrder=5;
guides.add(marker,trail,fromCenter);
const points=[], helper=new T.Object3D();
function pose(g,e) {
  const {translation:t,rotation:r}=e.geometry.pose;
  g.position.set(t.x,t.y,t.z);
  const w=vec(...r.vector),angle=w.length();
  if (angle===0) g.quaternion.identity();
  else g.quaternion.setFromAxisAngle(w.normalize(),angle);
}
function setup() {
  // OrbitControls captures the camera's up axis at creation. Gallery models
  // have different installation frames, so update both together.
  orbit?.dispose();
  camera.up.set(...scene.up);
  orbit=new OrbitControls(camera,renderer.domElement);
  orbit.minZoom=.2; orbit.maxZoom=12;
  orbit.addEventListener('change',render);
  assembly.traverse(o=>{o.geometry?.dispose(); o.material?.dispose();});
  assembly.clear(); bodies.clear();
  for (const e of scene.input.model.entities) {
    const body=new T.Group();
    bodies.set(e.id,body);
    assembly.add(body);
  }
  for (const p of scene.parts) {
    const geo=new T.BufferGeometry();
    geo.setAttribute('position',new T.Float32BufferAttribute(p.positions,3));
    geo.setIndex(p.indices);
    const mesh=new T.Mesh(geo,new T.MeshStandardMaterial({flatShading:true,metalness:.2,
      roughness:.49,side:T.DoubleSide,polygonOffset:true,polygonOffsetFactor:1,polygonOffsetUnits:1}));
    mesh.add(new T.LineSegments(new T.EdgesGeometry(geo,35),
      new T.LineBasicMaterial({color:0x1b3747,transparent:true,opacity:.32})));
    mesh.userData=p;
    bodies.get(p.entity).add(mesh);
  }
}
function colorize() {
  const moving=new Set(scene.controls.map(c=>c.group));
  for (const body of bodies.values()) for (const mesh of body.children) {
    const {group,entity}=mesh.userData, active=group===control.group;
    const backdrop=scene.context.includes(group);
    const ghost=on('shell')&&!active || backdrop;
    const m=mesh.material;
    m.color.set(active?0xe87521:moving.has(group)?0x008c81:backdrop?
      0xabbac7:entity%2?0x647e96:0x92a9bd);
    if (m.transparent!==ghost) m.needsUpdate=true;
    Object.assign(m,{transparent:ghost,opacity:backdrop ? .25:ghost ? .15:1,depthWrite:!ghost});
    mesh.children[0].material.opacity=ghost ? .1:.32;
  }
  render();
}
function resize() {
  const w=area.clientWidth,h=area.clientHeight;
  if (!framing || !w || !h) return;
  const a=w/h,f=Math.max(framing[1],framing[0]/a)/2;
  Object.assign(camera,{left:-f*a,right:f*a,top:f,bottom:-f});
  camera.updateProjectionMatrix();
  renderer.setSize(w,h,false);
  render();
}
function home() {
  const reversed=isLoop() && control.id===1 && result?.branches[0]?.side===-1;
  const focus=on('focus'), center=vec(...(focus?control.origin:reversed?[-2,1,0]:scene.center));
  const v=vec(...scene.view).normalize();
  framing=focus?[scene.focus,scene.focus]:reversed?[37,18]:scene.size;
  camera.up.set(...scene.up);
  camera.position.copy(center).addScaledVector(v,130);
  camera.near=.001; camera.far=300; camera.zoom=1;
  camera.lookAt(center);
  orbit.target.copy(center);
  const right=vec(1,0,0).applyQuaternion(camera.quaternion), top=vec(0,1,0).applyQuaternion(camera.quaternion);
  key.target.position.copy(center); fill.target.position.copy(center);
  key.position.copy(center).add(v).addScaledVector(top,1.5).addScaledVector(right,-1.1);
  fill.position.copy(center).addScaledVector(top,.46).addScaledVector(right,1.5).addScaledVector(v,-.3);
  orbit.update();
  resize();
}
function line(object,path) {
  object.visible=path.length>1;
  object.geometry.dispose();
  object.geometry=new T.BufferGeometry().setFromPoints(path);
}
// Every witness belongs to a moving rigid body. Retain accepted substeps
// even when one pointer event spans much of a turn.
function draw(frames,reset=false) {
  for (const e of report.entities) pose(bodies.get(e.id),e);
  if (reset) points.length=0;
  for (const frame of frames) {
    pose(helper,frame.report.entities.find(e=>e.id===control.entity));
    const pt=vec(...control.marker).applyQuaternion(helper.quaternion).add(helper.position);
    if (!points.length || points.at(-1).distanceTo(pt)>1e-5) points.push(pt);
  }
  if (points.length>320) points.splice(0,points.length-320);
  marker.position.copy(points.at(-1));
  marker.scale.setScalar(scene.focus*.0105);
  line(trail,points);
  const parent=bodies.get(control.reference);
  line(fromCenter,[vec(...control.pivot).applyQuaternion(parent.quaternion).add(parent.position),marker.position]);
  render();
}

const isLoop=()=>scene.key==='rccr';
const manual=()=>isLoop() && axis===null;
const locked=()=>isLoop() && axis===control.probe;
const piston=()=>isLoop() && control.id===8 && axis==='slide';
const swing=()=>isLoop() && control.id===6;
const phase=id=>result.phases.find(v=>v.constraint_id===id).value/rad;
const measured=name=>read(session.coordinateValue(control.id,name))/scale(name);
function display(ms) {
  const stop=result?.stopped;
  const active=report.coordinates||[];
  $('state').className='status'+(stop?' stop':'');
  $('state').textContent=stop?reasons[stop]+' · 保留合法姿态':
    result?.reached?'目标已到达':'初始装配已求解';
  applied=manual()?phase(control.id):measured(axis);
  const goal=result?.requested!==undefined ? result.requested/scale(axis):applied;
  $('drive').value=goal;
  $('value').textContent=format(goal,axis);
  $('coordinate').textContent=axisName[axis]+' · 实测';
  $('actual').textContent=format(applied,axis);
  if (isLoop()) {
    const branch=result.branches[0];
    if (!locked() && (branch?.kind!=='rccr' || !branch.side)) throw new Error('未识别 RCCR 闭环。请更新 WASM 构建。');
    let values='';
    if (control.id!==1) values+=row('飞轮 · Rev1',format(phase(1),null));
    if (control.id!==6) values+=row('缸体 · Rev6',format(phase(6),null));
    if (manual()) values+=row('活塞行程 · Cyl8',format(10*read(session.coordinateValue(8,'slide')),'slide'));
    if (branch) values+=row((manual()?'':branch.side>0?'正':'负')+'分支余量',branch.margin.toFixed(5));
    $('values').innerHTML=values;
    if (manual()) for (const b of $('branches').children) b.setAttribute('aria-pressed',String(+b.dataset.side===branch.side));
  } else {
    $('values').innerHTML=control.axes.map(([name])=>{
      const driven=active.some(d=>d.joint_id===control.id && d.coordinate===name);
      return row(axisName[name]+' · '+(driven?'已驱动':'自由'),format(measured(name),name));
    }).join('');
  }
  $('duration').textContent=ms.toFixed(2)+' ms';
  $('dof').textContent=initialDof+' → '+report.dof_remaining;
  $('diagnostics').innerHTML=row('最大残差',report.max_residual.toExponential(2))+
    row('接受子步 / 重试',(result?.steps??0)+' / '+(result?.retries??0))+
    row('实例 / 刚性组',report.entities.length+' / '+scene.groups);
}
function initialize(side) {
  const start=performance.now();
  const next=new MotionSession(scene.input);
  let snapshot,path;
  try {
    snapshot=read(next.snapshot());
    if (snapshot.outcome!=='converged') throw new Error('初始装配未收敛');
    if (isLoop()) {
      if (side) read(next.selectBranches(control.id,[side]));
      path=read(manual()?next.driveTrace(control.id,0):next.driveCoordinateTrace(control.id,axis,0));
      if (!path.result.reached || (side && path.result.branches[0]?.side!==side))
        throw new Error('无法到达指定分支');
    }
  } catch (e) { next.free(); throw e; }
  session?.free(); session=next;
  initialDof=snapshot.dof_remaining;
  result=path?.result;
  report=result?.report||snapshot;
  const ms=performance.now()-start;
  draw([{report}],true);
  display(ms);
}
function drive(v) {
  const start=performance.now();
  const path=read(manual()?session.driveTrace(control.id,v*rad):
    session.driveCoordinateTrace(control.id,axis,v*scale(axis)));
  const ms=performance.now()-start;
  result=path.result;
  report=result.report;
  if (!result.reached) pause();
  draw(path.frames);
  display(ms);
}
function direction(d) {
  sign=d;
  $('reverse').dataset.sign=d;
  $('reverse').querySelector('span').textContent=d>0?'正向':'反向';
}
function pause() {
  playing=false;
  press('play',false);
  $('play').setAttribute('aria-label','播放');
}
function action(fn) {
  try {fn();}
  catch (e) {
    pause();
    $('state').textContent=e?.error?.message||e.message||String(e);
    $('state').className='status error';
  }
}
function jump(v) {
  pause();
  action(()=>drive(v));
}
function selectAxis(index) {
  pause();
  [axis,lo,hi]=control.axes[index];
  Object.assign($('drive'),{min:lo,max:hi});
  $('ticks').replaceChildren(...[lo,hi].map(v=>{
    const span=document.createElement('span'); span.textContent=format(v,axis); return span;
  }));
  $('axes').replaceChildren();
  $('axes').hidden=manual();
  $('branches').hidden=!manual();
  if (!manual()) control.axes.forEach(([name],i)=>{
    const label=axisName[name]+(control.probe===name?' · 锁定':'');
    button('axes',label,()=>selectAxis(i),i===index);
  });
  $('actions').replaceChildren();
  for (const value of swing()?[-1,22,35]:piston()?[-31,12,20]:[lo,hi]) {
    const probe=(swing()||piston())&&value===hi;
    const b=button('actions',(probe?'越界 ':locked()?'尝试 ':'')+format(value,axis),()=>jump(value));
    if (probe) b.className='probe';
  }
  $('hint').textContent=manual()?'切换分支会在零位重新装配。':
    locked()?'尝试非零目标，检查内核报告的闭环锁定状态。':
    isLoop()?'自动保持零位分支。改换驱动会重置装配。':'保留其他坐标的目标，归零仅影响当前坐标。';
  direction(hi===0?-1:1);
  if (!session || isLoop()) initialize();
  else {
    result=undefined;
    draw([{report}],true);
    display(0);
    $('state').textContent='已读取当前姿态';
  }
}
function selectJoint() {
  control=scene.controls[+$('joint').value];
  $('branches').replaceChildren();
  if (isLoop() && control.axes[0][0]===null) for (const side of [1,-1]) {
    const b=button('branches',side>0?'正分支 ＋':'负分支 −',()=>{pause(); initialize(side); home();},false);
    b.dataset.side=side;
  }
  selectAxis(0);
  colorize();
  if (on('focus') || isLoop()) home();
}
function select() {
  pause();
  session?.free(); session=undefined;
  scene=examples.find(e=>e.key===location.hash.slice(1))||examples[0];
  $('title').textContent=scene.title;
  $('code').textContent=scene.kind+'　/　'+scene.id;
  $('description').textContent=scene.description;
  $('note').textContent=scene.note;
  $('clear').textContent=isLoop()?'重置装配':'释放全部驱动';
  for (const b of $('pick').children) b.setAttribute('aria-pressed',String(b.dataset.key===scene.key));
  $('joint').replaceChildren(...scene.controls.map((c,i)=>new Option(c.label,String(i))));
  $('joint').disabled=scene.controls.length===1;
  press('shell',false); press('focus',false);
  setup(); selectJoint();
  if (!isLoop()) home();
}
function animate(now) {
  if (playing && now-last>=30) action(()=>{
    const [a,b]=swing()?[-1,25]:piston()?[-31,12]:[lo,hi];
    if (applied>=b-1e-6) direction(-1);
    if (applied<=a+1e-6) direction(1);
    const delta=(b-a)*Math.min(now-last,80)/(b-a>500?10000:5200);
    last=now;
    drive(Math.min(b,Math.max(a,applied+sign*delta)));
  });
  requestAnimationFrame(animate);
}
for (const item of examples) {
  const b=button('pick',item.title,()=>{location.hash=item.key;},false);
  b.dataset.key=item.key;
}
$('joint').onchange=()=>action(selectJoint);
$('drive').oninput=()=>jump(+$('drive').value);
$('zero').onclick=()=>jump(0);
$('clear').onclick=()=>action(()=>{pause(); initialize(); if (isLoop()) home();});
$('focus').onclick=()=>{press('focus',!on('focus')); home();};
$('home').onclick=()=>{press('focus',false); home();};
$('guide').onclick=()=>{guides.visible=!guides.visible; press('guide',guides.visible); render();};
$('shell').onclick=()=>{press('shell',!on('shell')); colorize();};
$('reverse').onclick=()=>direction(-sign);
$('play').onclick=()=>{
  if (playing) {pause();return;}
  playing=true;
  last=performance.now();
  press('play',true);
  $('play').setAttribute('aria-label','暂停');
};
action(()=>{
  initSync({module:Uint8Array.from(atob($('wasm').textContent),c=>c.charCodeAt(0))});
  $('version').textContent='WASM '+version();
  select();
  addEventListener('hashchange',()=>action(select));
  document.addEventListener('visibilitychange',()=>{if(document.hidden) pause();});
  new ResizeObserver(resize).observe(area);
  requestAnimationFrame(animate);
});
