import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';

const $ = id => document.getElementById(id);
const {examples, gallery, helical} = JSON.parse($('scenes').textContent);
$('gallery').hidden = !gallery;
const world = new T.Scene(), camera = new T.OrthographicCamera(), view = $('viewport');
const renderer = new T.WebGLRenderer({antialias:true, alpha:true});
renderer.setPixelRatio(Math.min(2, devicePixelRatio));
renderer.domElement.setAttribute('aria-label', '离线三维装配，可旋转和缩放');
view.append(renderer.domElement);
const assembly = new T.Group(), ghost = new T.Group();
const sun = new T.DirectionalLight(0xfff7f0, 2.3), fill = new T.DirectionalLight(0xe0f6ff, 1.55);
world.add(assembly, ghost, sun, fill, sun.target, fill.target,
  new T.HemisphereLight(0xf8fcff, 0xc9d6e3, 1.9));
const bodies = new Map();
let comparison45=false;
const render = () => renderer.render(world, camera);
const pressed = (id, on) => $(id).setAttribute('aria-pressed', String(on));
const vec = a => new T.Vector3(...a);
const color = {drive:0xee7c2e, base:0x5a748e, link:0x009482};
const format = x => x===0 ? '0' : Math.abs(x)<.0001 ? x.toExponential(2) : String(+x.toFixed(4));
const units = value => format(value) + ' mm';
let scene, mode, run, orbit, index, timer;
function pose(g, row) {
  g.position.fromArray(row);
  const axis = vec(row.slice(3)), magnitude = axis.length();
  if (!magnitude) g.quaternion.identity();
  else g.quaternion.setFromAxisAngle(axis.normalize(), magnitude);
}
function resize() {
  const w=view.clientWidth, h=view.clientHeight;
  if (!scene || !w || !h) return;
  const half=Math.max(scene.size[1],scene.size[0]*h/w)/2;
  Object.assign(camera,{left:-half*w/h,right:half*w/h,top:half,bottom:-half});
  camera.updateProjectionMatrix();
  renderer.setSize(w,h,false);
  render();
}
function home() {
  const center=vec(scene.center), v=vec(scene.view).normalize();
  camera.position.copy(center).addScaledVector(v,160);
  camera.zoom=1;
  camera.lookAt(center);
  orbit.target.copy(center);
  const up=vec([0,1,0]).applyQuaternion(camera.quaternion);
  const right=vec([1,0,0]).applyQuaternion(camera.quaternion);
  sun.target.position.copy(center); fill.target.position.copy(center);
  sun.position.copy(center).add(v).addScaledVector(up,1.5).addScaledVector(right,-1.3);
  fill.position.copy(center).addScaledVector(v,-.3).addScaledVector(right,1.5).addScaledVector(up,.4);
  orbit.update();
  resize();
}
function setup() {
  orbit?.dispose();
  camera.up.fromArray(scene.up);
  orbit=new OrbitControls(camera, renderer.domElement);
  orbit.minZoom=.2; orbit.maxZoom=14;
  orbit.addEventListener('change',render);
  for (const group of [assembly, ghost]) {
    group.traverse(o=>{o.geometry?.dispose();o.material?.dispose()});
    group.clear();
  }
  bodies.clear();
  for (const part of scene.parts) {
    if (!bodies.has(part.entity)) {
      const group=new T.Group();
      assembly.add(group);
      bodies.set(part.entity,group);
    }
    const geometry=new T.BufferGeometry();
    geometry.setAttribute('position',new T.Float32BufferAttribute(part.positions,3));
    geometry.setIndex(part.indices);
    const mesh=new T.Mesh(geometry,new T.MeshStandardMaterial({
      color:color[part.role],side:T.DoubleSide,flatShading:true,roughness:.48,metalness:.23,
      polygonOffset:true,polygonOffsetFactor:1,polygonOffsetUnits:1
    }));
    const edges=new T.EdgesGeometry(geometry,35);
    mesh.add(new T.LineSegments(edges,new T.LineBasicMaterial({
      color:0x1c3449,transparent:true,opacity:.36
    })));
    bodies.get(part.entity).add(mesh);
    if (part.role!=='base') {
      const outline=new T.LineSegments(edges.clone(),new T.LineBasicMaterial({
        color:0x7242b0,depthTest:false,transparent:true,opacity:.48
      }));
      outline.renderOrder=3;
      outline.userData.entity=part.entity;
      pose(outline,scene.initial[part.entity]);
      ghost.add(outline);
    }
  }
  home();
}
function limits() { return scene.key==='limits'; }
function repair() { return scene.key==='repair'; }
function branch() { return scene.key==='branch'; }
const snapshots=['扰动输入','无界修复','限位修复'];
const reasons={joint_limit:'关节限位',locked_coordinate:'坐标锁定',singular:'奇异位形',
  branch_change:'分支变化',step_too_large:'步长过大',not_converged:'未收敛',budget:'预算耗尽'};
function travel(p) {
  const angle=p.input*180/Math.PI;
  return p.index>2 ? 180-angle : angle;
}
function series(data) {
  if(repair()) return data.frames.map((p,i)=>({i,x:i,y:p.mm}));
  if(branch()) return data.frames.map((p,i)=>({i,x:travel(p),y:p.dof}));
  if(limits()) return data.frames.map((p,i)=>({i,x:scene.targets[p.index]*10,y:p.input*10}));
  return data.ends.filter((_,i)=>i%4===0).map((n,i)=>({i:n,x:i,y:data.frames[n].mm}));
}
function chart() {
  const all = Object.entries(scene.runs).map(([key,r])=>[key,series(r)]);
  const limit=Math.max(branch()?2:.001,...all.flatMap(([,pts])=>pts.map(p=>p.y)));
  const maxX=branch()?180:limits()?scene.targets.at(-1)*10:repair()?2:20;
  const sx=x=>36+276*x/maxX, sy=y=>98-84*y/limit;
  $('chartTitle').textContent=branch()?'沿途自由度与末帧位移':limits()?'请求与实际滑移':'每圈回零时的原点偏差';
  $('chartUnit').textContent=branch()?'DOF':'mm';
  if (repair()) $('chartTitle').textContent='各快照相对原位的最大偏差';
  const chart=$('chart');
  chart.setAttribute('aria-label',$('chartTitle').textContent);
  chart.replaceChildren();
  function elem(name,props,txt) {
    const n=document.createElementNS('http://www.w3.org/2000/svg',name);
    for (const [k,v] of Object.entries(props)) n.setAttribute(k,v);
    if (txt!==undefined) n.textContent=txt;
    chart.append(n);
    return n;
  }
  const levels=branch()?Array.from({length:limit+1},(_,i)=>i/limit):[0,.5,1];
  for (const y of levels) {
    const py=sy(limit*y);
    elem('line',{x1:36,y1:py,x2:312,y2:py,stroke:'#dbe6ed'});
    elem('text',{x:30,y:py+4,'text-anchor':'end'},+(limit*y).toPrecision(3));
  }
  if (repair()) {
    for (const p of all[0][1]) {
      const x=82+p.x*92, y=sy(p.y);
      const open=()=>{seek(p.i)};
      const button=elem('rect',{x:x-25,y:7,width:50,height:94,fill:'transparent',
        role:'button',tabindex:'0','data-index':p.i,'aria-label':snapshots[p.i]+' '+units(p.y)});
      button.onclick=open;
      button.onkeydown=e=>{if([' ','Enter'].includes(e.key)){e.preventDefault();open()}};
      elem('rect',{x:x-20,y:y-1,width:40,height:99-y,rx:2,
        fill:['#936029','#c76523','#008b79'][p.i],'pointer-events':'none'});
      elem('text',{x,y:y-4,'text-anchor':'middle','pointer-events':'none'},format(p.y));
      elem('text',{x,y:117,'text-anchor':'middle'},snapshots[p.i]);
    }
    $('nowEnd').textContent=units(all[0][1].at(-1).y);
    return;
  }
  if(limits()) {
    const y=sy(scene.upper);
    elem('line',{x1:36,x2:312,y1:y,y2:y,stroke:'#652c9e','stroke-dasharray':'3 3'});
    elem('text',{x:42,y:y-5},'上限 '+units(scene.upper));
  }
  for (const x of [0,maxX/2,maxX])
    elem('text',{x:sx(x),y:119,'text-anchor':'middle'},branch()?(x===90?'90°':'0°'):x);
  for (const [key,pts] of all.sort(([a],[b])=>Number(a===mode)-Number(b===mode))) {
    const active=key===mode, shade=key==='current'?'#00796d':'#ad5b2d';
    elem('polyline',{points:pts.map(p=>[sx(p.x),sy(p.y)].join(',')).join(' '),
      'stroke-width':active?2.4:1.7,fill:'none',stroke:shade,'stroke-dasharray':active?'none':'4 3'});
    for (const p of pts) {
      const x=sx(p.x),y=sy(p.y);
      if (limits() && p.i%5 && p!==pts.at(-1)) continue;
      const change=branch() && active && scene.runs[key].changes.includes(p.i);
      elem('circle',{cx:x,cy:y,r:change?4.5:active?2.8:2,fill:change?'white':shade,
        stroke:shade,'stroke-width':change?2:0});
      const btn=elem('circle',{cx:x,cy:y,r:6.5,fill:'transparent',role:'button',tabindex:'0',
        'aria-label':$(key).textContent+' '+(branch()?'帧 '+(p.i+1)+' · '+p.y+' DOF':
            (limits()?'请求 '+units(p.x):'第 '+p.x+' 圈')+' '+units(p.y)),
        'data-index':p.i,'data-run':key});
      const open=()=>{choose(key,p.i)};
      btn.onclick=open;
      btn.onkeydown=e=>{if ([' ','Enter'].includes(e.key)){e.preventDefault();open()}};
    }
    const final=branch()?scene.runs[key].frames.at(-1).mm:pts.at(-1)?.y??0;
    $(key==='current'?'nowEnd':'oldEnd').textContent=units(final);
  }
  elem('line',{id:'cursor',y1:7,y2:103,stroke:'#183c54','stroke-width':1.2,'pointer-events':'none'});
}
function outline(visible, compare=false) {
  comparison45=compare;
  const data=compare ? run.frames[run.ends[1]].poses : scene.initial;
  for (const line of ghost.children) pose(line,data[line.userData.entity]);
  ghost.visible=visible;
  $('ghostLegend').hidden=!visible;
  $('ghostLabel').textContent=compare?'去程 45°':'初始轮廓';
  pressed('ghost',visible&&!compare);
  if ($('compare')) pressed('compare',compare);
  render();
}
function seek(i) {
  index=Math.max(0,Math.min(i,run.frames.length-1));
  if (comparison45 && index!==run.ends[3]) outline(false);
  const frame=run.frames[index];
  for (const [id,o] of bodies) pose(o, frame.poses[id]);
  render();
  $('frame').value=index;
  $('counter').textContent=(index+1)+' / '+run.frames.length;
  $('prev').disabled=!index;
  $('next').disabled=index===run.frames.length-1;
  $('input').textContent=limits()||repair()?units(frame.input*10):+(frame.input*180/Math.PI).toFixed(2)+'°';
  $('status').removeAttribute('title');
  $('shift').textContent=units(frame.mm);
  $('dof').textContent=frame.dof??'—';
  $('locked').textContent=frame.locked??'—';
  $('check').textContent=frame.independent;
  $('gap').textContent=run.gap==null?'未完成':units(run.gap);
  $('seedsRow').hidden=run.seeds==null;
  $('seeds').textContent=run.seeds+' 次';
  $('linear').textContent=units(frame.cm*10);
  $('angular').textContent=format(frame.rad)+' rad';
  if (repair()) {
    $('status').title='三组静态位姿对照';
    $('status').classList.toggle('warn',index!==2);
    $('status').textContent=['待求解','几何通过 · 越限','几何与限位通过'][index];
    $('phase').textContent='快照 '+(index+1)+' / 3';
    $('jumps').querySelectorAll('button').forEach((b,i)=>b.setAttribute('aria-pressed',String(i===index)));
    return;
  }
  const last=index===run.frames.length-1;
  const zero=Math.abs(frame.input)<1e-8;
  const stopped=last&&run.stopped;
  const warn=stopped||zero&&!frame.returned;
  $('status').classList.toggle('warn',!!warn);
  if (stopped) $('status').title=run.stopped;
  $('status').textContent=stopped?'停步 · '+(reasons[run.stopped]??run.stopped):
    warn?'回程超差':zero&&index?'回零达标':'几何通过';
  const n=frame.index;
  $('phase').textContent=n===0?'初始位置':'第 '+Math.ceil(n/4)+' 圈 · '+(zero?'回零':n%4===2?'折返':n%4===1?'去程':'回程');
  let fraction=n/(scene.targets.length-1);
  if (limits()) {
    const request=scene.targets[n]*10;
    fraction=request/(scene.targets.at(-1)*10);
    $('phase').textContent='请求 '+units(request);
    $('request').textContent='请求 '+units(request)+'  ·  允许位移 0 至 '+units(scene.upper);
    if (stopped==='joint_limit') $('status').textContent='触及滑移上限';
    if (mode==='baseline' && frame.input*10>scene.upper+1e-6) {
      $('status').classList.add('warn');
      $('status').textContent='超出原始限位';
    }
  }
  if (branch()) {
    fraction=travel(frame)/180;
    $('phase').textContent=zero?(index?'回零':'初始位置'):frame.index>2?'回程':Math.abs(frame.input-Math.PI/2)<1e-8?'折返':'去程';
    if (!stopped && run.changes.includes(index)) {
      $('status').textContent='自由度 '+run.frames[index-1].dof+' → '+frame.dof;
    }
    if (!stopped && !zero && frame.independent!==frame.dof) {
      $('status').classList.add('warn');
      $('status').textContent='自由度待复核';
    }
  }
  const x=36+276*fraction;
  $('cursor').setAttribute('x1',x); $('cursor').setAttribute('x2',x);
}
function pause() {
  clearInterval(timer);timer=null;
  pressed('play',false);
  $('play').setAttribute('aria-label','播放');
}
function play() {
  pause();
  if (index===run.frames.length-1) seek(0);
  pressed('play',true);
  $('play').setAttribute('aria-label','暂停');
  timer=setInterval(()=>{
    seek(index+1);
    if (index===run.frames.length-1) pause();
  },200/+$('speed').value);
}
function jump(label,i) {
  const button=document.createElement('button');
  button.textContent=label;
  button.onclick=()=>{pause();seek(i)};
  $('jumps').insertBefore(button,$('phase'));
}
function choose(key,i) {
  pause();
  if (comparison45) outline(false);
  mode=key;run=scene.runs[key];
  $('frame').max=run.frames.length-1;
  $('hash').textContent='ansatz-cli '+run.sha.slice(0,10);
  $('hash').title=run.sha;
  $('comparison').hidden=$('modes').hidden=!scene.runs.baseline;
  pressed('current',key==='current'); pressed('baseline',key==='baseline');
  $('jumps').querySelectorAll('button').forEach(b=>b.remove());
  if (repair()) {
    snapshots.forEach(jump);
    chart();
    seek(i);
    return;
  }
  jump('起点',0);
  if (limits()) {
    jump('滑移 25 mm',run.ends[25]);
    jump('请求 60 mm',run.frames.length-1);
    $('ticks').innerHTML='<span>起点</span><span>25 mm</span><span>末端</span>';
  } else if (branch()) {
    for (const [i,label] of [[1,'去程 45°'],[2,'折返 90°'],[3,'回程 45°']]) {
      if (run.ends[i]!==undefined) jump(label,run.ends[i]);
    }
    jump('末帧', run.frames.length-1);
    if (run.ends[3]!==undefined) {
      const button=document.createElement('button');
      button.id='compare';
      button.textContent='叠加去返 45°';
      button.onclick=()=>{pause();seek(run.ends[3]);outline(!comparison45,!comparison45)};
      $('jumps').insertBefore(button,$('phase'));
      pressed('compare',false);
    }
    $('ticks').innerHTML='<span>起点</span><span>已接受子步</span><span>末帧</span>';
  } else {
    for (const n of [1,10,20]) if (run.ends[4*n]!==undefined) jump('第 '+n+' 圈',run.ends[4*n]);
    $('ticks').innerHTML='<span>起点</span><span>10 圈</span><span>20 圈</span>';
  }
  chart();
  seek(i);
}
function select(key) {
  scene=examples.find(s=>s.key===key)||examples[0];
  for (const b of $('nav').children) b.setAttribute('aria-pressed',String(b.dataset.key===scene.key));
  $('title').textContent=scene.title;
  $('description').textContent=scene.description;
  $('screwLab').hidden = !helical || !limits();
  $('note').textContent=scene.note;
  $('driver').textContent=scene.driverName+(limits()?'.slide':'');
  $('driveLegend').textContent=repair()?'扰动组':'驱动组';
  $('dofLabel').textContent=repair()?'几何自由度':'剩余自由度';
  $('current').textContent=limits()?'原始限位':'当前内核';
  $('baseline').textContent=limits()?'移除限位':'评测基线';
  $('nowName').textContent=repair()?'限位修复后':limits()?'受限':'当前';
  $('oldName').textContent=limits()?'无界':'基线';
  $('method').textContent=repair()?'两次独立静态求解，输入快照仅作对比。':'拖动仅回放内核已接受的求解帧。';
  $('transport').hidden=repair();
  $('lockedRow').hidden=!repair();
  $('request').hidden=!limits();
  $('checkRow').hidden=$('gapRow').hidden=!branch();
  $('linkLegend').hidden=!scene.parts.some(p=>p.role==='link');
  $('id').textContent=scene.id;
  $('count').textContent=scene.joints+' 个运动副';
  setup();
  outline(false);
  choose('current',0);
}
for (const item of examples) {
  const b=document.createElement('button');
  b.innerHTML='<span>'+item.number+'</span>'+item.tab;
  b.dataset.key=item.key;
  b.onclick=()=>{location.hash=item.key};
  $('nav').append(b);
}
$('frame').oninput=e=>{pause();seek(+e.target.value)};
$('play').onclick=()=>timer?pause():play();
$('prev').onclick=()=>{pause();seek(index-1)};
$('next').onclick=()=>{pause();seek(index+1)};
$('speed').onchange=()=>{if(timer)play()};
$('home').onclick=home;
$('ghost').onclick=()=>outline(!ghost.visible||comparison45);
for(const key of ['current','baseline']) $(key).onclick=()=>{
  const other=scene.runs[key], current=run.frames[index];
  let next=other.ends[current.index]??other.frames.length-1;
  if (branch()) {
    const err=f=>Math.abs(travel(f)-travel(current));
    next=other.frames.reduce((best,f,i)=>err(f)<err(other.frames[best])?i:best,0);
  }
  choose(key,next);
};
new ResizeObserver(resize).observe(view);
window.addEventListener('hashchange',()=>select(location.hash.slice(1)));
select(location.hash.slice(1));
