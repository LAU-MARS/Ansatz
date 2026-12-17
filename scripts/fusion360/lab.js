import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { initSync, solve, advance, AssemblySession, MotionSession, version } from 'ansatz';

const $ = id => document.getElementById(id);
const {examples, counts, cases, timings, inc, loops, cycleTests, tracking, coordinateScenes} = JSON.parse($('scenes').textContent);
for (const e of examples) if (e.sharedParts) e.parts = examples.find(s=>s.key===e.sharedParts).parts;
const rad = Math.PI / 180;
const status = {passed:'通过',return_drift:'回程漂移',limit_exceeded:'超出限位',
  range_unresolved:'行程待核对',no_driver:'仅会话驱动',jump_flag:'大步转动',drive_not_converged:'未收敛',
  sweep:'路径不可达',blocked_geometry:'几何拦截',blocked_limit:'限位拦截'};
const reasons = {joint_limit:'触及限位',singular:'奇异位形保护',branch_change:'装配分支变化',
  step_too_large:'单步转角过大',budget:'达到计算上限',not_converged:'未收敛'};
const probe = [0,2.5,5,2.5,0];
const fmt = (v, linear = false) => (Math.abs(v) < .005 ? 0 : +v.toFixed(2)) + (linear ? ' mm' : '°');
const row = (label, v) => '<div class="row"><span>'+label+'</span><span>'+v+'</span></div>';
const press = (id, active) => $(id).setAttribute('aria-pressed',String(active));
function button(parent, label, handler, active) {
  const b = document.createElement('button');
  b.textContent = label;
  if (active !== undefined) b.setAttribute('aria-pressed',String(active));
  b.onclick = handler;
  parent.append(b);
}
function success(message) {
  $('state').textContent = message;
  $('state').className = '';
}
function failure(error) {
  pause();
  $('state').className = 'error';
  $('state').textContent = error?.error?.message ?? error?.message ?? String(error);
}
function read(env) {
  if (!env?.ok) throw new Error(env?.error?.message || '无法读取求解结果');
  return env.result;
}
function unwrap(env) {
  const result = read(env);
  if (result.reached === false) throw new Error('运动停止 · '+result.stopped);
  if ((result.report || result).outcome !== 'converged') throw new Error('未收敛，保留上次有效姿态');
  return result;
}
initSync({module:Uint8Array.from(atob($('wasm').textContent), c=>c.charCodeAt(0))});
$('version').textContent = 'WASM '+version();
const stage = $('viewport');
const renderer = new T.WebGLRenderer({antialias:true,alpha:true});
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
stage.append(renderer.domElement);
renderer.domElement.setAttribute('aria-label','三维装配体，可拖动旋转和缩放');
const world = new T.Scene(), camera = new T.OrthographicCamera();
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.minZoom = .25;
orbit.maxZoom = 9;
const keyLight = new T.DirectionalLight(0xfff3e3,2.32);
const rim = new T.DirectionalLight(0xe0efff,1.56);
world.add(keyLight, keyLight.target, rim, rim.target, new T.HemisphereLight(0xf7fbff,0xcbdaea,1.52));
const render = () => renderer.render(world, camera);
orbit.addEventListener('change',render);
const bodies = new Map();
let example, model, session, phases, index, linear, scale, target, affected, pivot, size;
let transparent, highlight, outlines = true, playing = false, dir = 1, last = 0, half = false, direct = false;
let tracked = true, probeFrame, probeSign, initial, driverGroups;
let playback;

function setup() {
  for (const body of bodies.values()) {
    world.remove(body);
    body.traverse(c=>{ c.geometry?.dispose(); c.material?.dispose(); });
  }
  bodies.clear();
  for (const e of example.model.entities) {
    const root = new T.Group();
    bodies.set(e.id,root);
    world.add(root);
  }
  for (const p of example.parts) {
    const geo = new T.BufferGeometry();
    geo.setAttribute('position', new T.Float32BufferAttribute(p.positions,3));
    geo.setIndex(p.indices);
    geo.computeVertexNormals();
    const mat = new T.MeshStandardMaterial({color:p.color, roughness:.53, metalness:.18,
      flatShading:true, side:T.DoubleSide, polygonOffset:true, polygonOffsetFactor:1, polygonOffsetUnits:1});
    const part = new T.Mesh(geo,mat);
    part.userData = p;
    const edge = new T.LineSegments(new T.EdgesGeometry(geo,35),
      new T.LineBasicMaterial({color:0x182e3f,transparent:true,opacity:.4}));
    part.add(edge);
    bodies.get(p.entity).add(part);
  }
  if (example.key === 'gears') for (const id of [2,3,4]) {
    const marker = new T.Mesh(new T.CircleGeometry(.13,24),
      new T.MeshBasicMaterial({color:0xfff4c7,side:T.DoubleSide}));
    marker.position.set(0,1.27,-.006);
    bodies.get(id).add(marker);
  }
  apply(example.model.entities);
}
function apply(entities) {
  for (const e of entities) {
    const body = bodies.get(e.id), pose = e.geometry.pose, p = pose.translation;
    body.position.set(p.x,p.y,p.z);
    const v = new T.Vector3(...pose.rotation.vector);
    const a = v.length();
    if (a > 0) body.quaternion.setFromAxisAngle(v.normalize(),a);
    else body.quaternion.identity();
  }
}
function style() {
  press('shell',transparent);
  press('highlight',highlight);
  press('edges',outlines);
  for (const [id,body] of bodies) for (const part of body.children) {
    const info = part.userData;
    if (!info.color) continue;
    const lit = highlight && (driverGroups || affected?.size);
    const on = lit && (driverGroups ? driverGroups.has(info.group) : affected.has(id));
    const opacity = info.casing && transparent ? .11 : lit && !on && !driverGroups ? .39 : 1;
    const m = part.material;
    m.color.set(on ? '#fa882f' : lit ? (driverGroups && affected?.has(id) ? '#159789' : '#9dafbf') : info.color);
    if (m.transparent !== (opacity < 1)) m.needsUpdate = true;
    Object.assign(m,{opacity,transparent:opacity < 1, depthWrite:opacity === 1});
    part.children[0].visible = outlines;
    part.children[0].material.opacity = opacity < .5 ? .095 : .44;
  }
}
function fit() {
  if (!size) return;
  const w = stage.clientWidth, h = stage.clientHeight, a = w/h;
  const [x,y] = size;
  const f = Math.max(y, x/a)/2;
  Object.assign(camera,{left:-f*a,right:f*a,top:f,bottom:-f});
  camera.updateProjectionMatrix();
  renderer.setSize(w,h);
  render();
}
function home() {
  const box = new T.Box3();
  for (const b of bodies.values()) box.expandByObject(b,true);
  pivot = box.getCenter(new T.Vector3());
  const extent = box.getSize(new T.Vector3()).length();
  const v = new T.Vector3(...example.view).normalize();
  camera.up.set(...example.up);
  camera.position.copy(pivot).addScaledVector(v,extent*2);
  camera.near = extent/1000;
  camera.far = extent*6;
  camera.zoom = 1;
  orbit.target.copy(pivot);
  camera.lookAt(pivot);
  const right = new T.Vector3(1,0,0).applyQuaternion(camera.quaternion);
  const top = new T.Vector3(0,1,0).applyQuaternion(camera.quaternion);
  keyLight.target.position.copy(pivot);
  rim.target.position.copy(pivot);
  keyLight.position.copy(pivot).add(v).addScaledVector(top,1.55).addScaledVector(right,-1.1);
  rim.position.copy(pivot).addScaledVector(v,-.1).addScaledVector(right,1.5).addScaledVector(top,.58);
  const project = (axis) => {
    let lo = Infinity, hi = -Infinity;
    const w = new T.Vector3();
    for (const b of bodies.values()) for (const mesh of b.children) {
      const p = mesh.geometry.attributes.position;
      for (let i=0;i<p.count;i++) {
        const u = w.fromBufferAttribute(p,i).applyMatrix4(mesh.matrixWorld).sub(pivot).dot(axis);
        lo = Math.min(lo,u);
        hi = Math.max(hi,u);
      }
    }
    pivot.addScaledVector(axis,(lo+hi)/2);
    return hi-lo;
  };
  const width = project(right), height = project(top);
  size = [width*1.22, height*1.34];
  if (example.key === 'door') { pivot.set(36,-22,104); size=[194,306]; }
  if (['bar','loop-bar'].includes(example.key)) size=[17,9.1];
  if (example.key === 'lock') size=[23,21];
  if (['gears','rollers'].includes(example.key)) { pivot.set(1,4,-7.8); size=[27,23]; }
  if (['grip','loop-grip'].includes(example.key)) size=[23,35];
  // Reserve the space above the pedal assembly for its opening lid.
  if (example.key==='loop-pedal') {
    pivot.addScaledVector(top,11);
    size=[90,148];
  }
  camera.position.copy(pivot).addScaledVector(v,extent*2);
  orbit.target.copy(pivot);
  orbit.update();
  fit();
}

function resetModel() {
  session?.free();
  session = undefined;
  model = structuredClone(example.model);
  phases = [];
  if (example.key === 'gears' && half) {
    model.constraints.find(c=>c.id===101).kind.ratio = -.5;
  }
  if (example.stage >= 3) {
    const input = {model,welds:example.welds};
    session = example.stage === 4 && tracked
      ? new MotionSession({...input,limits:example.limits})
      : new AssemblySession(input);
    const snapshot = unwrap(session.snapshot());
    if (example.stage===4) {
      apply(snapshot.entities);
      initial = example.representatives.map(id=>{
        const b = bodies.get(id);
        return {b,p:b.position.clone(),q:b.quaternion.clone()};
      });
    }
  }
}

function loopReadings() {
  // Match the benchmark's reference frames. These are display measurements
  // from the rendered representative bodies, never input to the solver.
  let displacement = 0, rotation = 0;
  for (const {b,p,q} of initial) {
    displacement = Math.max(displacement,b.position.distanceTo(p));
    // Quaternion.angleTo() rounds very small return rotations to zero.
    const delta = q.clone().invert().multiply(b.quaternion);
    const a = 2*Math.atan2(Math.hypot(delta.x,delta.y,delta.z),Math.abs(delta.w));
    rotation = Math.max(rotation,a);
  }
  const measure = v => Math.abs(v)<.01 && v!==0 ? v.toExponential(2) : +v.toFixed(3);
  return row('相对初始最大位移',measure(displacement*10)+' mm')
    +row('相对初始最大转角',measure(rotation/rad)+'°');
}
function update(value) {
  const [id] = example.drives[index];
  const begin = performance.now();
  let motion, result, stop;
  if (example.stage === 1 || direct) {
    // For the four-bar control run, always solve from the original exported pose.
    const next = structuredClone(direct ? example.model : model);
    next.constraints.find(c=>c.id===id).kind.drive = value*scale;
    result = unwrap(solve(next));
    model.entities = result.entities;
  } else if (example.stage === 2) {
    const req = {model, joint_id:id, target:value*scale, phases,
      max_step:example.key === 'bar' ? Math.PI/2 : Math.PI/9};
    if (example.limits) [req.min,req.max] = example.limits;
    motion = unwrap(advance(req));
    result = motion.report;
    phases = motion.phases;
    model.entities = result.entities;
  } else if (example.stage===4) {
    // During a five-target replay, show the actual accepted solver frames.
    // No interpolation of mesh transforms or joint angles.
    const path = tracked && probeFrame!=null ? read(session.driveTrace(id,value*scale)) : null;
    const response = path ? path.result : read(session.drive(id,value*scale));
    if (tracked) {
      motion = response;
      result = response.report;
      if (path?.frames.length>1 && motion.reached) {
        playback = {frames:path.frames, step:0, motion, value, elapsed:performance.now()-begin};
        showStep(false);
        return;
      }
      if (!motion.reached) {
        const blocker = example.joints.find(j=>j.id===motion.blocking_joint);
        stop = (blocker ? blocker.name+' ' : '')+(reasons[motion.stopped] || motion.stopped);
      }
    } else if (response.outcome !== 'converged') {
      stop = '未收敛';
      result = unwrap(session.snapshot());
    } else {
      result = response;
    }
  } else {
    result = unwrap(session.drive(id,value*scale));
  }
  present(value,result,motion,stop,performance.now()-begin);
}
function showStep(finish) {
  const {frames,motion,value,elapsed} = playback;
  const step = finish ? frames.length : ++playback.step;
  if (step===frames.length) {
    playback = null;
    present(value,motion.report,motion,null,elapsed);
  } else {
    const frame=frames[step-1];
    present(frame.applied/scale,frame.report,{...motion,phases:frame.report.joints},null,elapsed);
    $('state').textContent = (probeSign<0?'反向':'正向')+'往返 '+(probeFrame+1)+' / '+probe.length
      +'　·　子步 '+step+' / '+frames.length;
  }
}
function present(value,result,motion,stop,elapsed) {
  const [id] = example.drives[index];
  target = value;
  const d = result.diagnostics || result, stats = result.stats;
  affected = new Set(stats?.affected_entities);
  apply(result.entities);
  style();
  const joints = motion?.phases || d.joints;
  const joint = cid => joints.find(j=>j.constraint_id===cid)?.value;
  const jointLabel = cid => fmt(joint(cid)/rad);
  const raw = Math.abs(stats ? d.max_residual : d.max_residual?.residual ?? 0);
  if (example.stage===4) {
    const progress = probeFrame==null ? '' : '　·　'+(probeSign<0?'反向':'正向')+'往返 '+(probeFrame+1)+' / '+probe.length;
    const mode = tracked ? '已到达　·　连续保护' : '已收敛　·　直接增量（未检查限位）';
    success((stop ? stop+'，保留已接受姿态' : mode)+progress);
    if (stop) {
      $('state').className = 'stop';
      pause();
    }
  } else {
    const title = motion?.limit ? (motion.limit==='max'?'已到上限':'已到下限') : '已收敛';
    success(title+'　·　'+(stats?'局部求解':direct?'单次求解':motion?'连续推进':'装配求解'));
  }
  $('duration').textContent = elapsed.toFixed(2)+' ms';
  $('drive').value = value;
  $('value').textContent = fmt(value,linear);
  let readings = row('实际'+(linear?'位移':'转角'),fmt(joint(id)/scale,linear));
  if (example.key==='bar') {
    readings += row('从动角 Rev2',jointLabel(2));
    if (motion) readings += row('装配分支', motion.branch===-1?'负侧':motion.branch===1?'正侧':'未判定');
  }
  if (example.key==='door') readings += row('行程限制','0° – 90°');
  if (example.key==='gears') readings += row('中间辊',jointLabel(3))+row('末端辊',jointLabel(4));
  if (example.key==='lock') readings += row(id===10?'锁舌位移':'把手转角',id===10?fmt(joint(5)*10,true):jointLabel(10));
  if (example.stage===4) {
    if (example.key==='loop-pedal') readings += row('盖板 Rev24',jointLabel(24));
    if (stop) readings += row('停止原因',stop);
    readings += loopReadings();
  }
  $('readings').innerHTML = readings;
  let diag = row('剩余自由度',d.dof_remaining)+row('最大残差',raw.toExponential(2));
  if (motion) diag += row('接受子步 / 重试',motion.steps+' / '+motion.retries);
  else diag += row('非线性迭代',stats?.iterations ?? d.iterations);
  if (example.stage===4) {
    if (motion) diag += row('最大子步转角',fmt(motion.max_rotation/rad));
  } else if (stats) diag += row('重算 / 复用分量',stats.solved_components+' / '+stats.reused_components)
    +row('树上求值的关节',stats.propagated_joints)+row('参与更新的实例',affected.size+' / '+example.count);
  $('diagnostics').innerHTML = diag;
  $('metricsHeading').textContent = example.stage===4 ? '当前姿态与最近指令' : stats ? '本次增量更新' : '求解诊断';
  showInfo(motion,stats);
  render();
}
function guardedUpdate(v) {
  try { update(v); } catch (e) { $('drive').value = target; failure(e); }
}
function showInfo(motion,stats) {
  const key = example.key;
  let box;
  if (example.stage===1) {
    const current = cases.find(c=>c.id===example.id);
    box='<b>第 04 卷 · 短行程往返通过</b><strong>'+counts.passed+' / '+counts.attempted+'</strong>'+
      '<p>'+counts.active+' 个活动装配，'+(counts.active-counts.attempted)+' 个未执行。当前样本初始自由度 '+current.dof+'。</p>'+
      '<button id="inspect">查看全部评测结果</button>';
  } else if (example.stage===4) {
    const [id,reason] = example.drives[index];
    const cycle = cycleTests.find(c=>c.id===example.id && c.driver===id);
    const witness = cycle.protected.proof;
    box='<b>'+(reason==='sweep'?'新增反例':'原测试')+' · '+status[reason]+'</b>';
    box+=row('直接增量 / 连续保护',(status[cycle.status]??cycle.status)+' / '
      +(status[cycle.protected.status]??cycle.protected.status));
    if (example.oldDriftCm[id]!=null && cycle.protected.driftCm!=null) {
      box+='<p>最大回程位移从基线版本的 '+(example.oldDriftCm[id]*10).toPrecision(3)
        +' mm 降至 '+(cycle.protected.driftCm*10).toExponential(2)+' mm。两种模式均使用修复后的内核。</p>';
    }
    if (witness?.gap) {
      const gap = witness.gap*10;
      box+='<p>独立几何检查发现，在 +'+(witness.target/rad).toFixed(4)+'° 处，四杆闭合所需长度差 '
        +(gap<.01 ? gap.toExponential(3) : gap.toFixed(3))+' mm。</p>';
    }
    if (example.sourceIssues) box+='<p>'+example.sourceIssues+' 处关节源几何待复核，按导出姿态建模。</p>';
    box+='<p>5 帧往返经 2.5°、5°、2.5° 回到 0°，反向取负值。切换模式会归零。直接增量不检查行程和中间路径。</p>'
      +'<button id="inspect">对比 '+tracking.drives+' 项闭环评测</button>';
  } else if (stats) {
    box='<b>刚接合并与分解</b><strong>'+example.count+' → '+stats.rigid_groups+'</strong>'+
      '<p>'+example.welds.length+' 条刚接，'+stats.components+' 个独立分量，其中 '+stats.tree_components+' 个为树形。切换关节会恢复初始姿态。</p>';
    if (example.sourceIssues) box+='<p>'+example.sourceIssues+' 处关节源几何待复核，按导出姿态建模。</p>';
    const cycle = cycleTests.find(c=>c.id===example.id && c.driver===example.drives[index][0]);
    if (cycle?.status==='return_drift') box+='<p>短行程测试检测到回程漂移，最大位移 '+(cycle.driftCm*10).toFixed(4)+' mm。</p>';
    box+='<button id="inspect">查看增量与闭环评测</button>';
  } else if (key==='bar') {
    box='<b>从同一初始姿态比较</b><p>选择上方按钮重新求解。单次求解可能落入另一装配分支，连续推进会拒绝换支并缩小步长。</p>';
  } else if (key==='door') {
    box='<b>行程检查</b><p>'+(motion.limit?'已触发'+(motion.limit==='max'?'上':'下')+'限，目标 '+fmt(target)+'，实际执行 '+fmt(motion.applied/rad)+'。':'当前命令在允许范围内。试着输入 110°。')+'</p>';
  } else {
    box='<b>传动比</b><strong>'+(half?'−0.5':'−1')+' × −1</strong><p>'+(half?'改造测试，按连续角联动。齿形仅作参照。':'原网格为等齿数，传动约束由适配器补入。')+'</p>';
  }
  if ($('stats').dataset.content !== box) {
    $('stats').innerHTML = box;
    $('stats').dataset.content = box;
    if ($('inspect')) $('inspect').onclick = () => {pause(); $('filter').value=example.stage===4?'loop':'all';fillTable(); $('cases').showModal();};
  }
}
function setPlaying(active) {
  playing = active;
  last = performance.now();
  $('play').setAttribute('aria-label', active?'暂停':'播放');
  $('play').innerHTML='<svg viewBox="0 0 24 24" fill="currentColor"><path d="'+
    (active?'M5 4h5v16H5zM14 4h5v16h-5z':'M5 3L21 12L5 21Z')+'"/></svg>';
}
function pause() {
  // The session has committed the full trace. Sync the display before a new edit.
  if (playback) showStep(true);
  probeFrame = null;
  setPlaying(false);
}
function restart(value) {
  pause();
  try {
    resetModel();
    dir = example.stage===4 && ['limit_exceeded','drive_not_converged'].includes(example.drives[index][1]) ? -1 : 1;
    update(value);
    controls();
  } catch (e) { failure(e); }
}
function controls() {
  const box = $('actions');
  box.replaceChildren();
  const pick = (title, go, active) => button(box,title,go,active);
  const jump = v => () => {pause(); guardedUpdate(v);};
  if (example.stage===4) {
    press('tracked',tracked);
    press('raw',!tracked);
    for (const v of [-5,0,5]) pick(fmt(v),jump(v));
    const runProbe = sign=>()=>{
      restart(0);
      if ($('state').className) return;
      probeSign = sign;
      probeFrame = 0;
      setPlaying(true);
    };
    pick('5 帧往返',runProbe(1));
    pick('反向往返',runProbe(-1));
  } else if (example.key==='bar') {
    pick('连续到 90°',()=>{ direct=false; restart(90); },!direct);
    pick('单次到 90°',()=>{ direct=true; restart(90); },direct);
  } else if (example.key==='door') {
    for (const v of [-15,45,110]) pick(fmt(v),jump(v));
  } else if (example.key==='gears') {
    pick('等速',()=>{half=false;restart(181);},!half);
    pick('半速测试',()=>{half=true;restart(181);},half);
    pick('720°',jump(720));
  } else {
    const [, , lo, hi] = example.drives[index];
    for (const v of [lo,(lo+hi)/2,hi]) pick(fmt(v,linear),jump(v));
  }
}
function chooseDrive(i) {
  pause();
  index = i;
  const [id,,lo,hi,start] = example.drives[i];
  const type = example.model.constraints.find(c=>c.id===id).kind.type;
  driverGroups = undefined;
  if (example.stage===4) {
    const groups = new Map(example.parts.map(p=>[p.entity,p.group]));
    const {a,b} = example.joints.find(j=>j.id===id);
    driverGroups = new Set([groups.get(a),groups.get(b)]);
    for (const {kind} of example.model.constraints) {
      if (kind.type==='fixed') driverGroups.delete(groups.get(kind.a));
    }
  }
  linear = type==='prismatic';
  scale = linear ? .1 : rad;
  $('driverType').textContent = linear?'移动副':'转动副';
  $('joint').value = String(i);
  Object.assign($('drive'),{min:lo,max:hi,step:.1});
  $('ticks').innerHTML = [lo,(lo+hi)/2,hi].map(v=>'<span>'+fmt(v,linear)+'</span>').join('');
  restart(start);
}
function select(hash) {
  pause();
  const [key,driver] = hash.split('/');
  example = examples.find(s=>s.key===key) || examples[0];
  document.querySelectorAll('nav button').forEach(b=>{
    b.setAttribute('aria-pressed', String(+b.dataset.stage===example.stage));
    b.onclick = ()=>navigate(examples.find(s=>s.stage===+b.dataset.stage).key);
  });
  $('pick').replaceChildren();
  for (const sc of examples.filter(s=>s.stage===example.stage)) {
    button($('pick'),sc.title,()=>navigate(sc.key),sc.key===example.key);
  }
  $('code').textContent = example.id+'　/　'+example.count+' 个实例';
  $('title').textContent = example.title;
  $('description').textContent = example.caption;
  $('joint').replaceChildren();
  for (const [i,[cid,label]] of example.drives.entries()) {
    const hinge = example.joints?.find(j=>j.id===cid);
    const text = example.stage===4 ? hinge.name+'　·　'+(label==='sweep'?'新增':'原测试')+status[label]
      : label+'　·　'+(hinge?.name || (example.key==='door'?'Rev1':'Rev'+cid));
    $('joint').add(new Option(text,i));
  }
  half = direct = false;
  tracked = true;
  $('mode').hidden = example.stage!==4;
  document.querySelector('aside').toggleAttribute('data-loop',example.stage===4);
  $('value').toggleAttribute('data-target',example.stage===4);
  transparent = example.parts.some(p=>p.casing);
  highlight = example.stage>=3;
  $('highlight').textContent = example.stage===4?'驱动高亮':'更新高亮';
  $('shell').hidden = !transparent;
  $('highlight').hidden = !highlight;
  setup();
  home();
  chooseDrive(Math.max(0,example.drives.findIndex(([cid])=>cid===Number(driver))));
}
function navigate(key) {
  if (location.hash==='#'+key) select(key);
  else location.hash = key;
}
function fillTable() {
  const loop = $('filter').value==='loop';
  $('tableTitle').textContent=loop?'第 04 卷 · 闭环关节往返对照':'第 04 卷 · '+counts.active+' 个含活动关节的装配';
  const filtered = loop ? cycleTests : cases.filter(c=>({all:true,subset:c.subset,fail:c.status!=='passed',
    incFail:c.incremental!=='passed',issues:c.sourceIssues>0})[$('filter').value]);
  const headers = loop ? ['装配 ID','关节','直接增量','连续保护','反向保护','最大子步 °','直接回程 mm / °','保护回程 mm / °'] :
    ['装配 ID','实例','分组','驱动前后 DOF','整体求解','增量求解','源几何疑点'];
  $('columns').innerHTML='<tr>'+headers.map(h=>'<th>'+h+'</th>').join('')+'</tr>';
  $('caseRows').replaceChildren();
  $('total').textContent=filtered.length+' 项';
  for (const c of filtered) {
    const tr = document.createElement('tr');
    const scene = loop ? examples.find(e=>e.stage===4 && e.id===c.id && e.drives.some(([cid])=>cid===c.driver))
      : examples.find(e=>e.id===c.id);
    const td = tr.insertCell();
    if (scene) button(td,c.id,()=>{
      $('cases').close();
      navigate(loop ? scene.key+'/'+c.driver : scene.key);
    });
    else if (!loop && coordinateScenes[c.id]) button(td,c.id,()=>{
      location.href='stage-6.html#'+coordinateScenes[c.id];
    });
    else td.textContent=c.id;
    const drift = (cm,deg) => cm==null || deg==null ? '–' : (10*cm).toExponential(2)+' / '+deg.toExponential(2);
    const fields = loop ? [c.driver,status[c.status]??c.status,status[c.protected.status]??c.protected.status,
      status[c.protected.reverse]??c.protected.reverse??'–',c.protected.maxStepDeg?.toFixed(2)??'–',
      drift(c.driftCm,c.driftDeg),drift(c.protected.driftCm,c.protected.driftRad/rad)] :
      [c.occurrences,c.groups,(c.dof??'–')+' → '+(c.drivenDof??'–'),status[c.status]??c.status,status[c.incremental]??c.incremental,c.sourceIssues];
    for (const v of fields) {
      tr.insertCell().textContent = v;
    }
    $('caseRows').append(tr);
  }
  const t = tracking.byStatus;
  $('details').textContent=loop
    ? loops.assemblies+' 个装配共 '+loops.cycleDrives+' 项。直接增量通过 '+loops.passed+' 项。连续保护完成往返 '
      +(t.passed??0)+' 项，几何拦截 '+(t.blocked_geometry??0)+' 项，限位拦截 '+(t.blocked_limit??0)+' 项。'
      +'符合预期 '+tracking.verified+'/'+tracking.drives+'，受阻驱动反向往返通过 '
      +tracking.reversePassed+'/'+tracking.reverseAttempted+'。连续 '+tracking.repetitions
      +' 次往返通过 '+tracking.repeatedPassed+'/'+tracking.repeatedDrives+'。点击装配 ID 可复测对应关节。'
    : '映射后 '+counts.dofMatched+' 个初始自由度匹配。每个装配选一个关节，往返 5 帧，最多 5° 或 1 mm。'
      +'整体求解通过 '+counts.passed+'/'+counts.attempted+'，增量求解通过 '+inc.passed+'/'+inc.attempted+'。'
      +'整体求解每帧含 CLI 启动的耗时 P50 / P95 / P99 为 '+[timings.p50,timings.p95,timings.p99].join(' / ')+' ms。';
}
function animate(now) {
  if (playing && playback) {
    if (now-last>=65) {
      last=now;
      showStep(false);
      if (!playback && probeFrame===probe.length-1) pause();
    }
  } else if (playing && probeFrame!=null) {
    if (now-last>=500) {
      last = now;
      guardedUpdate(probeSign*probe[++probeFrame]);
      if (!playback && probeFrame===probe.length-1) pause();
    }
  } else if (playing && now-last>=32) {
    const [, , lo, hi] = example.drives[index];
    const next = target+dir*(hi-lo)*Math.min(100,now-last)/(example.key==='gears'?11000:4900);
    if (next>=hi || next<=lo) dir *= -1;
    last = now;
    guardedUpdate(Math.min(hi,Math.max(lo,next)));
  }
  requestAnimationFrame(animate);
}
$('joint').onchange=()=>chooseDrive(+$('joint').value);
$('tracked').onclick=()=>{tracked=true;restart(0);};
$('raw').onclick=()=>{tracked=false;restart(0);};
$('play').onclick=()=>setPlaying(!playing);
$('drive').oninput=()=>{const value=+$('drive').value;pause();guardedUpdate(value);};
$('zero').onclick=()=>restart(0);
$('home').onclick=home;
$('shell').onclick=()=>{transparent=!transparent;style();render();};
$('highlight').onclick=()=>{highlight=!highlight;style();render();};
$('edges').onclick=()=>{outlines=!outlines;style();render();};
$('close').onclick=()=>$('cases').close();
$('filter').onchange=fillTable;
document.addEventListener('visibilitychange',()=>{if (document.hidden) pause();});
addEventListener('hashchange',()=>select(location.hash.slice(1)));
new ResizeObserver(fit).observe(stage);
select(location.hash.slice(1));
requestAnimationFrame(animate);
