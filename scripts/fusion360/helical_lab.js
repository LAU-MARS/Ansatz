import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { initSync, MotionSession, version } from 'ansatz';

const $ = id => document.getElementById(id);
const scene = JSON.parse($('scenes').textContent);
const {input, parts, external, internal} = scene;
const {id, kind} = input.model.constraints.find(c => c.kind.type === 'helical');
const tau = 2*Math.PI, lead = kind.lead, max = input.limits[0].max;
const startTurns = 12.25;
const digit = (n, precision=3) => String(+n.toFixed(precision));
const vec = ({x,y,z}) => new T.Vector3(x,y,z);
const press = (name, state) => $(name).setAttribute('aria-pressed', String(state));
const read = env => {
  if (!env.ok) throw new Error(env.error.message);
  return env.result;
};
$('gallery').hidden = !scene.gallery;
$('replay').hidden = !scene.replay;
$('rotation').max = max/lead;
$('slide').max = 10*max;
$('lead').textContent = (lead*10).toFixed(2);
$('fit').textContent = '沿 +Y 展开螺纹网格，外螺杆与内孔分别测得 ' +
  (10*external.lead).toFixed(3)+'、'+(10*internal.lead).toFixed(3)+' mm/转。';
$('ticks').setAttribute('d', Array.from({length:36}, (_,i) => {
  const t = tau*i/36, x = Math.sin(t), y = -Math.cos(t), r = i%3 ? 55 : 51;
  return 'M'+r*x+','+r*y+'L'+58*x+','+58*y;
}).join(''));

const viewport = $('viewport');
const renderer = new T.WebGLRenderer({antialias:true, alpha:true});
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.domElement.setAttribute('aria-label','夹具三维模型，拖动旋转，滚轮缩放');
viewport.prepend(renderer.domElement);
const world = new T.Scene(), camera = new T.OrthographicCamera();
camera.up.set(0, 0, 1);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.minZoom = .25;
orbit.maxZoom = 14;
const sun = new T.DirectionalLight(0xfff5e6, 2.55), fill = new T.DirectionalLight(0xe5f2ff, 1.6);
sun.position.set(9,-6,14);
fill.position.set(3,12,2);
world.add(sun, fill, new T.HemisphereLight(0xf8fcff,0xcad5de,1.85));
const groups = new Map(), reference = new Map();
for (const entity of input.model.entities) {
  const g = new T.Group();
  groups.set(entity.id, g);
  reference.set(entity.id, vec(entity.geometry.pose.translation));
  world.add(g);
}
const colors = [0, 0x57728e, 0xee7c2e, 0x078f82, 0xe97c2c];
for (const part of parts) {
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position',new T.Float32BufferAttribute(part.positions,3));
  geometry.setIndex(part.indices);
  const mesh = new T.Mesh(geometry,new T.MeshStandardMaterial({
    color:colors[part.entity], side:T.DoubleSide, flatShading:true, roughness:.43, metalness:.23,
    polygonOffset:true, polygonOffsetFactor:1, polygonOffsetUnits:1
  }));
  mesh.add(new T.LineSegments(new T.EdgesGeometry(geometry,35),
    new T.LineBasicMaterial({color:0x18364b, transparent:true, opacity:.31})));
  groups.get(part.entity).add(mesh);
}

// Render the exact box supplied to the Rust sweep. The Gallery meshes stay
// in their own local frames; the added workpiece is fixed in world space.
const stock = new T.Mesh(new T.BoxGeometry(), new T.MeshStandardMaterial({
  roughness:.42, metalness:.18, polygonOffset:true, polygonOffsetFactor:1, polygonOffsetUnits:1
}));
stock.add(new T.LineSegments(new T.EdgesGeometry(stock.geometry),
  new T.LineBasicMaterial({color:0x293158, transparent:true, opacity:.62})));
stock.visible = false;
world.add(stock);
let guard, contact;
function workpiece(mm) {
  if (!mm) return null;
  return {
    moving:4, obstacle:5, center:[0,scene.jaw+mm/20,3.8], half_extents:[1.2,mm/20,1.25],
    radius:scene.padRadius, length:scene.padLength, front:scene.padFront
  };
}
function fixedFace() {
  return guard ? guard.center[1]+guard.half_extents[1] : scene.jaw;
}
let showMeasure = true, endView = false, closeup = false, padY = 0;
function project(y,z,x=0) {
  const p = new T.Vector3(x,y,z).project(camera);
  return new T.Vector2((1+p.x)*viewport.clientWidth/2,(1-p.y)*viewport.clientHeight/2);
}
function draw() {
  renderer.render(world,camera);
  const a = project(fixedFace(),6.4), b = project(padY,6.4);
  const left = project(fixedFace(),guard?5.05:4.83), right = project(padY,4.83);
  const direction = b.clone().sub(a);
  const gap = direction.length();
  const label = a.clone().lerp(b,.5);
  $('dimensions').style.display = showMeasure && !endView && (gap>1 || guard) ? '' : 'none';
  const point = p => p.x+','+p.y;
  const normal = left.clone().sub(a).normalize();
  const tick = p => 'M'+point(p.clone().addScaledVector(normal,-5))+'L'+point(p.clone().addScaledVector(normal,5));
  let d = 'M'+point(left)+'L'+point(a)+'L'+point(b)+'L'+point(right)+tick(a)+tick(b);
  $('contactPoint').style.display=contact ? '' : 'none';
  if (contact) {
    const [x,y,z]=contact.point;
    const witness=project(y,z,x);
    $('contactPoint').setAttribute('cx',witness.x);
    $('contactPoint').setAttribute('cy',witness.y);
    d='M'+point(witness)+'L'+point(a);
  }
  $('witness').setAttribute('d',d);
  const margin = guard ? 52 : 32;
  $('opening').setAttribute('x',Math.max(margin, Math.min(viewport.clientWidth-margin,label.x)));
  $('opening').setAttribute('y',label.y-12);
  $('opening').textContent = contact ? (contact.toi===1 ? '已接触' : '接触截停') :
    (guard?'间隙 ':'')+digit(10*(padY-fixedFace()),2)+' mm';
}
function resize() {
  const w=viewport.clientWidth, h=viewport.clientHeight;
  if(!w || !h) return;
  const half = (endView ? Math.max(9,9*h/w) :
    closeup ? Math.max(7.3,10.2*h/w) : Math.max(11.6,20.8*h/w))/2;
  Object.assign(camera,{left:-half*w/h, right:half*w/h, top:half, bottom:-half});
  camera.updateProjectionMatrix();
  renderer.setSize(w,h,false);
  draw();
}
function home(side=false, focus=false) {
  endView = side;
  closeup = focus;
  press('side',side);
  press('closeup',focus);
  const view = side ? new T.Vector3(0,1,0) :
    focus ? new T.Vector3(1,.12,.16).normalize() : new T.Vector3(1,.44,.39).normalize();
  orbit.target.set(0,focus ? scene.jaw+2.8 : 8.60,side || focus ? 3.8 : 2.96);
  camera.zoom = 1;
  camera.position.copy(orbit.target).addScaledVector(view,160);
  orbit.update();
  resize();
}
orbit.addEventListener('change',draw);
$('home').onclick = () => home();
$('side').onclick = () => home(!endView);
$('closeup').onclick = () => home(false,!closeup);
$('measure').onclick = () => {
  showMeasure = !showMeasure;
  press('measure',showMeasure);
  if (endView && showMeasure) home();
  else draw();
};

let session, free, turn = 0, slide = 0, direction = 1, playing = false, time, frame, goal;
function pause() {
  playing = false;
  cancelAnimationFrame(frame);
  goal = undefined;
  press('play',false);
  $('action').textContent = '连续转动';
}
function failure(error) {
  pause();
  $('state').className = 'live error';
  $('state').textContent = '求解异常';
  $('request').className = 'error';
  $('request').textContent = String(error.message || error);
  $('proof').textContent = '检查未通过';
  $('proof').className = 'error';
  console.error(error);
}
function numeric(id,value) {
  if (document.activeElement !== $(id)) $(id).value = digit(value,6);
}
function apply(result, hit) {
  const {report,reached,stopped,coordinate,requested} = result;
  if (report.outcome!=='converged') throw new Error('当前位姿未收敛');
  // Render only solved rigid poses, including both welded parts. No angle
  // or offset is synthesized from the requested drive for the animation.
  for (const {id,geometry:{pose}} of report.entities) {
    const group=groups.get(id);
    const axis = new T.Vector3(...pose.rotation.vector);
    const angle = axis.length();
    group.position.copy(vec(pose.translation));
    if (angle) group.quaternion.setFromAxisAngle(axis.normalize(),angle);
    else group.quaternion.identity();
  }
  const screw = groups.get(kind.b), base = groups.get(kind.a);
  const relative = screw.position.clone().sub(reference.get(kind.b));
  const radial = new T.Vector3(1,0,0).applyQuaternion(screw.quaternion);
  const principal = Math.atan2(-radial.z, radial.x);
  const angle = read(session.coordinateValue(id,'rotation'));
  const travel = read(session.coordinateValue(id,'slide'));
  const previous = turn;
  turn = angle/tau;
  slide = relative.y;
  padY = groups.get(4).position.y + scene.pad;
  const clearance = padY-fixedFace();
  contact = hit;
  stock.visible = !!guard;
  $('pieceKey').hidden = !guard;
  if (guard) {
    stock.position.fromArray(guard.center);
    stock.scale.fromArray(guard.half_extents).multiplyScalar(2);
    stock.material.color.setHex(hit ? 0xc24161 : 0x7462c4);
  }
  for (const name of ['fixture','pieceKey','dimensions']) $(name).classList.toggle('contact',!!hit);
  $('contactState').textContent = hit ? '压头接触工件' : guard ? '压头间隙' : '无工件';
  $('clearance').textContent = guard ? digit(10*clearance)+' mm' : '—';
  // Check the reported unwrapped angle against the independently measured
  // pose modulo a turn, then compare cumulative feed with the pitch law.
  const angularError = Math.abs(Math.atan2(Math.sin(principal-angle),Math.cos(principal-angle)));
  const feedError = Math.abs(slide - turn*lead);
  const axis = new T.Vector3(0,1,0);
  const tol = 1e-7;
  const fits = feedError<tol && angularError<tol && Math.abs(travel-slide)<tol &&
    Math.hypot(relative.x,relative.z)<tol && base.position.distanceTo(reference.get(kind.a))<tol &&
    axis.clone().applyQuaternion(screw.quaternion).distanceTo(axis)<tol &&
    slide>=-tol && slide<=max+tol && clearance>=-tol &&
    (!hit || Math.abs(clearance)<tol && hit.moving===guard.moving && hit.obstacle===guard.obstacle) &&
    input.welds.every(([a,b])=>{
      const local = reference.get(b).clone().sub(reference.get(a));
      const expected = local.applyQuaternion(groups.get(a).quaternion).add(groups.get(a).position);
      return expected.distanceTo(groups.get(b).position)<tol &&
        groups.get(a).quaternion.angleTo(groups.get(b).quaternion)<tol;
    });
  const display = err => err<1e-12 ? '< 1e−12' : err.toExponential(2);
  $('error').textContent = display(10*feedError)+' mm';
  $('angularError').textContent = display(angularError)+' rad';
  $('proof').textContent = fits ? '几何通过' : '超出误差';
  $('proof').className = fits ? '' : 'error';
  $('state').className = 'live'+(hit?' contact':!reached?' stop':'');
  $('state').textContent = hit ? (reached?'已接触':'接触截停') :
    reached ? '已收敛' : stopped==='joint_limit' ? '已触及限位' : '已停步';
  $('driver').textContent = coordinate==='rotation' ? '旋转' : '进给';
  $('dof').textContent = free+' / '+report.dof_remaining;
  $('gap').textContent = digit(10*(padY-scene.jaw))+' mm';
  $('angle').textContent = digit(turn*360,2);
  $('distance').textContent = digit(10*slide);
  $('rotation').value = turn;
  $('slide').value = 10*slide;
  numeric('turns',turn);
  numeric('mm',10*slide);
  const phase = (Math.round(turn*3600)%3600+3600)%3600/10;
  $('degrees').textContent = digit(phase,1)+'°';
  $('progress').setAttribute('stroke-dasharray',tau*63*phase/360+' '+tau*63);
  $('pointer').setAttribute('transform','rotate('+(-phase)+')');
  const target = coordinate==='slide' ? digit(requested*10)+' mm' : digit(requested/tau)+' 圈';
  $('request').className = hit ? 'contact' : reached ? '' : 'stop';
  const movement = turn>previous ? '正转松开' : turn<previous ? '反转夹紧' : '保持';
  const reason = hit ? '压头接触工件' : stopped==='joint_limit' ? '行程限位' : stopped;
  $('request').textContent = reached ?
    movement+' · 输入 '+target+' · '+result.steps+' 个求解子步' :
    '请求 '+target+'，停在 '+digit(10*slide)+' mm · '+reason;
  draw();
  if (!fits) throw new Error('位姿与螺旋关系、轴线或刚接不符');
  if (!reached || hit) pause();
}
function drive(axis, target, nextGuard=guard) {
  try {
    if (!Number.isFinite(target)) throw new Error('请输入有限数值');
    const result = nextGuard
      ? read(session.driveCoordinateGuarded(id,axis,target,nextGuard))
      : {motion:read(session.driveCoordinate(id,axis,target)), contact:null};
    guard = nextGuard;
    apply(result.motion,result.contact);
    return result.motion.reached;
  } catch (e) { failure(e); return false; }
}
function manual(axis, target) {
  pause();
  drive(axis,target);
}
function numberInput(axis, field, scale, current) {
  const box = $(field);
  box.onfocus = pause;
  box.onchange = () => {
    if (box.value!=='') manual(axis,box.valueAsNumber*scale);
    box.value = digit(current(),6);
  };
  box.onblur = () => { box.value = digit(current(),6); };
  box.onkeydown = e => { if (e.key==='Enter') box.blur(); };
}
numberInput('rotation','turns',tau,()=>turn);
numberInput('slide','mm',.1,()=>slide*10);
$('rotation').oninput = e => manual('rotation',e.target.valueAsNumber*tau);
$('slide').oninput = e => manual('slide',e.target.valueAsNumber/10);
$('thickness').onchange = e => {
  pause();
  const mm = Number(e.target.value);
  // Admit a new part only after making room with the old guard active.
  if (mm>10*(padY-scene.jaw) && !drive('rotation',startTurns*tau)) {
    e.target.value = String(guard ? guard.half_extents[1]*20 : 0);
    return;
  }
  drive('rotation',turn*tau,workpiece(mm));
  e.target.value = String(guard ? guard.half_extents[1]*20 : 0);
};
$('clamp').onclick = () => {
  start(-1);
  goal = 0;
};
$('release').onclick = () => {
  direction = 1;
  manual('slide',Math.min(max,Math.max(startTurns*lead,slide+.6)));
};
$('minus').onclick = () => start(-1,1);
$('plus').onclick = () => start(1,1);
$('quarter').onclick = () => start(1,.25);
$('half').onclick = () => manual('slide',max/2);
$('probe').onclick = () => manual('slide',6);
$('reset').onclick = () => {direction=1; manual('slide',0);};
$('reverse').onclick = () => {
  goal = undefined;
  direction *= -1;
  $('request').textContent = direction>0 ? '下一步正转松开' : '下一步反转夹紧';
  $('request').className = '';
};
function animate(t) {
  if (!playing) return;
  const dt = Math.min(.08, Math.max(0,t-time)/1000);
  time=t;
  const next = turn+dt*direction*Number($('speed').value);
  const last = goal!==undefined && (next-goal)*direction>=0;
  drive('rotation',(last ? goal : next)*tau);
  if (last) pause();
  if (playing) frame = requestAnimationFrame(animate);
}
function start(sign, amount) {
  pause();
  direction=sign;
  if (amount) goal=turn+sign*amount;
  playing=true;
  press('play',true);
  $('action').textContent='暂停';
  time=performance.now();
  frame = requestAnimationFrame(animate);
}
$('play').onclick = () => {
  if (playing) { pause(); return; }
  start(slide>=max-1e-10 ? -1 : slide<=1e-10 ? 1 : direction);
};

// Project the pointer onto the plane through the picked pin, normal to
// the screw axis. The plane follows the measured advance of the solver.
const canvas = renderer.domElement, ray = new T.Raycaster();
const center = reference.get(kind.b);
let grab;
function pointAt(e) {
  const box = canvas.getBoundingClientRect();
  const x = (e.clientX-box.left)/box.width, y = (e.clientY-box.top)/box.height;
  ray.setFromCamera(new T.Vector2(2*x-1,1-2*y),camera);
}
function pinHit() {
  if (Math.abs(ray.ray.direction.y)<.12) return;
  const hit = ray.intersectObjects(world.children,true)
    .find(({object})=>object.isMesh);
  return hit?.object.parent===groups.get(3) ? hit.point : undefined;
}
function pointerPhase(p) {
  return Math.atan2(center.z-p.z,p.x-center.x);
}
canvas.addEventListener('pointerdown',e=>{
  if (grab || e.button!==0) return;
  pointAt(e);
  const point=pinHit();
  if (!point) return;
  e.stopImmediatePropagation();
  pause();
  grab={id:e.pointerId,phase:pointerPhase(point),y:point.y-slide};
  canvas.setPointerCapture(e.pointerId);
  orbit.enabled=false;
  canvas.style.cursor='grabbing';
},true);
canvas.addEventListener('pointermove',e=>{
  pointAt(e);
  if (!grab) {
    if (!e.buttons) canvas.style.cursor=pinHit()?'pointer':'';
    return;
  }
  if (grab.id!==e.pointerId) return;
  const point=ray.ray.at((grab.y+slide-ray.ray.origin.y)/ray.ray.direction.y,new T.Vector3());
  if (Math.hypot(point.x-center.x,point.z-center.z)<.25) return;
  const phase=pointerPhase(point);
  const delta=phase-grab.phase;
  grab.phase=phase;
  drive('rotation',turn*tau+Math.atan2(Math.sin(delta),Math.cos(delta)));
});
function release(e) {
  if (grab?.id!==e.pointerId) return;
  grab=undefined;
  orbit.enabled=true;
  canvas.style.cursor='';
}
for (const name of ['pointerup','pointercancel','lostpointercapture'])
  canvas.addEventListener(name,release);
document.addEventListener('visibilitychange',()=>{ if(document.hidden) pause(); });
try {
  initSync({module:Uint8Array.from(atob($('wasm').textContent),c=>c.charCodeAt(0))});
  $('version').textContent = 'Ansatz WASM '+version();
  session = new MotionSession(input);
  free = read(session.snapshot()).dof_remaining;
  home();
  new ResizeObserver(resize).observe(viewport);
  // The Gallery's zero pose has less than a millimetre of clearance.
  // Open the empty clamp before inserting the first workpiece.
  if (drive('rotation',startTurns*tau))
    drive('rotation',startTurns*tau,workpiece(Number($('thickness').value)));
} catch (e) { failure(e); }
