import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { initSync, version, solve } from 'ansatz';

const el = id => document.getElementById(id);
const samples = JSON.parse(el('scenes').textContent);
const viewport = el('viewport');
const params = new URLSearchParams(location.search);
const manual = params.has('manual');
const radians = Math.PI / 180;
const degrees = a => (Math.abs(a) < 0.05 ? 0 : a).toFixed(1) + '°';
initSync({ module: Uint8Array.from(atob(el('wasm').textContent), c => c.charCodeAt(0)) });
el('version').textContent = 'WASM ' + version();

const renderer = new T.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = T.PCFSoftShadowMap;
viewport.appendChild(renderer.domElement);

const scene = new T.Scene();
const camera = new T.OrthographicCamera();
const controls = new OrbitControls(camera, renderer.domElement);
controls.enablePan = false;
controls.minZoom = 0.5;
controls.maxZoom = 5;
const sun = new T.DirectionalLight(0xfff9f2, 2.05);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
sun.shadow.bias = -0.00025;
const rim = new T.DirectionalLight(0xe1f2ff, 1.35);
scene.add(sun, sun.target, rim, new T.HemisphereLight(0xf6fbff, 0xbdcddd, 1.78));

let sample, model, drive, gears, playing, active, pivot, size, clock, lastTime, displayed;
const bodies = new Map();
function setupMeshes() {
  if (active) {
    scene.remove(active);
    active.traverse(o => { o.geometry?.dispose(); o.material?.dispose(); });
  }
  active = new T.Group();
  scene.add(active);
  bodies.clear();
  for (const e of model.entities) {
    const group = new T.Group();
    active.add(group);
    bodies.set(e.id, group);
  }
  for (const part of sample.parts) {
    const geo = new T.BufferGeometry();
    geo.setAttribute('position', new T.Float32BufferAttribute(part.positions, 3));
    geo.setIndex(part.indices);
    geo.computeVertexNormals();
    const mesh = new T.Mesh(geo, new T.MeshStandardMaterial({
      color: part.color, roughness: .57, metalness: .16, flatShading: true, side: T.DoubleSide,
      polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1,
    }));
    mesh.castShadow = mesh.receiveShadow = true;
    // The front plate hides the teeth and their engagement in this view.
    if (part.name === 'podstawa:1') {
      Object.assign(mesh.material, { transparent: true, opacity: .19, depthWrite: false });
      mesh.castShadow = false;
    }
    const edges = new T.EdgesGeometry(geo, 32);
    mesh.add(new T.LineSegments(edges, new T.LineBasicMaterial({
      color: 0x1d3441, transparent: true, opacity: .42
    })));
    bodies.get(part.entity).add(mesh);
  }
  // Mark the outer face of each gear to make the rotation of equal teeth visible.
  // These dots are local to the solved shafts and are not part of the source OBJ.
  if (gears) for (const id of [2,3,4]) {
    const mark = new T.Mesh(new T.CircleGeometry(.112, 28),
      new T.MeshBasicMaterial({color:0xfff6d6, side:T.DoubleSide}));
    mark.position.set(0,1.27,-.006);
    bodies.get(id).add(mark);
  }
}

function resize() {
  const w = viewport.clientWidth, h = viewport.clientHeight, ratio = w / h;
  const half = size * Math.max(1, (gears ? 1.22 : .85) / ratio) / 2;
  Object.assign(camera, {left:-half*ratio, right:half*ratio, top:half, bottom:-half});
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
  render();
}
function home() {
  const isolated = gears && !bodies.get(1).visible;
  size = !gears ? 286 : isolated ? 18.5 : 21.5;
  pivot = new T.Vector3(...(!gears ? [36, -22, 104] : isolated ? [2, 6.1, -9] : [1, 4.65, -7.8]));
  camera.up.set(...(gears ? [0,1,0] : [0,0,1]));
  camera.position.copy(pivot).addScaledVector(
    new T.Vector3(...(!gears ? [.86, -1.5, .94] :
      isolated ? [-.35,.54,-1.75] : [-.84, 1.26, -1.32])).normalize(), size*2);
  camera.near = size / 100;
  camera.far = size * 6;
  camera.zoom = 1;
  controls.target.copy(pivot);
  sun.target.position.copy(pivot);
  sun.position.copy(pivot).addScaledVector(new T.Vector3(...(gears ? [1,2,-1.4] : [.45,-1,2])), size);
  rim.position.copy(pivot).addScaledVector(new T.Vector3(-1,.6,1), size);
  Object.assign(sun.shadow.camera, {near:size / 100, far:size*5, left:-size, right:size, bottom:-size, top:size});
  sun.shadow.normalBias = size*.001;
  sun.shadow.camera.updateProjectionMatrix();
  controls.update();
  resize();
}
function render() { renderer.render(scene, camera); }

function setPlaying(on) {
  playing = on;
  lastTime = performance.now();
  el('play').setAttribute('aria-label', on ? '暂停' : '播放');
  const path = on ? 'M6 4h4v16H6zM14 4h4v16h-4z' : 'M6 3L21 12L6 21Z';
  el('play').innerHTML = '<svg width="20" height="20" viewBox="0 0 24 24" fill="currentColor"><path d="'+path+'"/></svg>';
}

// The only user-controlled variable is the drive. Every displayed transform is
// obtained from a successful solve, including both passive roller shafts.
function update(angle, show = true) {
  drive.drive = angle;
  const env = solve(model);
  if (!env.ok || env.result.outcome !== 'converged') {
    setPlaying(false);
    el('state').textContent = env.error?.kind || env.result.outcome;
    el('state').className = 'error';
    return false;
  }
  const { entities, diagnostics: d } = env.result;
  model.entities = entities;
  if (!show) return true;
  for (const entity of entities) {
    const pose = entity.geometry.pose, p = pose.translation;
    const group = bodies.get(entity.id);
    group.position.set(p.x, p.y, p.z);
    const axis = new T.Vector3(...pose.rotation.vector);
    const length = axis.length();
    if (length) group.quaternion.setFromAxisAngle(axis.normalize(), length);
    else group.quaternion.identity();
  }
  el('state').className = '';
  el('state').textContent = '已收敛';
  el('dof').textContent = d.dof_remaining;
  el('iters').textContent = d.iterations;
  el('residual').textContent = Math.abs(d.max_residual.residual).toExponential(2);
  for (const j of d.joints) el('angle'+j.constraint_id).textContent = degrees(j.value / radians);
  el('drive').value = angle / radians;
  el('value').textContent = degrees(angle / radians);
  render();
  return true;
}

function frame(n) {
  // Integer frame steps match the evaluator's replay. No pose interpolation.
  const count = sample.targets.length - 1;
  const target = Math.max(0, Math.min(count, n));
  if (displayed === null || target < displayed) {
    model = structuredClone(sample.model);
    drive = model.constraints.find(c => c.id === sample.driveId).kind;
    displayed = -1;
  }
  while (displayed < target) {
    if (!update(sample.targets[displayed+1], displayed+1 === target)) return false;
    displayed++;
  }
  return true;
}

function choose(index) {
  sample = samples[index];
  gears = index === 0;
  model = structuredClone(sample.model);
  el('gears').setAttribute('aria-pressed', gears);
  el('door').setAttribute('aria-pressed', !gears);
  el('isolate').hidden = !gears;
  el('isolate').setAttribute('aria-pressed', 'false');
  el('code').textContent = sample.id;
  el('index').textContent = gears ? '01' : '02';
  el('title').textContent = gears ? '三齿轮传动' : '铰链门开合';
  el('caption').textContent = gears ? '44 个实例 · 3 根转轴 · 1 个输入' : '固定门框 · 1 个转动副 · 0–90°';
  el('notes').textContent = gears
    ? '三个齿轮均为 23 齿。实验补入两组 −1 传动比，手柄驱动输入轴，其余两轴由求解器联动。下方托辊保持原位。'
    : '转轴来自原装配的铰链边。按源文件限位驱动门板，求解后核对全部顶点的运动轨迹。';
  const metrics = sample.stats.eval;
  el('passed').textContent = metrics.passed+' / '+(metrics.passed + metrics.failed);
  const rows = gears ? [[6,2,'手柄输入'],[3,3,'中间辊'],[4,4,'末端辊']] : [[2,2,'门板']];
  el('angles').replaceChildren();
  for (const [cid, entity, label] of rows) {
    const color = sample.parts.find(p => p.entity === entity).color;
    const row = document.createElement('div');
    row.className = 'row';
    row.innerHTML = '<span><em style="background:'+color+'"></em>'+label+
      '<small>Rev'+(gears ? cid : 1)+'</small></span><span class="number" id="angle'+cid+'"></span>';
    el('angles').append(row);
  }
  const max = Math.round(sample.max / radians);
  el('drive').max = max;
  el('ticks').innerHTML = (gears ? [0,90,180,270,360] : [0,30,60,90]).map(v => '<span>'+v+'°</span>').join('');
  clock = 0;
  displayed = null;
  setupMeshes();
  home();
  setPlaying(!manual);
  frame(0);
}
function animate(now) {
  if (playing) {
    clock += Math.max(0, Math.min(100, now - lastTime)) * .03;
    const n = sample.targets.length - 1;
    // Process missed drive samples in sequence on slower displays.
    if (clock >= n) { frame(n); clock %= n; }
    if (playing) frame(Math.floor(clock));
  }
  lastTime = now;
  requestAnimationFrame(animate);
}

el('home').onclick = home;
el('gears').onclick = () => choose(0);
el('door').onclick = () => choose(1);
el('play').onclick = () => setPlaying(!playing);
el('isolate').onclick = () => {
  const base = bodies.get(1);
  base.visible = !base.visible;
  el('isolate').setAttribute('aria-pressed', !base.visible);
  home();
};
el('drive').oninput = () => {
  setPlaying(false);
  const goal = Number(el('drive').value) * radians;
  const from = drive.drive;
  // Stay on the local branch even after large slider jumps.
  const steps = Math.max(1, Math.ceil(Math.abs(goal-from) / (5*radians)));
  for (let i=1;i<=steps;i++) if (!update(from+(goal-from)*i/steps, i===steps)) return;
  displayed = null;
  const t = goal / sample.max;
  clock = (gears ? t : Math.acos(1-2*t)/(2*Math.PI)) * (sample.targets.length-1);
};
controls.addEventListener('change', render);
new ResizeObserver(resize).observe(viewport);
choose(params.get('sample') === 'door' ? 1 : 0);
if (manual) window.driveFrame = frame;
requestAnimationFrame(animate);
