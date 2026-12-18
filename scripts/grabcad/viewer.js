import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';

const $ = id => document.getElementById(id);
const vector = xyz => new T.Vector3(...xyz);
const {cases} = JSON.parse($('data').textContent);
const viewport = $('viewport');
const timeline = $('timeline');
const scene = new T.Scene();
const camera = new T.OrthographicCamera();
let renderer;
try {
  renderer = new T.WebGLRenderer({antialias:true, alpha:true});
} catch (error) {
  $('error').hidden = false;
  throw error;
}
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = T.PCFSoftShadowMap;
renderer.domElement.setAttribute('aria-label', '三维装配体，可拖动旋转或双指缩放');
viewport.prepend(renderer.domElement);

const light = new T.DirectionalLight(0xfff9ec, 2.45);
light.castShadow = true;
light.shadow.mapSize.set(1024, 1024);
light.shadow.bias = -.0006;
const rim = new T.DirectionalLight(0xd7ebff, 1.55);
const floor = new T.Mesh(new T.PlaneGeometry(), new T.ShadowMaterial({opacity:.13}));
floor.receiveShadow = true;
scene.add(floor, light, rim, light.target, new T.HemisphereLight(0xf4fbff, 0xc4d0db, 1.8));
rim.target = light.target;

const models = new Map();
const center = new T.Vector3();
const view = new T.Vector3();
let controls, size, tracking, steps, total, selected, turn;
let clock = 0, reverse = false, playing = false, lastTime;
let animation;

function addPart(part) {
  // Vertices are in the assembled world frame. Each sample gives a rotation
  // about the part pivot and the translation of that pivot, both in world axes.
  const pivot = vector(part.pivot ?? [0, 0, 0]);
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position', new T.Float32BufferAttribute(part.positions, 3));
  geometry.setIndex(part.indices);
  geometry.translate(-pivot.x, -pivot.y, -pivot.z);
  geometry.computeBoundingBox();
  geometry.computeVertexNormals();
  const mesh = new T.Mesh(geometry, new T.MeshStandardMaterial({
    color:part.color, roughness:.49, metalness:.16, side:T.DoubleSide,
    polygonOffset:true, polygonOffsetFactor:1, polygonOffsetUnits:1
  }));
  mesh.position.copy(pivot);
  mesh.castShadow = mesh.receiveShadow = true;
  const edges = new T.LineSegments(new T.EdgesGeometry(geometry, 30),
    new T.LineBasicMaterial({color:0x193a51, transparent:true, opacity:.34}));
  mesh.add(edges);
  const ghost = new T.LineSegments(edges.geometry, new T.LineBasicMaterial({
    color:0x128d8a, transparent:true, opacity:.27, depthWrite:false
  }));
  ghost.position.copy(pivot);
  scene.add(mesh, ghost);
  models.set(part.id, {part, pivot, mesh, edges, ghost});
}

function clearParts() {
  for (const {mesh, edges, ghost} of models.values()) {
    scene.remove(mesh, ghost);
    mesh.geometry.dispose();
    edges.geometry.dispose();
    for (const object of [mesh, edges, ghost]) object.material.dispose();
  }
  models.clear();
}

function pose({translation, rotation}) {
  const axis = vector(rotation);
  const angle = axis.length();
  return {p:vector(translation), q:new T.Quaternion().setFromAxisAngle(axis.normalize(), angle)};
}

// Resolve sparse frame updates once, so backward scrubs and jumps do not
// depend on playback history. The solver samples every turn in arcs < π.
function compile(sequence) {
  let start = 0;
  const removed = new Set();
  const state = new Map([...models.keys()].map(id => [id, {p:new T.Vector3(), q:new T.Quaternion()}]));
  return sequence.map(step => {
    const before = new Set(removed);
    removed.add(step.id);
    let angle = 0;
    const frames = step.frames.map(({t, poses}) => {
      const last = state.get(step.id);
      for (const update of poses) state.set(update.id, pose(update));
      if (t > 0) angle += last.q.angleTo(state.get(step.id).q);
      return {t, state:new Map(state), angle};
    });
    const from = frames[0].state.get(step.id).p;
    const to = frames.at(-1).state.get(step.id).p;
    const back = to.clone().sub(from).dot(view) < -1e-6;
    const end = start + step.duration_ms;
    const result = {...step, start, end, before, frames, from, to, back};
    start = end;
    return result;
  });
}

function applyStep(step, t) {
  const {frames, id} = step;
  const next = frames.findIndex(frame => frame.t >= t);
  const a = frames[Math.max(0, next - 1)], b = frames[next];
  const u = a === b ? 0 : (t - a.t) / (b.t - a.t);
  const opacity = 1 - T.MathUtils.smoothstep(t, .86, 1);
  for (const {mesh, part, pivot, edges, ghost} of models.values()) {
    const active = part.id === id;
    const alpha = active ? opacity : 1;
    ghost.visible = $('ghost').getAttribute('aria-pressed') === 'true';
    mesh.visible = !step.before.has(part.id) && alpha > 0;
    if (!active && !mesh.visible) continue;
    const first = a.state.get(part.id), second = b.state.get(part.id);
    mesh.position.lerpVectors(first.p, second.p, u).add(pivot);
    mesh.quaternion.slerpQuaternions(first.q, second.q, u);
    mesh.material.color.set(active ? '#f28b38' : part.color);
    mesh.material.opacity = alpha;
    if (mesh.material.transparent !== (alpha < 1)) {
      mesh.material.transparent = alpha < 1;
      mesh.material.needsUpdate = true;
    }
    mesh.castShadow = alpha > .5;
    edges.material.opacity = .34 * alpha;
  }
  const origin = reverse ? step.to : step.from;
  const position = a.state.get(id).p.clone().lerp(b.state.get(id).p, u);
  const angle = T.MathUtils.lerp(a.angle, b.angle, u);
  $('travel').textContent = position.distanceTo(origin).toFixed(2);
  $('turns').textContent = (Math.abs(angle - (reverse ? frames.at(-1).angle : 0)) / (2 * Math.PI)).toFixed(2);
  $('phase').textContent = t > step.guided_until
    ? '已脱离 · 自由平移'
    : '约束驱动 · 段内最大残差 ' + step.peak_residual.toExponential(1);
}

function followPart(active) {
  $('focus').setAttribute('aria-pressed', active);
}

// Rotate to the far side only during continuous playback across faces. Direct
// seeks use the target view immediately. Manual orbit, pan or zoom take over.
function frameView(step) {
  let angle = step.back ? Math.PI : 0;
  if (turn) {
    const progress = T.MathUtils.smoothstep(performance.now() - turn.start, 0, 540);
    angle = T.MathUtils.lerp(turn.angle, angle, progress);
    if (progress >= 1) turn = null;
  }
  const direction = view.clone().applyAxisAngle(camera.up, angle);
  controls.target.copy(center);
  camera.position.copy(center).addScaledVector(direction, 5 * size);
  camera.zoom = 1;
  camera.lookAt(center);
  const rotation = new T.Matrix4().makeRotationFromQuaternion(camera.quaternion.clone().invert());
  const moving = models.get(step.id).mesh;
  const follow = $('focus').getAttribute('aria-pressed') === 'true';
  const bounds = new T.Box3();
  if (!follow) {
    for (const {mesh, pivot} of models.values()) {
      const box = mesh.geometry.boundingBox.clone();
      bounds.union(box.translate(pivot.clone().sub(center)).applyMatrix4(rotation));
    }
  }
  if (follow || moving.visible) {
    const sweep = moving.geometry.boundingBox.clone()
      .translate(moving.position.clone().sub(center)).applyMatrix4(rotation);
    if (follow) bounds.copy(sweep);
    else {
      const expanded = bounds.clone().union(sweep);
      bounds.min.lerp(expanded.min, moving.material.opacity);
      bounds.max.lerp(expanded.max, moving.material.opacity);
    }
  }
  const extents = bounds.getSize(new T.Vector3());
  const offset = bounds.getCenter(new T.Vector3()).applyQuaternion(camera.quaternion);
  camera.position.add(offset);
  controls.target.add(offset);
  const aspect = viewport.clientWidth / viewport.clientHeight;
  sizeCamera(Math.max(extents.x / aspect, extents.y) / (follow ? .55 : .81));
  controls.update();
}

function sizeCamera(height) {
  const half = height / 2;
  const width = half * viewport.clientWidth / viewport.clientHeight;
  Object.assign(camera, {left:-width, right:width, top:half, bottom:-half, near:size * .001, far:size * 15});
  camera.updateProjectionMatrix();
}

function drawAxes() {
  const ctx = $('axes').getContext('2d');
  ctx.setTransform(2, 0, 0, 2, 80, 80);
  ctx.clearRect(-40, -40, 80, 80);
  ctx.font = '600 11px Segoe UI, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 1.6;
  const q = camera.quaternion.clone().invert();
  for (const [i, color] of ['#ce6657', '#179779', '#5085c6'].entries()) {
    const p = new T.Vector3().setComponent(i, 1).applyQuaternion(q);
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(23 * p.x, -23 * p.y);
    ctx.stroke();
    ctx.fillText('XYZ'[i], 32 * p.x, -32 * p.y);
  }
}

function render() {
  const direction = camera.position.clone().sub(controls.target).normalize();
  const right = camera.up.clone().cross(direction).normalize();
  light.position.copy(center).addScaledVector(right, -size)
    .addScaledVector(camera.up, 2 * size).addScaledVector(direction, 1.8 * size);
  rim.position.copy(center).addScaledVector(right, size)
    .addScaledVector(camera.up, .5 * size).addScaledVector(direction, -size);
  renderer.render(scene, camera);
  drawAxes();
}

function resize() {
  const {clientWidth:w, clientHeight:h} = viewport;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  if (tracking) frameView(selected);
  else sizeCamera(camera.top * 2);
  render();
}

function formatTime(ms) {
  const seconds = Math.floor(ms / 1000);
  return Math.floor(seconds / 60) + ':' + String(seconds % 60).padStart(2, '0') + '.' + Math.floor(ms % 1000 / 100);
}

function label(step) {
  return reverse ? step.assembly_label ?? step.label : step.label;
}

function buildList() {
  $('steps').replaceChildren();
  $('sequence').textContent = reverse ? '装配顺序' : '拆卸顺序';
  const ordered = reverse ? [...steps].reverse() : steps;
  for (const [i, step] of ordered.entries()) {
    const li = document.createElement('li');
    const button = document.createElement('button');
    const index = document.createElement('b');
    const text = document.createElement('span');
    const duration = document.createElement('small');
    index.textContent = String(i + 1).padStart(2, '0');
    text.textContent = label(step);
    duration.textContent = (step.duration_ms / 1000).toFixed(1) + ' s';
    button.append(index, text, duration);
    button.onclick = () => seek(reverse ? step.end : step.start);
    li.append(button);
    $('steps').append(li);
    step.button = button;
  }
  selected = null;
}

function selectStep(step) {
  if (tracking && playing && selected && selected.back !== step.back) {
    turn = {start:performance.now(), angle:selected.back ? Math.PI : 0};
  }
  selected = step;
  const n = steps.indexOf(step);
  $('count').textContent = '第 ' + (reverse ? steps.length - n : n + 1) + ' / ' + steps.length + ' 步';
  $('operation').textContent = label(step);
  $('detail').textContent = reverse ? step.assembly_detail ?? step.detail : step.detail;
  const blockers = step.blockers.map(id => models.get(id).part.name.split(' · ')[0]);
  const reason = blockers.length ? '。初始阻挡件包括' + blockers.join('、') + '。' : '';
  $('evidence').textContent = step.evidence + reason;
  $('active').textContent = '当前零件 · ' + models.get(step.id).part.name;
  const list = $('steps');
  const rect = step.button.getBoundingClientRect(), area = list.getBoundingClientRect();
  if (rect.top < area.top || rect.bottom > area.bottom) list.scrollTop += rect.top - area.top - 8;
}

function update() {
  const step = reverse ? steps.find(s => clock <= s.end) : steps.find(s => clock < s.end) ?? steps.at(-1);
  if (selected !== step) selectStep(step);
  const t = (clock - step.start) / step.duration_ms;
  if (clock === total) followPart(false);
  applyStep(step, t);
  if (tracking) frameView(step);
  render();
  timeline.value = clock;
  $('elapsed').textContent = formatTime(clock);
  $('scale').style.setProperty('--progress', (100 * clock / total) + '%');
  for (const s of steps) {
    s.marker?.classList.toggle('passed', s.end <= clock);
    const done = reverse ? s.start >= clock : s.end <= clock;
    s.button.classList.toggle('done', done);
    if (s === step) s.button.setAttribute('aria-current', 'step');
    else s.button.removeAttribute('aria-current');
  }
  const complete = reverse ? !clock : clock === total;
  $('focus').disabled = clock === total;
  $('status').textContent = complete ? '已完成' : playing ? '回放中' : (reverse ? clock < total : clock > 0) ? '已暂停' : '待播放';
  $('previous').disabled = reverse ? clock === total : !clock;
  $('next').disabled = complete;
  $('play').setAttribute('aria-pressed', playing);
  $('playLabel').textContent = playing ? '暂停' : reverse ? '播放装配' : '播放拆卸';
  $('reverse').setAttribute('aria-pressed', reverse);
  $('reverseLabel').textContent = reverse ? '拆卸' : '装配';
}

function seek(ms) {
  cancelAnimationFrame(animation);
  playing = false;
  turn = null;
  clock = ms;
  update();
}

function tick(now) {
  const delta = Math.max(0, now - lastTime) * Number($('speed').value);
  lastTime = now;
  clock = T.MathUtils.clamp(clock + (reverse ? -delta : delta), 0, total);
  playing = reverse ? clock > 0 : clock < total;
  update();
  if (playing) animation = requestAnimationFrame(tick);
}

function play(backwards) {
  cancelAnimationFrame(animation);
  if (reverse !== backwards) {
    reverse = backwards;
    buildList();
  }
  if (reverse && !clock) clock = total;
  if (!reverse && clock === total) clock = 0;
  playing = true;
  update();
  lastTime = performance.now();
  animation = requestAnimationFrame(tick);
}

function reset() {
  reverse = false;
  tracking = true;
  followPart(false);
  buildList();
  seek(0);
}

function load(sample) {
  clearParts();
  $('title').textContent = sample.title;
  $('parts').textContent = sample.parts.length + ' 个零件';
  $('description').textContent = sample.description;
  if (/^https?:\/\//.test(sample.source)) {
    const link = document.createElement('a');
    link.href = sample.source;
    link.textContent = 'GrabCAD ↗';
    link.target = '_blank';
    link.rel = 'noopener noreferrer';
    $('source').replaceChildren(link);
  } else {
    $('source').textContent = /GrabCAD/i.test(sample.source) ? sample.source : 'GrabCAD · ' + sample.source;
  }
  for (const part of sample.parts) addPart(part);
  view.copy(vector(sample.camera)).normalize();
  camera.up.copy(vector(sample.up)).normalize();
  const box = new T.Box3();
  for (const {mesh} of models.values()) box.expandByObject(mesh);
  box.getCenter(center);
  size = box.getSize(new T.Vector3()).length();
  light.target.position.copy(center);
  Object.assign(light.shadow.camera, {left:-size, right:size, top:size, bottom:-size, near:.01 * size, far:6 * size});
  light.shadow.camera.updateProjectionMatrix();
  light.shadow.normalBias = .0016 * size;
  floor.position.copy(center).addScaledVector(camera.up, -.5 * box.getSize(new T.Vector3()).dot(camera.up) - size * .001);
  floor.scale.setScalar(size * 3);
  floor.quaternion.setFromUnitVectors(new T.Vector3(0, 0, 1), camera.up);
  controls?.dispose();
  controls = new OrbitControls(camera, renderer.domElement);
  controls.minZoom = .2;
  controls.maxZoom = 15;
  controls.addEventListener('start', manualCamera);
  controls.addEventListener('change', () => { if (!tracking) render(); });
  steps = compile(sample.steps);
  total = steps.at(-1).end;
  timeline.max = total;
  $('total').textContent = formatTime(total);
  $('scale').replaceChildren();
  for (const step of steps.slice(0, -1)) {
    step.marker = document.createElement('i');
    step.marker.style.left = (100 * step.end / total) + '%';
    $('scale').append(step.marker);
  }
  reset();
}

$('play').onclick = () => playing ? seek(clock) : play(reverse);
$('reverse').onclick = () => play(!reverse);
$('previous').onclick = () => seek(reverse
  ? steps.find(s => clock < s.end).end
  : steps.findLast(s => s.start < clock).start);
$('next').onclick = () => seek(reverse ? selected.start : selected.end);
$('reset').onclick = reset;
function manualCamera() {
  turn = null;
  tracking = false;
  followPart(false);
}

$('fit').onclick = () => {
  tracking = true;
  followPart(false);
  update();
};
$('focus').onclick = () => {
  tracking = true;
  followPart($('focus').getAttribute('aria-pressed') !== 'true');
  update();
};
$('flip').onclick = () => {
  manualCamera();
  camera.position.sub(controls.target).applyAxisAngle(camera.up, Math.PI).add(controls.target);
  controls.update();
};
$('ghost').onclick = () => {
  $('ghost').setAttribute('aria-pressed', $('ghost').getAttribute('aria-pressed') !== 'true');
  update();
};
timeline.oninput = () => seek(Number(timeline.value));
document.addEventListener('visibilitychange', () => {
  if (document.hidden && playing) seek(clock);
});
for (const data of cases) $('cases').add(new Option(data.title, data.id));
$('cases').onchange = () => load(cases[$('cases').selectedIndex]);
load(cases[0]);
new ResizeObserver(resize).observe(viewport);
