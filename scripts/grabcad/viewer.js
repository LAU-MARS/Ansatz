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
// A short paint mark on the visible end makes complete turns readable on
// cylindrical knobs. It is an overlay, never part of the collision mesh.
const dial = new T.Mesh(new T.RingGeometry(.56, .94, 10, 1, 0, .28),
  new T.MeshBasicMaterial({color:0xfff7df, transparent:true, side:T.DoubleSide,
    depthWrite:false, polygonOffset:true, polygonOffsetFactor:-2, polygonOffsetUnits:-2}));

function markRotation(step) {
  dial.removeFromParent();
  if (!step.spin || !step.remove) return;
  const {mesh, pivot} = models.get(step.id);
  const center = vector(step.spin.center).sub(pivot);
  const axis = vector(step.spin.axis);
  const point = new T.Vector3();
  const positions = mesh.geometry.getAttribute('position');
  let height = -Infinity, radius = 0;
  for (let i = 0; i < positions.count; i++) {
    point.fromBufferAttribute(positions, i).sub(center);
    const z = point.dot(axis);
    if (z > height + .001) radius = 0;
    height = Math.max(height, z);
    if (z >= height - .001) radius = Math.max(radius, point.addScaledVector(axis, -z).length());
  }
  dial.scale.setScalar(radius);
  dial.position.copy(center).addScaledVector(axis, height + .001);
  dial.quaternion.setFromUnitVectors(new T.Vector3(0, 0, 1), axis);
  mesh.add(dial);
}

const center = new T.Vector3();
const view = new T.Vector3();
let controls, size, tracking, steps, total, selected, turn;
let clock = 0, reverse = false, playing = false, lastTime;
let animation, current, pending, inspecting = false;

// The original rotary-table lab has inline geometry for file:// playback.
// In the batch lab, only transfer meshes for the currently selected assembly.
async function readMeshes(sample, signal) {
  const response = await fetch(sample.mesh, {signal});
  if (!response.ok) throw new Error('HTTP ' + response.status);
  const data = await response.arrayBuffer();
  const header = new DataView(data);
  let offset = 0;
  const parts = sample.parts.map(part => {
    const id = header.getUint32(offset, true);
    const vertices = header.getUint32(offset + 4, true);
    const count = header.getUint32(offset + 8, true);
    if (part.id !== id || !vertices || !count || count % 3) throw new Error('Invalid mesh record');
    offset += 12;
    const positions = new Float32Array(data, offset, vertices * 3);
    offset += vertices * 12;
    const indices = new Uint32Array(data, offset, count);
    offset += count * 4;
    return {...part, positions, indices};
  });
  if (offset !== data.byteLength) throw new Error('Unexpected mesh data');
  return parts;
}

function addPart(part) {
  // Vertices are in the assembled world frame. Each sample gives a rotation
  // about the part pivot and the translation of that pivot, both in world axes.
  const pivot = vector(part.pivot ?? [0, 0, 0]);
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position', new T.Float32BufferAttribute(part.positions, 3));
  geometry.setIndex(Array.isArray(part.indices) ? part.indices : new T.BufferAttribute(part.indices, 1));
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
    // Detached groups are examined at a separate station. Their member
    // poses are local, not additional offsets in the parent scene.
    const before = step.station
      ? new Set([...models.keys()].filter(id => !step.station.includes(id)))
      : new Set(removed);
    const local = step.station
      ? new Map([...models.keys()].map(id => [id, {p:new T.Vector3(), q:new T.Quaternion()}]))
      : state;
    const ids = step.ids ?? [step.id];
    if (!step.station) for (const id of ids) removed.add(id);
    let angle = 0;
    const frames = step.frames.map(({t, poses, turns}) => {
      const last = local.get(step.id);
      for (const update of poses) local.set(update.id, pose(update));
      if (step.spin) angle = turns * 2 * Math.PI;
      else if (t > 0) angle += last.q.angleTo(local.get(step.id).q);
      return {t, state:new Map(local), angle};
    });
    const from = frames[0].state.get(step.id).p;
    const to = frames.at(-1).state.get(step.id).p;
    // Only the original two-sided holder has a deliberate camera flip.
    const back = !current.mesh && to.clone().sub(from).dot(view) < -1e-6;
    const end = start + step.duration_ms;
    const result = {...step, ids, start, end, before, frames, from, to, back};
    start = end;
    return result;
  });
}

function applyStep(step, t) {
  const {frames, id} = step;
  const next = frames.findIndex(frame => frame.t >= t);
  const a = frames[Math.max(0, next - 1)], b = frames[next];
  const u = a === b ? 0 : (t - a.t) / (b.t - a.t);
  // At the start of an assembly step show the incoming part, even when
  // paused exactly on the tick. A removed part still fades out on exit.
  const opacity = step.remove === false ? 1 : 1 - (reversedScale() ? .25 : 1) * T.MathUtils.smoothstep(t, .86, 1);
  const angle = T.MathUtils.lerp(a.angle, b.angle, u);
  dial.material.opacity = opacity;
  for (const {mesh, part, pivot, edges, ghost} of models.values()) {
    const active = step.ids.includes(part.id);
    const related = inspecting && step.blockers.includes(part.id);
    const alpha = active ? opacity : related ? .75 : inspecting ? .19 : 1;
    ghost.visible = $('ghost').getAttribute('aria-pressed') === 'true' && (!step.station || !step.before.has(part.id));
    mesh.visible = !step.before.has(part.id) && alpha > 0;
    if (!active && !mesh.visible) continue;
    const first = a.state.get(part.id), second = b.state.get(part.id);
    mesh.position.lerpVectors(first.p, second.p, u).add(pivot);
    if (step.spin && part.id === id) {
      // Rotate about the measured thread line, including eccentric pivots.
      // Only the screw rotates. A captive pad shares its axial translation.
      mesh.quaternion.setFromAxisAngle(vector(step.spin.axis), angle);
      const arm = pivot.clone().sub(vector(step.spin.center));
      mesh.position.sub(arm).add(arm.applyQuaternion(mesh.quaternion));
    } else {
      mesh.quaternion.slerpQuaternions(first.q, second.q, u);
    }
    mesh.material.color.set(active ? '#f28b38' : related ? '#c34145' : part.color);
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
  let travel = position.distanceTo(origin);
  if (step.station && frames.length > 2 && !step.spin) {
    const corner = frames[1].state.get(id).p;
    if (reverse ? t < frames[1].t : t > frames[1].t)
      travel = origin.distanceTo(corner) + corner.distanceTo(position);
    $('phase').textContent = (t < frames[1].t ? '侧向段' : '轴向段') + ' · ' + step.phase;
  }
  if (step.spin) {
    const phase = step.action === 'adjust' ? '同步调节' : t <= step.spin.change ? '螺旋段' : '自由平移';
    $('phase').textContent = phase + ' · ' + step.phase;
  }
  $('travel').textContent = travel.toFixed(2);
  $('turns').textContent = (Math.abs(angle - (reverse ? frames.at(-1).angle : 0)) / (2 * Math.PI)).toFixed(2);
  if (current.mesh) return;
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
  if (step.spin && step.remove) {
    // Keep the exposed end in sight, including screws on the underside.
    const axis = vector(step.spin.axis);
    const dot = direction.dot(axis);
    if (dot < .42) {
      direction.addScaledVector(axis, -dot);
      if (direction.lengthSq() < 1e-8) direction.copy(camera.up).cross(axis);
      direction.normalize().addScaledVector(axis, .6).normalize();
    }
  }
  controls.target.copy(center);
  camera.position.copy(center).addScaledVector(direction, 5 * size);
  camera.zoom = 1;
  camera.lookAt(center);
  const rotation = new T.Matrix4().makeRotationFromQuaternion(camera.quaternion.clone().invert());
  const moving = models.get(step.id).mesh;
  const follow = $('focus').getAttribute('aria-pressed') === 'true';
  const bounds = new T.Box3();
  if (!follow) {
    for (const [id, {mesh, pivot}] of models) {
      if (step.station && step.before.has(id)) continue;
      const box = mesh.geometry.boundingBox.clone();
      bounds.union(box.translate(pivot.clone().sub(center)).applyMatrix4(rotation));
    }
  }
  if (follow || moving.visible) {
    const sweep = new T.Box3();
    for (const id of step.ids) {
      const {mesh} = models.get(id);
      sweep.union(mesh.geometry.boundingBox.clone()
        .translate(mesh.position.clone().sub(center)).applyMatrix4(rotation));
    }
    if (follow) bounds.copy(sweep);
    else {
      const expanded = bounds.clone().union(sweep);
      const amount = reversedScale() ? 1 : moving.material.opacity;
      bounds.min.lerp(expanded.min, amount);
      bounds.max.lerp(expanded.max, amount);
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
  if (!w || !h || !selected) return;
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
  $('sequence').textContent = inspecting ? '阻挡检查' : reverse ? '装配顺序' : '拆卸顺序';
  const ordered = reverse ? [...steps].reverse() : steps;
  $('scale').replaceChildren();
  for (const [i, step] of ordered.entries()) {
    const li = document.createElement('li');
    const button = document.createElement('button');
    const index = document.createElement('b');
    const text = document.createElement('span');
    const duration = document.createElement('small');
    index.textContent = String(i + 1).padStart(2, '0');
    text.textContent = label(step);
    duration.textContent = inspecting ? step.kind : (step.duration_ms / 1000).toFixed(1) + ' s';
    if (inspecting) button.classList.add('issue');
    if (step.station) button.classList.add('station');
    button.append(index, text, duration);
    button.onclick = () => seek(reverse ? step.end : step.start);
    li.append(button);
    $('steps').append(li);
    step.button = button;
    step.marker = null;
    const end = reversedScale() ? total - step.start : step.end;
    if (!inspecting && end < total) {
      step.marker = document.createElement('i');
      if (step.station) step.marker.classList.add('station');
      step.marker.style.left = (100 * end / total) + '%';
      $('scale').append(step.marker);
    }
  }
  selected = null;
}

function selectStep(step) {
  if (tracking && playing && selected && selected.back !== step.back) {
    turn = {start:performance.now(), angle:selected.back ? Math.PI : 0};
  }
  if (Boolean(step.station) !== Boolean(selected?.station)) {
    tracking = true;
    followPart(false);
  }
  selected = step;
  markRotation(step);
  $('stage').hidden = !step.station && !current.variant;
  $('stage').classList.toggle('variant', Boolean(current.variant));
  $('stage').textContent = [current.variant ? '让位试算副本' : '', step.station ? '独立工位 · 组内拆装' : ''].filter(Boolean).join('　/　');
  const n = steps.indexOf(step);
  $('count').textContent = '第 ' + (reverse ? steps.length - n : n + 1) + ' / ' + steps.length + (inspecting ? ' 件' : ' 步');
  $('operation').textContent = label(step);
  $('detail').textContent = reverse ? step.assembly_detail ?? step.detail : step.detail;
  const blockers = step.blockers.map(id => (inspecting ? '#' + id + ' ' : '') + models.get(id).part.name.split(' · ')[0]);
  const names = blockers.slice(0, 3).join('、') + (blockers.length > 3 ? '等 ' + blockers.length + ' 件' : '');
  const reason = blockers.length ? (inspecting ? '。相关件有' : '。初始阻挡件包括') + names + '。' : '。';
  const evidence = (reversedScale() ? (step.station ? '逆序回放拆卸轨迹。' : '沿拆卸轨迹反向平移。') : '') + step.evidence;
  $('evidence').textContent = evidence + reason;
  $('evidence').title = blockers.join('、');
  if (current.mesh) {
    $('scope').textContent = inspecting ? (step.kind === '可单拆' ? '分离依据' : '阻挡记录') : step.spin ? '旋拧依据' : '验证范围';
    $('phase').textContent = step.phase;
  }
  const active = step.ids.map(id => models.get(id).part.name);
  $('active').textContent = (active.length > 1 ? '当前组 · ' : '当前零件 · ') +
    active.slice(0, 3).join('、') + (active.length > 3 ? '等 ' + active.length + ' 件' : '');
  $('active').title = active.join('、');
  const list = $('steps');
  const rect = step.button.getBoundingClientRect(), area = list.getBoundingClientRect();
  if (rect.top < area.top || rect.bottom > area.bottom) list.scrollTop += rect.top - area.top - 8;
}

// Preserve the original lab's disassembly clock. In the batch lab the
// timeline runs left-to-right in the selected direction, like the step list.
function reversedScale() {
  return current.mesh && reverse;
}

function update() {
  const step = reverse ? steps.find(s => clock <= s.end) : steps.find(s => clock < s.end) ?? steps.at(-1);
  if (selected !== step) selectStep(step);
  const t = inspecting ? 0 : (clock - step.start) / step.duration_ms;
  const removed = clock === total && !reversedScale();
  if (removed) followPart(false);
  applyStep(step, t);
  if (tracking) frameView(step);
  render();
  const elapsed = reversedScale() ? total - clock : clock;
  timeline.value = elapsed;
  $('elapsed').textContent = formatTime(elapsed);
  $('scale').style.setProperty('--progress', (100 * elapsed / total) + '%');
  for (const s of steps) {
    s.marker?.classList.toggle('passed', reversedScale() ? s.start >= clock : s.end <= clock);
    const done = reverse ? s.start >= clock : s.end <= clock;
    s.button.classList.toggle('done', !inspecting && done);
    if (s === step) s.button.setAttribute('aria-current', 'step');
    else s.button.removeAttribute('aria-current');
  }
  const complete = reverse ? !clock : clock === total;
  $('focus').disabled = removed;
  $('status').textContent = complete ? '已完成' : playing ? '回放中' : (reverse ? clock < total : clock > 0) ? '已暂停' : '待播放';
  $('previous').disabled = reverse ? clock === total : !clock;
  $('next').disabled = inspecting ? step === steps.at(-1) : complete;
  $('play').setAttribute('aria-pressed', playing);
  $('playLabel').textContent = playing ? '暂停' : reverse ? '播放装配' : '播放拆卸';
  $('reverse').setAttribute('aria-pressed', reverse);
  $('reverseLabel').textContent = reverse ? '拆卸' : '装配';
  if (inspecting) {
    $('status').textContent = '原位检查';
    $('playLabel').textContent = '静态检查';
    $('elapsed').textContent = formatTime(0);
    timeline.value = 0;
    $('scale').style.setProperty('--progress', '0%');
  }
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

function load(sample, parts) {
  current = sample;
  clearParts();
  $('title').textContent = sample.title;
  $('parts').textContent = sample.parts.length + ' 个零件';
  $('description').textContent = sample.description ?? '';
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
  for (const part of parts) addPart(part);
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
  const normal = vector(sample.up.map(Math.abs)).normalize();
  floor.position.copy(center).addScaledVector(camera.up, -.5 * box.getSize(new T.Vector3()).dot(normal) - size * .001);
  floor.scale.setScalar(size * 3);
  floor.quaternion.setFromUnitVectors(new T.Vector3(0, 0, 1), camera.up);
  controls?.dispose();
  controls = new OrbitControls(camera, renderer.domElement);
  controls.minZoom = .2;
  controls.maxZoom = 15;
  controls.addEventListener('start', manualCamera);
  controls.addEventListener('change', () => { if (!tracking) render(); });
  if (sample.mesh) {
    $('download').hidden = false;
    $('download').href = 'step/' + sample.id + '.step';
    $('mode').hidden = !sample.issues.length;
    $('planned').hidden = !sample.steps.length;
    $('planned').textContent = sample.secondary ? '原件回放' : '规划回放 · ' + sample.steps.length + ' 步';
    $('inspect').textContent = sample.secondary ? '原件检查' : '阻挡检查 · ' + sample.issues.length + ' 件';
    $('relief').hidden = !sample.relief;
  }
  setSequence(!sample.steps.length);
  resize();
}

function setSequence(inspect) {
  inspecting = inspect;
  if (current.mesh) {
    $('planned').setAttribute('aria-pressed', !inspect && !current.variant);
    $('relief').setAttribute('aria-pressed', !!current.variant);
    $('inspect').setAttribute('aria-pressed', inspect);
    $('inspect').disabled = !current.steps.length;
    $('description').textContent = current.description;
    $('note').textContent = current.note;
    for (const id of ['play', 'reverse', 'speed', 'timeline']) $(id).disabled = inspect;
    $('record').href = (current.secondary && !inspect ? 'subassembly/' : 'plans/') + current.id + '.json';
    $('record').hidden = false;
  }
  // Inspection uses a selection index and the unmodified installed state.
  // No path, duration or part removal is inferred for a blocked part.
  steps = inspect ? current.issues.map((issue, i) => {
    const state = new Map([...models.keys()].map(id => [id, {p:new T.Vector3(), q:new T.Quaternion()}]));
    return {...issue, ids:[issue.id], start:i, end:i+1, before:new Set(),
      frames:[{t:0, state, angle:0}], from:new T.Vector3(), to:new T.Vector3()};
  }) : compile(current.steps);
  total = steps.at(-1).end;
  timeline.max = inspect ? 0 : total;
  $('total').textContent = formatTime(inspect ? 0 : total);
  reset();
}

async function openCase(sample, assemblyTime = null, issueId = null, relief = false, moveId = null) {
  if (relief && sample.relief) sample = {...sample, ...sample.relief};
  if (!sample.mesh) return load(sample, sample.parts);
  pending?.abort();
  pending = new AbortController();
  const {signal} = pending;
  if (playing) seek(clock);
  $('error').hidden = true;
  $('loading').hidden = false;
  $('loading').textContent = '正在加载 ' + sample.title + '…';
  viewport.setAttribute('aria-busy', 'true');
  document.querySelector('main').inert = true;
  try {
    const parts = await readMeshes(sample, signal);
    if (signal.aborted) return;
    load(sample, parts);
    const url = new URL(location.href);
    url.searchParams.set('case', sample.id);
    if (sample.variant) url.searchParams.set('relief', '1');
    else url.searchParams.delete('relief');
    url.searchParams.delete('move');
    if (!inspecting && assemblyTime !== null && Number.isFinite(+assemblyTime)) {
      reverse = true;
      buildList();
      seek(total - T.MathUtils.clamp(+assemblyTime * 1000, 0, total));
    } else {
      url.searchParams.delete('assembly');
    }
    const issue = sample.issues.findIndex(row => row.id === Number(issueId));
    if (issue >= 0 && assemblyTime === null && !sample.variant) {
      if (!inspecting) setSequence(true);
      seek(issue);
    } else {
      url.searchParams.delete('part');
    }
    const move = steps.find(s => s.station && s.id === Number(moveId));
    if (move && assemblyTime === null) {
      url.searchParams.set('move', moveId);
      seek(move.start + Math.round(.35 * move.duration_ms));
    }
    history.replaceState(null, '', url);
  } catch (error) {
    if (signal.aborted) return;
    console.error(error);
    if (current && selected) $('cases').value = current.id;
    $('error').textContent = sample.title + ' 加载失败，请刷新或切换样本。';
    $('error').hidden = false;
  } finally {
    if (!signal.aborted) {
      document.querySelector('main').inert = !selected;
      viewport.setAttribute('aria-busy', 'false');
      $('loading').hidden = true;
    }
  }
}

const sourceCase = () => cases[$('cases').selectedIndex];
$('planned').onclick = () => current.variant ? openCase(sourceCase()) : setSequence(false);
$('relief').onclick = () => openCase(sourceCase(), null, null, true,
  current.relief.steps.find(s => s.station)?.id);
$('inspect').onclick = () => current.variant ? openCase(sourceCase(), null, current.issues[0].id) : setSequence(true);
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
timeline.oninput = () => seek(reversedScale() ? total - Number(timeline.value) : Number(timeline.value));
document.addEventListener('visibilitychange', () => {
  if (document.hidden && playing) seek(clock);
});
for (const data of cases) $('cases').add(new Option(data.title, data.id));
$('cases').onchange = () => openCase(cases[$('cases').selectedIndex]);
if (cases[0].mesh) {
  $('gallery').hidden = false;
  const requested = new URLSearchParams(location.search).get('case');
  const initial = cases.find(c => c.id === requested) ?? cases.find(c => c.id === '11') ?? cases[0];
  $('cases').value = initial.id;
}
const params = new URLSearchParams(location.search);
openCase(cases[$('cases').selectedIndex], params.get('assembly'), params.get('part'), params.get('relief') === '1', params.get('move'));
new ResizeObserver(resize).observe(viewport);
