import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { initSync, MeshMotionSession, version } from 'ansatz';

const $ = id => document.getElementById(id);
const {examples} = JSON.parse($('scenes').textContent);
const pressed = (id, value) => $(id).setAttribute('aria-pressed', String(value));
const rounded = (value, places=2) => String(+value.toFixed(places));
function display(id, value, label) {
  $(id).dataset.value = value;
  $(id).textContent = label ?? value.toLocaleString('en-US');
}
function read(envelope) {
  if (!envelope.ok) throw new Error(envelope.error.message);
  return envelope.result;
}

const viewport = $('viewport');
const world = new T.Scene(), camera = new T.OrthographicCamera();
let renderer;
try {
  renderer = new T.WebGLRenderer({alpha:true,antialias:true});
} catch (error) {
  $('error').hidden = false;
  $('error').textContent = '当前浏览器无法启动 WebGL，请启用硬件加速后重试。';
  $('state').textContent = '初始化失败';
  for (const control of document.querySelectorAll('button,input')) control.disabled = true;
  throw error;
}
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.domElement.setAttribute('aria-label', '装配体三维视图，拖动旋转，滚轮缩放');
viewport.prepend(renderer.domElement);
const sun = new T.DirectionalLight(0xfff6e9, 2.7);
const fill = new T.DirectionalLight(0xe5f2ff, 1.35);
sun.position.set(8,-6,12);
fill.position.set(3,10,-1);
const assembly = new T.Group(), meshes = new Map();
world.add(assembly, sun, fill, new T.HemisphereLight(0xf8fcff,0xcad5de,1.95));

let sample, scene, session, motion, contact, orbit, span, animation;
let isolated = false, edges = true, transparentShell = false;
const crankParts = {
  piston:['活塞',0xffce19], shaft:['驱动曲轴',0xe86428],
  rod:['连杆',0x008c82], slider:['滑杆',0x2c79bb]
};
const fullTurn = () => scene.crank && scene.stopperId==null;
const axes = [0,1,2].map(i => {
  const svg = $('axes');
  const line = document.createElementNS(svg.namespaceURI, 'line');
  const label = document.createElementNS(svg.namespaceURI, 'text');
  const color = ['#c3563c','#168363','#3775b8'][i];
  line.setAttribute('stroke',color);
  line.setAttribute('stroke-width',2);
  label.setAttribute('fill',color);
  label.setAttribute('text-anchor','middle');
  label.textContent = 'XYZ'[i];
  svg.append(line,label);
  return {line,label};
});

function draw() {
  renderer.render(world,camera);
  axes.forEach(({line,label},i) => {
    const axis = new T.Vector3().setComponent(i,1).transformDirection(camera.matrixWorldInverse);
    line.setAttribute('x2',24*axis.x);
    line.setAttribute('y2',-24*axis.y);
    label.setAttribute('x',34*axis.x);
    label.setAttribute('y',-34*axis.y+4);
  });
  const marker = $('contactPoint');
  marker.style.display = contact ? '' : 'none';
  if (contact) {
    const p = new T.Vector3(...contact.point).project(camera);
    marker.setAttribute('cx',(1+p.x)*viewport.clientWidth/2);
    marker.setAttribute('cy',(1-p.y)*viewport.clientHeight/2);
  }
  const block = meshes.get(scene.stopperId);
  const label = $('stopLabel');
  label.style.display = block?.visible ? '' : 'none';
  if (block?.visible) {
    const p = block.localToWorld(block.geometry.boundingSphere.center.clone()).project(camera);
    const x = (1+p.x)*viewport.clientWidth/2, y = (1-p.y)*viewport.clientHeight/2;
    const dx = Math.min(130,viewport.clientWidth*.25)*(x>viewport.clientWidth/2 ? -1 : 1);
    const dy = y+55>viewport.clientHeight ? -42 : 42;
    label.setAttribute('transform','translate('+x+','+y+')');
    const line = label.querySelector('line'), text = label.querySelector('text');
    line.setAttribute('x2',dx);
    line.setAttribute('y2',dy);
    text.setAttribute('text-anchor',dx>0 ? 'start' : 'end');
    text.setAttribute('x',dx+Math.sign(dx)*5);
    text.setAttribute('y',dy+4);
  }
}

function resize() {
  if (!span) return;
  const width = viewport.clientWidth, height = viewport.clientHeight;
  if (!width || !height) return;
  renderer.setSize(width,height,false);
  // Reserve room above and below the model for the toolbar and axis triad.
  const scale = span/Math.min(width,Math.max(height-84,height*.75))/2;
  camera.left = -width*scale;
  camera.right = width*scale;
  camera.top = height*scale;
  camera.bottom = -height*scale;
  camera.updateProjectionMatrix();
  draw();
}

function home() {
  isolated = false;
  highlight();
  const box = new T.Box3().setFromObject(assembly, true);
  const center = box.getCenter(new T.Vector3());
  span = box.getSize(new T.Vector3()).length()*1.03;
  const view = new T.Vector3(...(scene.view ?? [1,-2,1])).normalize();
  camera.position.copy(center).addScaledVector(view,span*2);
  camera.near = span*.01;
  camera.far = span*10;
  camera.zoom = 1;
  orbit.target.copy(center);
  orbit.update();
  resize();
}

function focus() {
  if (isolated) return home();
  if (!contact) return;
  isolated = true;
  highlight();
  const center = new T.Vector3(...contact.point);
  camera.position.add(center.clone().sub(orbit.target));
  orbit.target.copy(center);
  camera.zoom = 3;
  camera.updateProjectionMatrix();
  orbit.update();
  draw();
}

function buildMeshes() {
  assembly.traverse(obj => {
    obj.geometry?.dispose();
    obj.material?.dispose();
  });
  assembly.clear();
  meshes.clear();
  const shades = [0x56718a,0x8099aa,0x466781,0x7693a2,0x97adbb];
  const driver = scene.input.model.constraints.find(c => c.id===scene.driver).kind;
  $('shell').hidden = !scene.shell?.length;
  const accents = new Map();
  if (scene.crank) {
    for (const [key,[name,color]] of Object.entries(crankParts)) {
      const id = scene.crank[key];
      accents.set(id,color);
      $(key).textContent = name+' #'+id+(key==='piston' ? ' 下行程' : '');
      $(key).style.setProperty('--swatch','#'+color.toString(16).padStart(6,'0'));
    }
  }
  for (const part of scene.parts) {
    const geometry = new T.BufferGeometry();
    geometry.setAttribute('position',new T.Float32BufferAttribute(part.positions,3));
    geometry.setIndex(part.indices);
    const material = new T.MeshStandardMaterial({
      side:T.DoubleSide, flatShading:true, roughness:.48, metalness:.24,
      polygonOffset:true, polygonOffsetFactor:1, polygonOffsetUnits:1
    });
    const mesh = new T.Mesh(geometry, material);
    mesh.name = part.name;
    const accent = part.entity===scene.stopperId ? 0xdf3829 : accents.get(part.entity);
    mesh.userData.base = accent ?? (!scene.crank && part.entity===driver.b ? 0x128c81 : shades[part.entity%shades.length]);
    if (accent) {
      material.emissive.set(accent);
      material.emissiveIntensity = .17;
    }
    if (part.entity===scene.stopperId) geometry.computeBoundingSphere();
    mesh.add(new T.LineSegments(new T.EdgesGeometry(geometry,35),
      new T.LineBasicMaterial({color:0x163346, transparent:true, opacity:.34})));
    meshes.set(part.entity, mesh);
    assembly.add(mesh);
  }
  const triangles = scene.parts.reduce((sum,p) => sum+p.indices.length/3,0);
  $('geometry').textContent = meshes.size+' / '+triangles.toLocaleString('en-US');
  $('exemptionCount').textContent = scene.exclude.length;
  $('exemptions').replaceChildren(...scene.exclude.map(pair => {
    const row = document.createElement('li');
    row.textContent = pair.map(id => '#'+id+' '+meshes.get(id).name).join('  ·  ');
    return row;
  }));
}

function highlight() {
  pressed('focus', isolated);
  pressed('shell', transparentShell);
  $('focus').disabled = !contact;
  for (const [id,mesh] of meshes) {
    const side = contact ? contact.pair.indexOf(id) : -1;
    const shell = transparentShell && scene.shell.includes(id);
    mesh.material.transparent = shell;
    mesh.material.depthWrite = !shell;
    mesh.material.opacity = shell ? (side>=0 ? .3 : scene.crank ? .055 : .1) : 1;
    mesh.visible = !isolated || side>=0;
    mesh.children[0].visible = edges;
    mesh.children[0].material.opacity = shell ? (scene.crank ? .09 : .14) : .34;
    const keepColor = id===scene.crank?.piston || id===scene.stopperId;
    mesh.material.color.set(!contact || keepColor ? mesh.userData.base :
      side===0 ? 0xef641d : side===1 ? 0x018981 : 0x9cabb8);
  }
}

function showContact(hit) {
  contact = hit;
  if (isolated && !hit) home();
  else highlight();
  $('witness').hidden = !hit;
  if (!hit) {
    $('pair').textContent = '当前没有触发截停的零件对。';
    delete $('gap').dataset.value;
    return;
  }
  $('pair').replaceChildren(...hit.pair.map((id,i) => {
    const row = document.createElement('div');
    row.dataset.id = id;
    const mesh = meshes.get(id);
    row.style.setProperty('--swatch','#'+mesh.material.color.getHexString());
    row.textContent = '#'+id+'　'+mesh.name;
    if (hit.triangles) row.title = '接触三角形 #'+hit.triangles[i];
    return row;
  }));
  display('gap',hit.gap,rounded(hit.gap*10,5)+' mm');
  $('position').textContent = hit.point.map(v => rounded(v*10,2)).join(', ');
}

const reasons = {
  collision:'接触截停', joint_limit:'关节限位', singular:'奇异位姿', branch_change:'分支切换',
  not_converged:'未收敛', step_too_large:'步长过大', budget:'预算用尽', locked_coordinate:'关节锁定'
};
const format = value => scene.unit==='rad' ? rounded(value*180/Math.PI,3)+'°' : rounded(value*10,3)+' mm';
const fraction = value => T.MathUtils.clamp((value-scene.start)/(scene.target-scene.start),0,1);
const at = progress => scene.start + (scene.target-scene.start)*progress;

function updateControls() {
  const progress = fraction(motion.applied);
  const running = animation !== undefined;
  const stopped = motion.stopped;
  const finished = progress>=1-1e-9;
  $('state').dataset.stop = stopped ?? '';
  const endLabel = fullTurn() ? '已完成一周' : '已到终点';
  $('state').textContent = stopped ? reasons[stopped] ?? stopped :
    running ? '推进中' : finished ? endLabel : progress>0 ? '已暂停' : '就绪';
  pressed('play',running);
  const playLabel = fullTurn() ? (finished ? '重播一周' : '运转一周') : '推进至接触';
  $('playText').textContent = running ? '暂停' : playLabel;
  $('play').disabled = (finished && !fullTurn()) || stopped==='collision';
  $('reverse').disabled = progress<1e-9;
  $('target').value = progress*100;
  $('target').setAttribute('aria-valuetext',format(motion.applied));
  $('target').parentElement.style.setProperty('--accepted',progress*100+'%');
  $('requestTick').hidden = motion.reached;
  $('requestTick').style.left = fraction(motion.requested)*100+'%';
  for (const id of ['applied','requested']) display(id,motion[id],format(motion[id]));
}

function pause() {
  if (animation===undefined) return;
  cancelAnimationFrame(animation);
  animation = undefined;
  updateControls();
}

function failure(error) {
  pause();
  $('error').textContent = '运动已中止。'+(error.error?.message ?? error.message ?? String(error));
  $('error').hidden = false;
  $('state').dataset.stop = 'error';
  $('state').textContent = '求解异常';
  for (const id of ['play','reverse','probe','target']) $(id).disabled = true;
}

function drive(value) {
  try {
    const result = read(session.drive(scene.driver,scene.channel ?? null,value));
    const {report} = result.motion;
    if (report.outcome!=='converged') throw new Error('当前位姿未收敛');
    // All interactions use the protected session. Only its committed poses
    // determine rendered geometry, including at a truncated drive.
    for (const {id,geometry:{pose}} of report.entities) {
      const mesh = meshes.get(id);
      if (!mesh) continue;
      const {x,y,z} = pose.translation;
      mesh.position.set(x,y,z);
      if (id===scene.crank?.piston) {
        const stroke = (scene.crank.top-y)*10;
        display('stroke',stroke,rounded(stroke,3)+' mm');
      }
      const axis = new T.Vector3(...pose.rotation.vector);
      const angle = axis.length();
      if (angle) mesh.quaternion.setFromAxisAngle(axis.normalize(),angle);
      else mesh.quaternion.identity();
    }
    motion = result.motion;
    for (const id of ['pairs','excluded','candidates','triangle_tests']) display(id,result.stats[id]);
    showContact(result.contact);
    updateControls();
    draw();
    return motion.reached && !motion.stopped;
  } catch (error) {
    failure(error);
    return false;
  }
}

function play() {
  if (animation!==undefined) return pause();
  if (fullTurn() && fraction(motion.applied)>=1-1e-9 && !reset()) return;
  let last = performance.now();
  function frame(now) {
    const duration = scene.crank ? 5000 : 3000;
    const progress = Math.min(1,fraction(motion.applied)+T.MathUtils.clamp(now-last,10,90)/duration);
    last = now;
    if (!drive(at(progress)) || progress===1) return pause();
    animation = requestAnimationFrame(frame);
  }
  animation = requestAnimationFrame(frame);
  updateControls();
}

function reset() {
  pause();
  $('error').hidden = true;
  $('target').disabled = $('probe').disabled = false;
  try {
    session?.free();
    session = undefined;
    const meshes = scene.parts.map(({entity,positions,indices}) => ({entity,positions,indices}));
    session = new MeshMotionSession(scene.input,{meshes, exclude:scene.exclude, clearance:scene.clearance});
    return drive(scene.start);
  } catch (error) { failure(error); return false; }
}

function configure(install) {
  pause();
  scene = sample;
  if (install) {
    const {input,part,description} = sample.withStop;
    scene = {...sample,input,description,parts:[...sample.parts,part],stopperId:part.entity};
  }
  $('stopper').hidden = !sample.withStop;
  $('stopper').textContent = install ? '卸下测试挡块' : '安装测试挡块';
  pressed('stopper',install);
  $('crankInfo').hidden = !scene.crank;
  $('sample').textContent = 'Fusion 360  /  '+scene.sample;
  $('title').textContent = scene.title;
  $('driver').textContent = '驱动关节 #'+scene.driver+'　'+(scene.unit==='rad' ? '旋转' : '平移');
  $('description').textContent = scene.description;
  $('clearance').textContent = '截停间隙 '+rounded(scene.clearance*10,5)+' mm';
  $('from').textContent = format(scene.start);
  $('to').textContent = format(scene.target);
  buildMeshes();
  reset();
}

function select() {
  pause();
  sample = examples.find(s => s.key===location.hash.slice(1)) ?? examples[0];
  for (const button of $('samples').children) {
    const active = button.dataset.key===sample.key;
    button.setAttribute('aria-pressed',String(active));
    if (active) button.scrollIntoView({block:'nearest',inline:'nearest'});
  }
  transparentShell = !!sample.shell?.length;
  configure(false);
  orbit?.dispose();
  camera.up.set(...(scene.up ?? [0,0,1])).normalize();
  orbit = new OrbitControls(camera, renderer.domElement);
  orbit.minZoom = .2;
  orbit.maxZoom = 32;
  orbit.addEventListener('change',draw);
  home();
}

$('target').oninput = e => {
  const requested = at(e.target.valueAsNumber/100);
  pause();
  drive(requested);
};
$('play').onclick = play;
$('reverse').onclick = () => { pause(); drive(at(Math.max(0,fraction(motion.applied)-.15))); };
$('probe').onclick = () => { pause(); drive(scene.target); };
$('reset').onclick = reset;
$('focus').onclick = focus;
$('home').onclick = home;
$('stopper').onclick = () => configure(scene.stopperId==null);
$('shell').onclick = () => { transparentShell = !transparentShell; highlight(); draw(); };
$('edges').onclick = () => { edges = !edges; pressed('edges',edges); highlight(); draw(); };
document.addEventListener('visibilitychange', () => { if (document.hidden) pause(); });
try {
  initSync({module:Uint8Array.from(atob($('wasm').textContent),c=>c.charCodeAt(0))});
  $('version').textContent = 'Ansatz WASM '+version()+'  /  Parry';
  examples.forEach((example,i) => {
    const button = document.createElement('button');
    const index = document.createElement('span');
    index.textContent = String(i+1).padStart(2,'0');
    button.append(index,example.title);
    button.dataset.key = example.key;
    button.onclick = () => { location.hash = example.key; };
    $('samples').append(button);
  });
  window.addEventListener('hashchange',select);
  new ResizeObserver(resize).observe(viewport);
  select();
} catch (error) { failure(error); }
