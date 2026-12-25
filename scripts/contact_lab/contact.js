import { initSync, ContactSession, version } from 'ansatz';
import { createStage } from './stage.js';

const $ = id => document.getElementById(id);
const scenes = JSON.parse($('scenes').textContent);
const end = Number($('target').max);
const parts = {
  2:{name:'推块', color:'#008878', mark:'drive', key:'driver'},
  3:{name:'滑块 A', color:'#efa52c', key:'follower'},
  5:{name:'滑块 B', color:'#397dca', key:'followerB'},
  4:{name:'固定挡块', color:'#da4b38', mark:'stop', key:'stopper'}
};
const reasons = {
  blocked:'受阻停止', joint_limit:'关节限位', budget:'预算用尽', not_converged:'未收敛'
};
const pressed = (id,on) => $(id).setAttribute('aria-pressed',String(on));
const format = n => n.toFixed(2);
function display(id,value,label) {
  $(id).dataset.value = value;
  $(id).textContent = label;
}

let stage, session, scene, motion, animation, direction = 0;
const initial = new Map();
const axis = id => scene===scenes.wedge && id!==2 ? 'z' : 'x';

function read(envelope) {
  if (!envelope.ok) throw new Error(envelope.error.message);
  return envelope.result;
}

function buildTable() {
  $('parts').replaceChildren();
  for (const id of [2,3,5,4]) {
    if (!initial.has(id)) continue;
    const {key,color,name} = parts[id];
    const row = $('parts').insertRow();
    row.dataset.id = id;
    const tag = document.createElement('span');
    tag.className = 'legend';
    tag.style.setProperty('--swatch', color);
    tag.textContent = name+' #'+id;
    row.insertCell().append(tag);
    row.insertCell().id = key;
    row.insertCell().id = key+'Delta';
  }
}

const pairName = pair => pair.map(id => parts[id].name).join(' · ');

function showContacts({contacts,events,blocking_pair}) {
  for (const {at,kind,pair} of events) {
    const line = document.createElement('div');
    line.dataset.kind = kind;
    line.dataset.at = at;
    line.textContent = 'X = '+format(at)+' mm　'+pairName(pair)+(kind==='engage' ? ' 接触' : ' 分离');
    $('events').prepend(line);
    if ($('events').childElementCount>6) $('events').lastChild.remove();
  }
  $('history').hidden = !$('events').childElementCount;
  display('contacts',contacts.length,contacts.length+' 对');
  const expanded = new Set([...$('pairs').querySelectorAll('[open]')].map(row => row.dataset.pair));
  const vector = v => v.map(n => +n.toFixed(4)).join(', ');
  $('pairs').replaceChildren(...contacts.map(({pair,point,normal,gap}) => {
    const row = document.createElement('details');
    row.dataset.pair = pair.join('-');
    row.open = expanded.has(row.dataset.pair);
    const summary = document.createElement('summary');
    const blocking = row.dataset.pair===blocking_pair?.join('-');
    row.dataset.blocking = blocking;
    summary.textContent = pairName(pair)+(blocking ? '（阻挡）' : '');
    const distance = document.createElement('span');
    distance.textContent = '间隙 '+(+gap.toFixed(6))+' mm';
    summary.prepend(distance);
    const info = document.createElement('p');
    info.textContent = '接触点 ('+vector(point)+') mm　法向 ('+vector(normal)+')';
    row.append(summary,info);
    return row;
  }));
}

function controls() {
  const {applied,requested,reached,stopped,contacts} = motion;
  const touching = contacts.some(({pair}) => pair.includes(2));
  const follower = motion.report.entities.find(e => e.id===3).geometry.pose;
  const pushed = follower.translation[axis(3)] > initial.get(3)+1e-8;
  const status = stopped ? (reasons[stopped] ?? stopped) :
    direction<0 ? '退回中' : touching ? '推块接触' :
      direction>0 ? '推进中' : pushed ? '已脱离' : applied>0 ? '未接触' : '就绪';
  Object.assign($('state').dataset,{stop:stopped ?? '',running:direction!==0,reached});
  if ($('state').textContent!==status) $('state').textContent = status;
  $('description').textContent = stopped==='blocked' ? '滑块被挡块挡住。反向退回推块，观察滑块的位置。' :
    pushed && !touching ? '推块已与滑块分离。再次推进时，推块会先走过空隙。' :
    scene===scenes.push ? '沿 X 轴推进推块，观察它何时开始推动滑块。' :
    scene===scenes.wedge ? '推块沿 X 轴前进，45° 斜面将滑块沿 Z 轴顶起。' :
    '滑块 A 先移动，再推动滑块 B，直到挡块限制行程。';
  for (const id of ['applied','requested']) display(id,motion[id],format(motion[id])+' mm');
  $('target').value = applied;
  $('target').setAttribute('aria-valuetext',format(applied)+' mm');
  $('target').parentElement.style.setProperty('--accepted',applied/end*100+'%');
  $('requestTick').hidden = reached;
  $('requestTick').style.left = requested/end*100+'%';
  pressed('play',direction>0);
  pressed('reverse',direction<0);
  $('play').querySelector('span').textContent = direction>0 ? '暂停' : '推进至受阻';
  $('reverse').querySelector('span').textContent = direction<0 ? '暂停' : '反向退回';
  $('play').disabled = (stopped==='blocked' || applied>=end) && direction===0;
  $('reverse').disabled = applied<=0;
  $('reverse').classList.toggle('primary',$('play').disabled);
}

function show(result) {
  motion = result;
  for (const {id,geometry:{pose}} of result.report.entities) {
    if (!initial.has(id)) continue;
    const value = pose.translation[axis(id)];
    const delta = value - initial.get(id);
    const prefix = scene===scenes.wedge ? axis(id).toUpperCase()+' ' : '';
    display(parts[id].key,value,prefix+format(value));
    display(parts[id].key+'Delta',delta,(delta>0 ? '+' : '')+format(delta));
  }
  showContacts(result);
  controls();
  stage.show(result);
}

function pause() {
  if (!direction) return;
  cancelAnimationFrame(animation);
  direction = 0;
  controls();
}

function failure(error) {
  pause();
  $('error').textContent = error.error?.message ?? error.message ?? String(error);
  $('error').hidden = false;
  $('state').textContent = '运行异常';
  $('state').dataset.stop = 'error';
  for (const id of ['play','reverse','probe','target']) $(id).disabled = true;
}

function reset() {
  pause();
  try {
    session?.free();
    session = undefined;
    session = new ContactSession(scene);
    const snapshot = read(session.snapshot());
    initial.clear();
    for (const {id,geometry:{pose}} of snapshot.report.entities) {
      if (parts[id]) initial.set(id,pose.translation[axis(id)]);
    }
    buildTable();
    $('events').replaceChildren();
    $('history').open = false;
    $('error').hidden = true;
    $('probe').disabled = $('target').disabled = false;
    show(snapshot);
  } catch (error) { failure(error); }
}

function drive(target) {
  try {
    show(read(session.drive(target)));
    return motion.reached && !motion.stopped;
  } catch (error) { failure(error); return false; }
}

function play(sign) {
  const toggle = direction===sign;
  pause();
  if (toggle) return;
  direction = sign;
  controls();
  let last = performance.now();
  function frame(now) {
    // Time increments the input only. Never interpolate or prescribe a follower pose.
    const step = Math.max(1,Math.min(100,now-last))/360;
    last = now;
    const target = Math.max(0,Math.min(end,motion.applied+sign*step));
    if (!drive(target) || target===end || target===0) return pause();
    animation = requestAnimationFrame(frame);
  }
  animation = requestAnimationFrame(frame);
}

function select() {
  const hash = location.hash.slice(1);
  const key = Object.hasOwn(scenes,hash) ? hash : 'push';
  scene = scenes[key];
  for (const id of Object.keys(scenes)) pressed(id,id===key);
  const wedge = key==='wedge';
  $('sample').textContent = (wedge ? '斜面顶升' : '直线移动副')+'  /  驱动关节 #'+scene.driver;
  $('motionTitle').textContent = wedge ? '水平与竖直运动' : '沿 X 轴的运动';
  $('explanation').textContent = wedge ?
    '只有推块接受水平驱动。滑块由斜面顶升，退回推块后仍停在原高度。本实验不模拟重力。' :
    '仅推块有驱动输入。滑块受推时沿导轨移动，推块退回后滑块停在原处。重置运动可恢复全部初始位置。';
  stage.select(scene.boxes,wedge);
  reset();
  stage.home();
}

try {
  initSync({module:Uint8Array.from(atob($('wasm').textContent),c => c.charCodeAt(0))});
  $('version').textContent = 'Ansatz WASM '+version()+'  /  ContactSession';
  stage = createStage(parts);
  for (const key of Object.keys(scenes)) $(key).onclick = () => { location.hash = key; };
  window.addEventListener('hashchange',select);
  $('target').oninput = event => {
    const target = event.target.valueAsNumber;
    pause();
    drive(target);
  };
  $('play').onclick = () => play(1);
  $('reverse').onclick = () => play(-1);
  $('probe').onclick = () => { pause(); drive(end); };
  $('reset').onclick = reset;
  document.addEventListener('visibilitychange', () => { if (document.hidden) pause(); });
  select();
} catch (error) {
  failure(error);
  for (const button of document.querySelectorAll('button')) button.disabled = true;
}
