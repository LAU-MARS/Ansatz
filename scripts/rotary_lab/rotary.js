import { initSync, RotarySession, version } from 'ansatz';
import { createStage } from './stage.js';

const $ = id => document.getElementById(id);
const fixtures = JSON.parse($('scenes').textContent);
const rad = Math.PI/180;
const degrees = value => value/rad;
const fmt = (value,d=2) => Number(value.toFixed(d))===0 ? (0).toFixed(d) : value.toFixed(d);
const descriptions = {
  cam: {
    title:'偏心凸轮顶杆', output:'顶杆升程', model:'偏心 5 mm　滚子 R3', speed:85,
    parts:['凸轮','滚子顶杆'], colors:['#008779','#e8a631'],
    tip:'凸轮推动滚子抬升。关闭回位预紧，再转一圈，观察顶杆何时脱离凸轮。',
    help:'回位预紧使顶杆始终靠向凸轮。关闭后，顶杆脱离时留在原高度。这里不计算重力和弹簧力。'
  },
  gears: {
    title:'渐开线直齿轮',output:'从动轴转角',model:'模数 1.5　压力角 20°',speed:52,
    parts:['主动轮','从动轮'],colors:['#008779','#3578bd'],
    tip:'先正转，再用 −0.1° 微调。主动轴先消除侧隙，从动轮随后换向。',
    help:'两轴平行，20 齿小轮带动 40 齿大轮。接触点沿啮合线移动。齿侧游隙内可以暂时没有接触。'
  },
  ratchet: {
    title:'棘轮与滑动棘爪', output:'棘爪升程',model:'12 齿　分度 30°',speed:40,
    parts:['棘轮','棘爪'],colors:['#008779','#e8a631'],
    tip:'正转使棘爪沿齿背抬起并落入下一齿槽。反转可验证止逆面锁止。',
    help:'预紧棘爪沿直线回位。反转只允许返回上一处止逆面，正向驱动可解除锁止。棘爪落下时不模拟冲击。'
  },
  reducer: {
    title:'两级减速与顶升', output:'顶杆升程',model:'两级传动　减速比 6∶1',speed:230,
    parts:['一级小轮','一级大轮','二级小轮','二级大轮','凸轮','滚子顶杆'],
    colors:['#008779','#3976b7','#3976b7','#725eae','#c36a31','#eeb13e'],
    tip:'观察两级啮合和末端凸轮。开启顶杆限位后，一步到终点可验证整条传动链截停。',
    help:'第一级大轮与第二级小轮同轴。第二级大轮与凸轮同轴。分层仅拉开显示间距，多次点击接触特写可轮换接触对。'
  }
};
const reason={locked:'止逆锁定',joint_limit:'顶杆限位',budget:'预算用尽',not_converged:'未收敛'};
const kinds={cam:'滚子接触',flank:'啮合',ramp:'齿背接触',lock:'止逆面接触'};
const changes={engage:'接触',release:'脱离',drop:'落爪',lock:'止逆',limit:'限位'};
const pressed=(id,on)=>$(id).setAttribute('aria-pressed',String(on));
const measured=(el,value,text)=>{el.dataset.value=value; el.textContent=text;};
const badge=(label,color)=>{
  const node=document.createElement('span');
  node.className='badge';
  node.style.setProperty('--swatch',color);
  node.textContent=label;
  return node;
};
function read(envelope) {
  if (!envelope.ok) throw Error(envelope.error.message);
  return envelope.result;
}

let session, stage, spec, key, model, motion, geometry, parts, origin;
let direction=0, animation;

function pairName(pair) {
  return pair.map(id=>parts.get(id).name).join(' · ');
}

function buildPanel() {
  $('parts').replaceChildren();
  $('meshes').replaceChildren();
  for (const [,p] of parts) {
    const row=$('parts').insertRow();
    row.dataset.part=p.id;
    row.insertCell().append(badge(p.name,p.color));
    row.insertCell().textContent=p.kind==='roller'||p.kind==='pawl' ? '—' : '#'+p.body;
    const value=row.insertCell();
    value.id='p'+p.id;
    value.dataset.body=p.body;
  }
  const seen=new Set();
  $('legend').replaceChildren();
  for (const [,p] of parts) {
    if (seen.has(p.color)) continue;
    seen.add(p.color);
    const name=key==='reducer' && p.body===2 ? '中间轴齿轮' : p.name;
    $('legend').append(badge(name,p.color));
  }
  const dots=badge('接触点','#ed5022');
  dots.id='dots';
  $('legend').append(dots);
  $('mesh').hidden=geometry.meshes.length===0;
  for (const {pair,backlash,contact_ratio:ratio} of geometry.meshes) {
    const row=$('meshes').insertRow();
    row.insertCell().textContent=pair.map(id=>parts.get(id).teeth).join(' → ');
    measured(row.insertCell(),ratio,fmt(ratio,3));
    measured(row.insertCell(),backlash,fmt(backlash,4));
  }
  $('events').replaceChildren();
  $('history').open=false;
  $('pairs').replaceChildren();
}

function showContacts() {
  const {events,contacts}=motion;
  for (const {pair,at,kind} of events.slice(-8)) {
    const note=document.createElement('div');
    note.dataset.kind=kind;
    note.dataset.at=degrees(at);
    note.textContent=fmt(degrees(at),3)+'°　'+pairName(pair)+' '+changes[kind];
    $('events').prepend(note);
    if ($('events').childElementCount>8) $('events').lastChild.remove();
  }
  $('history').hidden=!$('events').childElementCount;
  measured($('contacts'),contacts.length,contacts.length+' 个');
  const expanded=new Set([...$('pairs').querySelectorAll('[open]')].map(el=>el.dataset.key));
  const vector=values=>values.map(n=>+n.toFixed(5)).join(', ');
  $('pairs').replaceChildren(...contacts.map(({pair,teeth,kind,point,normal,gap})=>{
    const row=document.createElement('details');
    row.dataset.pair=pair.join('-');
    row.dataset.key=pair.join('-')+'-'+(teeth?.join('-')??kind);
    row.dataset.kind=kind;
    row.dataset.gap=gap;
    row.open=expanded.has(row.dataset.key);
    const summary=document.createElement('summary');
    summary.textContent=pairName(pair);
    const label=document.createElement('span');
    label.textContent=teeth ? '齿 '+teeth.join(' / ') : kinds[kind];
    summary.prepend(label);
    const info=document.createElement('p');
    info.textContent='接触点 ('+vector(point)+') mm　法向 ('+vector(normal)+')　间隙 '+(+gap.toFixed(7))+' mm';
    row.append(summary,info);
    return row;
  }));
}

function controls() {
  const {stopped,applied,reached,requested,contacts}=motion;
  const active=contacts.length>0;
  const status=stopped ? reason[stopped]??stopped :
    !active ? (key==='gears' ? '侧隙内' : '已脱离') :
      key==='reducer'&&contacts.every(c=>c.kind!=='flank') ? '侧隙内' :
        direction!==0 ? direction>0?'正转中':'反转中' : '已接触';
  const mode=stopped ? 'stop' : !active ? 'idle' : 'contact';
  Object.assign($('state').dataset,{stop:stopped??'',running:direction!==0,reached,mode});
  if ($('state').textContent!==status) $('state').textContent=status;
  $('description').textContent=stopped==='locked' ? '棘爪抵住止逆面。继续反转不会穿过齿面，正转可解除锁止。' :
    stopped==='joint_limit' ? '顶杆已到行程上限，两级齿轮同时停止。反转可退回。' :
    key==='cam'&&!active ? '滚子与凸轮之间已出现间隙。顶杆保持脱离时的高度。' : spec.tip;
  const value=degrees(applied);
  measured($('applied'),value,fmt(value)+'°');
  measured($('requested'),degrees(requested),fmt(degrees(requested),1)+'°');
  const target=$('target'),min=Number(target.min),max=Number(target.max);
  const percent=angle=>(angle-min)/(max-min)*100+'%';
  target.value=value;
  target.setAttribute('aria-valuetext',fmt(value)+'°');
  target.parentElement.style.setProperty('--lo',percent(Math.min(0,value)));
  target.parentElement.style.setProperty('--hi',percent(Math.max(0,value)));
  $('zero').style.left=$('zeroText').style.left=percent(0);
  $('requestTick').hidden=reached;
  $('requestTick').style.left=percent(degrees(requested));
  for (const [id,sign] of [['play',1],['reverse',-1]]) {
    const playing=direction===sign;
    pressed(id,playing);
    $(id).querySelector('span').textContent=playing ? '暂停' : sign>0?'正转':'反转';
    $(id).disabled=!playing && (sign>0 ? value>=max-1e-7 : value<=min+1e-7);
  }
  $('back').disabled=value<=min+1e-7;
  $('step').disabled=$('probe').disabled=value>=max-1e-7;
}

function show(result) {
  motion=result;
  const poses=new Map(result.poses.map(p=>[p.body,p]));
  for (const [id,p] of parts) {
    const pose=poses.get(p.body);
    const rotation=pose.lift==null;
    const value=rotation?degrees(pose.angle-origin.get(p.body).angle):pose.lift;
    const unit=rotation?'°':' mm';
    measured($('p'+id),value,fmt(value,3)+unit);
    if (id===geometry.parts.at(-1).id) measured($('output'),value,fmt(value)+unit);
  }
  showContacts();
  controls();
  stage.show(motion);
}

function pause() {
  cancelAnimationFrame(animation);
  direction=0;
  if (motion) controls();
}

function failure(error) {
  pause();
  $('error').textContent=error.error?.message??error.message??String(error);
  $('error').hidden=false;
  $('state').textContent='运行异常';
  $('state').dataset.stop='error';
  for (const id of ['play','reverse','probe','step','back','target']) $(id).disabled=true;
}

function reset() {
  pause();
  try {
    session?.free();
    session=undefined;
    model=structuredClone(fixtures[key]);
    if (key==='cam') model.load.return_mode=$('preload').checked?'preloaded':'free';
    if (key==='reducer' && $('travel').checked) model.load.max_lift=6;
    session=new RotarySession(model);
    geometry=read(session.geometry());
    const initial=read(session.snapshot());
    origin=new Map(initial.poses.map(p=>[p.body,p]));
    parts=new Map(geometry.parts.map((p,i)=>[p.id,{...p,name:spec.parts[i],color:spec.colors[i]}]));
    buildPanel();
    $('error').hidden=true;
    $('target').disabled=false;
    stage.select(model,geometry,initial,parts);
    show(initial);
  } catch (err) {failure(err);}
}

function drive(angle) {
  const target=Math.min(Number($('target').max),Math.max(Number($('target').min),angle));
  try {
    show(read(session.drive(target*rad)));
    return motion.reached && target>Number($('target').min) && target<Number($('target').max);
  } catch (err) {failure(err); return false;}
}

function play(sign) {
  const toggle=direction===sign;
  pause();
  if (toggle) return;
  direction=sign;
  controls();
  let last=performance.now();
  function frame(now) {
    // The clock changes only the requested input angle. Every displayed
    // follower pose, tooth pair and contact point is returned by the session.
    const dt=Math.min(100,Math.max(1,now-last))/1000;
    last=now;
    if (!drive(degrees(motion.applied)+dt*spec.speed*Number($('speed').value)*sign)) return pause();
    animation=requestAnimationFrame(frame);
  }
  animation=requestAnimationFrame(frame);
}

function select() {
  pause();
  const hash=location.hash.slice(1);
  key=Object.hasOwn(fixtures,hash)?hash:'cam';
  spec=descriptions[key];
  $('title').textContent=spec.title;
  $('model').textContent=spec.model;
  $('outputTitle').textContent=spec.output;
  $('explanation').textContent=spec.help;
  $('return').hidden=key!=='cam';
  $('limit').hidden=key!=='reducer';
  $('target').max=key==='reducer'?4320:1440;
  $('maxText').textContent=$('target').max+'°';
  for (const id of Object.keys(fixtures)) pressed(id,key===id);
  reset();
}

try {
  initSync({module:Uint8Array.from(atob($('wasm').textContent),c=>c.charCodeAt(0))});
  $('version').textContent='Ansatz WASM '+version()+'  /  RotarySession';
  stage=createStage();
  for (const id of Object.keys(fixtures)) $(id).onclick=()=>{location.hash=id;};
  window.addEventListener('hashchange',select);
  $('target').oninput=e=>{
    const angle=e.target.valueAsNumber;
    pause();
    drive(angle);
  };
  $('play').onclick=()=>play(1);
  $('reverse').onclick=()=>play(-1);
  $('back').onclick=()=>{pause(); drive(degrees(motion.applied)-.1);};
  $('step').onclick=()=>{pause(); drive(degrees(motion.applied)+.1);};
  $('probe').onclick=()=>{pause(); drive(Number($('target').max));};
  $('reset').onclick=$('preload').onchange=$('travel').onchange=reset;
  document.addEventListener('visibilitychange',()=>{if(document.hidden) pause();});
  select();
} catch (err) {
  failure(err);
  for(const b of document.querySelectorAll('button')) b.disabled=true;
}
