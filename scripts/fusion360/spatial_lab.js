import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import { initSync, MotionSession, version } from 'ansatz';

const $ = id => document.getElementById(id);
const {examples, gallery, coordinates} = JSON.parse($('scenes').textContent);
if (!gallery) document.querySelectorAll('nav a').forEach(el=>el.remove());
if (coordinates) {
  const next=document.createElement('a');
  next.href='stage-6.html';
  next.textContent='第六阶段 · 真实装配多轴驱动 →';
  document.querySelector('footer').prepend(next,document.createElement('br'));
}
const rad = Math.PI / 180, tau = Math.PI * 2;
const fmt = n => +n.toFixed(spec.key==='narrow-rssr'?3:2)+'°';
const row = (label, value) => '<div class="row"><span>'+label+'</span><strong>'+value+'</strong></div>';
const pressed = id => $(id).getAttribute('aria-pressed')==='true';
const press = (id, value) => $(id).setAttribute('aria-pressed',String(value));
const title = {
  cardan: ['十字轴万向节','球面 4R','两根轴成 30° 夹角。匀速转动输入叉，观察输出轴的相位变化。金色端盖标记叉耳的正端。'],
  rocker: ['球面摇杆','球面 4R','四条转轴交于同一球心。切换分支观察球面连杆的朝向，再试着越过中间的不可达区间。'],
  rssr: ['异面轴四杆','空间 RSSR','两根异面轴通过两个球副与一根定长连杆闭合。球副允许连杆绕自身轴线自由转动。'],
  dual: ['双环联动','双 RSSR','同一曲轴驱动两个独立闭环。分支符号依次对应右环与左环，每根球头连杆都保留轴向自转。'],
  'narrow-rssr':['窄区间复测','空间 RSSR','连杆只差 5 纳米就能通过最远点。0° 和 5° 都能闭合，连续驱动却无法经过 2.137°。']
};
const stops = {
  singular:'路径经过奇异位置，已保留上次有效姿态',
  joint_limit:'关节触及行程限制',
  not_converged:'本次未收敛，已保留有效姿态',
  branch_change:'检测到跳支，已回退',
  step_too_large:'步长过大，已回退',
  budget:'已达计算预算'
};
const viewport=$('viewport');
const renderer = new T.WebGLRenderer({antialias:true,alpha:true});
renderer.setPixelRatio(Math.min(2,devicePixelRatio));
renderer.shadowMap.enabled=true;
renderer.shadowMap.type=T.PCFSoftShadowMap;
viewport.append(renderer.domElement);
renderer.domElement.setAttribute('aria-label','空间装配体，可拖动旋转和缩放');
const camera = new T.OrthographicCamera(), world=new T.Scene();
const orbit=new OrbitControls(camera,renderer.domElement);
orbit.minZoom=.35;
orbit.maxZoom=9;
const render=()=>renderer.render(world,camera);
orbit.addEventListener('change',render);
const keyLight = new T.DirectionalLight(0xfff8ea,1.8);
keyLight.position.set(-12,56,21);
keyLight.castShadow=true;
keyLight.shadow.mapSize.set(1536,1536);
keyLight.shadow.bias=-.00035;
keyLight.shadow.normalBias=.055;
const rim = new T.DirectionalLight(0xeef5ff,1.6);
rim.position.set(20,22,-40);
world.add(keyLight,rim,new T.HemisphereLight(0xfafcff,0xb4c2d0,1.65));
// Studio reflections without a network request or external HDR texture.
function studio() {
  const w=128,h=64, rgb=new Uint8Array(w*h*4);
  for (let y=0;y<h;y++) for (let x=0;x<w;x++) {
    const a=x/w,b=y/h;
    const k= b<.3 ? 105 : b<.52 ? 48 : b>.8 ? 220 :
      Math.abs(a-.25)<.12 || Math.abs(a-.75)<.14 ? 252 : 130;
    rgb.set([k*.97,k*.99,k,255],4*(y*w+x));
  }
  const env=new T.DataTexture(rgb,w,h,T.RGBAFormat);
  env.mapping=T.EquirectangularReflectionMapping;
  env.needsUpdate=true;
  return env;
}
world.environment=studio();

const vec=(...xyz)=>new T.Vector3(...xyz);
const X=vec(1,0,0),Y=vec(0,1,0),Z=vec(0,0,1),O=vec();
const at=(origin,axis,length)=>origin.clone().addScaledVector(axis,length);
const neg=v=>v.clone().negate();
const unit=(a,b)=>b.clone().sub(a).normalize();
const cross=(a,b)=>vec().crossVectors(a,b).normalize();
const mat=(color,metalness=.34,roughness=.33)=>new T.MeshStandardMaterial({color,metalness,roughness,envMapIntensity:.72});
const orange=mat(0xe4771e),teal=mat(0x008d7e),dark=mat(0x273e50,.53),paint=mat(0x506d86,.29);
const steel=mat(0x96a8ba,.7,.28),bright=mat(0xd6e0ea,.77,.24),alloy=mat(0xb8c6d2,.4);
const brass=mat(0xf3b847,.59),washer=mat(0x283b50,.63);
const edge=new T.LineBasicMaterial({color:0x213950,transparent:true,opacity:.21});
const ghostMat=new T.MeshBasicMaterial({color:0x7355e6,transparent:true,opacity:.18,depthWrite:false});
const ghostEdge=new T.LineBasicMaterial({color:0x7255db,transparent:true,opacity:.49,depthWrite:false});
const swatch=[0xe5892c,0x637d9a,0x405c79,0x008978,0x647e99,0x405c79,0x008978];
const dash = swatch.map(color=>new T.LineDashedMaterial({color,dashSize:.36,gapSize:.16,
  transparent:true,opacity:.87,depthTest:false,depthWrite:false}));
const guideMat=new T.LineBasicMaterial({color:0x7393ab,transparent:true,opacity:.4});
const shadow=new T.ShadowMaterial({color:0x1e4052,opacity:.09,depthWrite:false});
const styles={cardan:[-.84,.83,1.72],rocker:[.22,.81,1.46],rssr:[.77,.63,1.81],dual:[.2,.71,1.62]};
styles['narrow-rssr']=[.6,.83,1.81];
const bodies=new Map(), alternate=new Map(), guides=[];
const rig=new T.Group(),ghost=new T.Group(),axes=new T.Group(),paths=new T.Group();
world.add(rig,ghost,axes,paths);
let spec,pivots,view,extent,markers;

function mesh(parent,geometry,material,p,outline=false) {
  const m=new T.Mesh(geometry,material);
  m.position.copy(p);
  m.castShadow=true;
  m.receiveShadow=true;
  if (outline) m.add(new T.LineSegments(new T.EdgesGeometry(geometry,35),edge));
  parent.add(m);
  return m;
}
function box(body,center,x,y,z,dims,material,bevel=.12) {
  const m=mesh(body,new RoundedBoxGeometry(...dims,2,bevel),material,center,true);
  m.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(x,y,z));
  return m;
}
function pin(body,p,n,r,length,material=steel,sides=44) {
  const m=mesh(body,new T.CylinderGeometry(r,r,length,sides),material,p,true);
  m.quaternion.setFromUnitVectors(Y,n);
  return m;
}
function ball(body,p,r,material=bright) {
  return mesh(body,new T.SphereGeometry(r,32,20),material,p);
}
function bolt(body,p,n,r=.35) {
  pin(body,p,n,r*1.25,.09,washer);
  pin(body,at(p,n,.12),n,r,.21,bright,6);
  pin(body,at(p,n,.23),n,r*.46,.025,dark,6);
}
function basis(n) {
  const u=cross(Math.abs(n.y)>.9 ? X : Y,n);
  return [u,cross(n,u)];
}
function ring(body,p,n,r,material=bright) {
  const m=mesh(body,new T.TorusGeometry(r,.075,10,56),material,p);
  m.quaternion.setFromUnitVectors(Z,n);
}
function flange(body,p,n,material) {
  pin(body,p,n,2.87,.82,material);
  pin(body,at(p,n,.49),n,2.64,.2,steel);
  pin(body,at(p,n,.68),n,1.45,.35,bright);
  pin(body,at(p,n,.86),n,.95,.045,washer);
  const [u,v]=basis(n);
  for (let i=0;i<6;i++) {
    const q=at(at(p,u,2.09*Math.sin(tau*i/6)),v,2.09*Math.cos(tau*i/6));
    bolt(body,at(q,n,.6),n,.28);
  }
}
// Supports are anchored in the fixed frame. Their shaft centers and bore
// axes are shared with the revolute joints of the input model.
function bearing(p,n,ground,w=1) {
  const fixed=bodies.get(1), [x,y]=basis(n);
  const foot=vec(p.x,ground+.42,p.z);
  const z=cross(x,Y);
  box(fixed,foot,x,Y,z,[7*w,.8,5*w],alloy,.2);
  for (const a of [-1,1]) for (const b of [-1,1]) {
    bolt(fixed,at(at(at(foot,Y,.41),x,2.69*w*a),z,1.7*w*b),Y,.27*w);
  }
  const height=p.y-ground-.8;
  box(fixed,at(p,Y,-height/2),x,Y,z,[3.85*w,height,2.82*w],alloy,.22);
  box(fixed,at(at(p,Y,-height*.53),z,1.32*w),x,Y,z,[2.2*w,height*.6,.24],steel,.1);
  pin(fixed,p,n,2.46*w,3.22*w,alloy);
  for (const side of [-1,1]) {
    const m=n.clone().multiplyScalar(side);
    pin(fixed,at(p,m,1.61*w),m,2.08*w,.3,paint);
    pin(fixed,at(p,m,1.8*w),m,1.69*w,.24,bright);
    pin(fixed,at(p,m,1.94*w),m,1.39*w,.15,washer);
    for (const a of [-1,1]) for (const b of [-1,1]) {
      const q=at(at(p,x,1.25*w*a),y,1.25*w*b);
      bolt(fixed,at(q,m,1.78*w),m,.17*w);
    }
  }
}
function base(center,size,ground) {
  const fixed=bodies.get(1);
  const p=vec(center.x,ground-.45,center.z);
  const [sx,sz]=size;
  box(fixed,p,X,Y,Z,[sx,.87,sz],paint,.26);
  box(fixed,at(p,Y,-.51),X,Y,Z,[sx-.55,.24,sz-.55],dark,.09);
  for (const x of [-1,1]) for (const z of [-1,1]) {
    const q=at(at(p,X,x*(sx*.5-1.1)),Z,z*(sz*.5-1.1));
    pin(fixed,at(q,Y,.445),Y,.42,.035,washer);
    pin(fixed,at(q,Y,.47),Y,.26,.04,steel,6);
  }
}
function yoke(body,dir,pivot,material) {
  const back=at(O,dir,6.28);
  pin(body,at(O,dir,10.8),dir,1.23,9.18,steel);
  pin(body,at(O,dir,7.78),dir,1.51,1.3,material);
  pin(body,at(O,dir,8.35),dir,1.55,.25,bright);
  flange(body,at(O,dir,15.38),dir,material);
  box(body,back,dir,pivot,cross(dir,pivot),[2,9.14,3.96],material,.84);
  for (const sign of [-1,1]) {
    const pole=pivot.clone().multiplyScalar(sign);
    const cap=at(O,pole,3.77);
    box(body,at(cap,dir,2.9),dir,pole,cross(dir,pole),[6.1,1.67,3.83],material,.35);
    pin(body,cap,pole,1.97,1.71,material);
    pin(body,at(cap,pole,.9),pole,1.48,.25,washer);
    pin(body,at(cap,pole,1.13),pole,1.21,.36,sign>0 ? brass : steel);
    ring(body,at(cap,pole,1.29),pole,1.02);
    bolt(body,at(cap,pole,1.33),pole,.57);
    pin(body,at(cap,pole,-.94),pole,1.46,.26,steel);
    if (sign>0) {
      box(body,at(cap,dir,3.25),dir,pole,cross(dir,pole),[.42,1.78,3.95],brass,.13);
    }
  }
}
function universal() {
  const a=neg(pivots[1].axis), b=pivots[4].axis,e=pivots[2].axis,f=pivots[3].axis;
  yoke(bodies.get(2),a,e,orange);
  yoke(bodies.get(4),b,f,teal);
  const spider=bodies.get(3);
  ball(spider,O,1.98,paint);
  for (const pole of [e,f]) {
    pin(spider,O,pole,1.13,8.4,paint);
    for(const sign of [-1,1]) pin(spider,at(O,pole,2.4*sign),pole,1.32,.54,bright);
  }
  for (const n of [a,b]) {
    const p=at(O,n,11.8);
    bearing(p,n,-6.6);
    base(p,[7.6,9.8],-6.6);
  }
  markers=[{id:4,local:at(O,f,5.28)}];
}
// Spherical links are machined circular sectors on concentric shells.
// Their end pins lie on the radial joint lines, regardless of pose.
function arc(body,u,v,r,material) {
  const n=cross(u,v),t=cross(n,u),end=u.angleTo(v);
  const shape=new T.Shape();
  shape.absarc(0,0,r+1.13,0,end,false);
  shape.absarc(0,0,r-1.13,end,0,true);
  shape.closePath();
  const geometry=new T.ExtrudeGeometry(shape,{depth:1.16,bevelSegments:3,steps:1,
    bevelSize:.12,bevelThickness:.12,curveSegments:52});
  const m=mesh(body,geometry,material,at(O,n,-.58),true);
  m.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(u,t,n));
  for (const dir of [u,v]) pin(body,at(O,dir,r),dir,1.43,2.22,material);
}
function rocker() {
  const a=pivots[1].axis,b=pivots[4].axis,e=pivots[2].axis,f=pivots[3].axis;
  arc(bodies.get(2),a,e,9.2,orange);
  arc(bodies.get(3),e,f,12.36,paint);
  arc(bodies.get(4),b,f,9.2,teal);
  for (const [id,n] of [[2,a],[4,b]]) {
    const body=bodies.get(id);
    pin(body,at(O,n,13.9),n,.97,10.7,steel);
    pin(body,at(O,n,11.74),n,1.34,1.43,id===2?orange:teal);
    pin(body,at(O,n,12.6),n,1.35,.2,bright);
    flange(body,at(O,n,19.3),n,id===2?orange:teal);
    const p=at(O,n,15.7);
    bearing(p,n,-9.4);
    base(p,[10.8,10.8],-9.4);
  }
  for (const d of [e,f]) {
    const link=bodies.get(3);
    pin(link,at(O,d,10.9),d,.88,6.1,bright);
    pin(link,at(O,d,10.78),d,1.15,.74,brass);
    ring(link,at(O,d,13.47),d,1.1);
    bolt(link,at(O,d,13.93),d,.66);
  }
  markers=[{id:4,local:at(O,f,14.05)}];
}
function crank(body,p,tip,n,mat,sign=1) {
  const offset=at(O,n,-1.6*sign), a=p.clone().add(offset), b=tip.clone().add(offset);
  const x=unit(a,b), y=cross(n,x), length=p.distanceTo(tip);
  box(body,a.clone().lerp(b,.5),x,y,n,[length,2.27,1.36],mat,.4);
  pin(body,a,n,1.61,1.65,mat);
  pin(body,b,n,1.24,1.47,mat);
  pin(body,at(a,n,.93*sign),n,1.24,.33,bright);
  bolt(body,at(a,n,1.09*sign),n,.73);
  pin(body,b.clone().lerp(tip,.5),n,.76,1.95,bright);
  pin(body,at(b,n,-.82*sign),n,1.06,.27,steel);
  bolt(body,at(b,n,-.96*sign),n,.48);
  // The polished ball is rigid with the crank. The rod socket is a
  // separate part with the same center and can rotate independently.
  ball(body,tip,1.34,bright);
}
function rod(body,a,b) {
  const n=unit(a,b),mid=a.clone().lerp(b,.5);
  pin(body,mid,n,.57,a.distanceTo(b)-2,paint);
  for (const [p,d] of [[a,n],[b,neg(n)]]) {
    pin(body,at(p,d,1.73),d,.93,1.32,paint);
    pin(body,at(p,d,3.06),d,.71,1.85,bright);
    pin(body,at(p,d,2.48),d,.95,.48,steel,6);
    pin(body,at(p,d,4.48),d,.76,.82,paint);
    ring(body,at(p,d,4.97),d,.66,bright);
    // Socket opening faces away from the rod. The surface on the outside
    // remains visible from any pose angle.
    const cap=mesh(body,new T.SphereGeometry(1.51,44,12,0,tau,0,.47*Math.PI),paint,p);
    cap.quaternion.setFromUnitVectors(Y,d);
    ring(body,at(p,d,.17),d,1.49,steel);
  }
}
function ballLinkages() {
  const dual=spec.key==='dual';
  const input=bodies.get(2),fixed=pivots[1];
  const support=at(fixed.point,Z,dual?0:-7.4);
  pin(input,at(fixed.point,Z,dual?0:-4.8),Z,.93,dual?10.4:9.6,steel);
  if (!dual) flange(input,at(fixed.point,Z,-10.4),neg(Z),orange);
  bearing(support,Z,-12,.88);
  base(support,[10,10],-12);
  markers=[];
  for (const start of dual?[2,5]:[2]) {
    const tip=pivots[start].point, b=pivots[start+1].point;
    const {axis:n,point:p}=pivots[start+2];
    const center=vec(fixed.point.x,fixed.point.y,tip.z);
    const sign=start===2?1:-1;
    // On the dual rig, both crank cheeks sit outside the central bearing.
    crank(input,center,tip,Z,orange,dual?-sign:1);
    if (dual) {
      pin(input,at(center,Z,sign*2.5),Z,1.1,.24,steel);
      bolt(input,at(center,Z,sign*2.63),Z.clone().multiplyScalar(sign),.63);
    }
    const rodId=pivots[start].b, outputId=pivots[start+2].b;
    rod(bodies.get(rodId),tip,b);
    const output=bodies.get(outputId);
    crank(output,p,b,n,teal,-sign);
    pin(output,at(p,n,sign*5.1),n,.94,7.25,steel);
    pin(output,at(p,n,sign*3.36),n,1.22,.5,teal);
    const post=at(p,n,sign*6.32);
    bearing(post,n,-12,.88);
    base(post,[10.3,10.3],-12);
    pin(output,at(p,n,sign*8.55),n,1.35,.62,teal);
    bolt(output,at(p,n,sign*8.88),n.clone().multiplyScalar(sign),.68);
    markers.push({id:outputId,local:b});
  }
}

// Display objects are rigidly bound to model entities. Only MotionSession
// reports change their world transforms, including the optional overlay.
function line(parent,points,material) {
  const l=new T.Line(new T.BufferGeometry().setFromPoints(points),material);
  l.computeLineDistances();
  parent.add(l);
  return l;
}
function pose(group,entity) {
  const {translation:t,rotation:r}=entity.geometry.pose;
  group.position.set(t.x,t.y,t.z);
  const v=vec(...r.vector), length=v.length();
  if (length===0) group.quaternion.identity();
  else group.quaternion.setFromAxisAngle(v.normalize(),length);
}
function place(groups,report) {
  for (const e of report.entities) {
    const g=groups.get(e.id);
    if (g) pose(g,e);
  }
}
function resetRig() {
  for (const parent of [rig,ghost,paths,axes]) {
    // The overlay shares its geometry with the main assembly.
    if (parent!==ghost) parent.traverse(m=>m.geometry?.dispose());
    parent.clear();
  }
  alternate.clear(); bodies.clear(); guides.length=0;
  ghost.visible=false;
  for (const e of spec.input.model.entities) {
    const g=new T.Group();
    bodies.set(e.id,g);
    rig.add(g);
  }
  pivots=Object.fromEntries(spec.pivots.map(p=>[p.id,{...p,axis:p.axis&&vec(...p.axis),point:vec(...p.point)}]));
  if (spec.key==='cardan') universal();
  else if (spec.key==='rocker') rocker();
  else ballLinkages();
  for (const [id,g] of bodies) if (id>2) {
    const copy=g.clone();
    copy.traverse(m=>{
      if (!m.geometry) return;
      m.material=m.isMesh?ghostMat:ghostEdge;
      m.castShadow=false;
      m.receiveShadow=false;
    });
    alternate.set(id,copy);
    ghost.add(copy);
  }
  const bounds=new T.Box3().setFromObject(rig,true);
  const floor=mesh(rig,new T.PlaneGeometry(150,150),shadow,vec(0,bounds.min.y-.035,0));
  floor.castShadow=false;
  floor.rotation.x=-Math.PI/2;
  const spherical=spec.key==='cardan'||spec.key==='rocker';
  for (const {id,axis:n,point:p,a} of Object.values(pivots)) {
    if (n) {
      const length=spherical ? 22 : 11;
      const l=line(axes,[at(p,n,-length),at(p,n,length)],dash[id-1]);
      l.renderOrder=8;
      guides.push({id:a,line:l});
    } else {
      const dot=ball(axes,p,.26,brass);
      guides.push({id:a,line:dot,local:p});
    }
  }
  // Reference sphere through the centers of the outer rocker pins.
  if (spec.key==='rocker') {
    for (const [u,v] of [[X,Y],[Y,Z],[X,Z]]) {
      line(axes,Array.from({length:85},(_,i)=>at(at(O,u,12.36*Math.sin(tau*i/84)),v,12.36*Math.cos(tau*i/84))),guideMat);
    }
  }
  axes.visible=pressed('axes');
  paths.visible=pressed('trail');
  for (const marker of markers) {
    // Keep a bounded history of accepted output points, including every
    // accepted substep when scrubbing rapidly across a large angle.
    marker.points=[];
    marker.trace=line(paths,[O,O],trailMat);
    marker.dot=ball(paths,O,spherical?.21:.25,brass);
    marker.dot.castShadow=false;
  }
  view=vec(...styles[spec.key]).normalize();
  extent=spec.key==='dual'?37:24;
  Object.assign(keyLight.shadow.camera,{left:-extent,right:extent,top:extent,bottom:-extent,near:5,far:140});
  keyLight.shadow.camera.updateProjectionMatrix();
  resetView();
}
const trailMat=new T.LineBasicMaterial({color:0xca6323,transparent:true,opacity:.89,depthTest:false});
function redrawGuides() {
  for (const {id,line:l,local} of guides) {
    const g=bodies.get(id);
    if (l.isMesh) l.position.copy(local).applyQuaternion(g.quaternion).add(g.position);
    else { l.position.copy(g.position); l.quaternion.copy(g.quaternion); }
  }
}
function trace(frames,clear) {
  for (const m of markers) {
    if (clear) m.points.length=0;
    const helper=new T.Object3D();
    for (const {report} of frames) {
      pose(helper,report.entities.find(e=>e.id===m.id));
      const p=m.local.clone().applyQuaternion(helper.quaternion).add(helper.position);
      if (!m.points.length||m.points.at(-1).distanceTo(p)>.002) m.points.push(p);
    }
    if (m.points.length>384) m.points.splice(0,m.points.length-384);
    if (m.points.length) m.dot.position.copy(m.points.at(-1));
    m.trace.visible=m.points.length>1;
    if (m.trace.visible) {
      m.trace.geometry.dispose();
      m.trace.geometry=new T.BufferGeometry().setFromPoints(m.points);
      m.trace.renderOrder=7;
    }
  }
}
const windowSize={
  cardan:[39,30,0,.3,0], rocker:[40,39,-2,-1,4],
  rssr:[42,35,0,-4,0], dual:[74,40,0,-3,0]
};
windowSize['narrow-rssr']=[45,33,0,-5,0];
function resize() {
  if (!spec) return;
  const [width,height]=windowSize[spec.key];
  const w=viewport.clientWidth,h=viewport.clientHeight;
  if (!w||!h) return;
  const a=w/h, f=Math.max(height,width/a)/2;
  Object.assign(camera,{left:-f*a,right:f*a,top:f,bottom:-f});
  camera.updateProjectionMatrix();
  renderer.setSize(w,h,false);
  render();
}
function resetView() {
  const [,,x,y,z]=windowSize[spec.key];
  const pivot=vec(x,y,z);
  camera.position.copy(pivot).addScaledVector(view,extent*3);
  orbit.target.copy(pivot);
  camera.up.copy(Y);
  camera.zoom=1; camera.near=.01; camera.far=300;
  camera.lookAt(pivot);
  orbit.update();
  resize();
}

// Sessions hold branch history. An explicit branch choice starts a new
// session at zero before retracing to the same applied input.
let active,other,current,signs,options,playing=false,sign=1,last=0;
const signsOf = r=>r.branches.map(b=>b.side);
const code = signs=>signs.map(v=>v>0?'+':'−').join(' ');
const same = (a,b)=>a.length===b.length&&a.every((v,i)=>v===b[i]);
const read = env=>{
  if (!env?.ok) throw new Error(env?.error?.message||'无法读取求解器报告');
  return env.result;
};
function accepted(r) {
  if (!r.reached) throw new Error(stops[r.stopped]||'无法到达所选分支');
  return r;
}
function fresh(choice,target=0) {
  const session=new MotionSession(spec.input);
  try {
    let r=accepted(read(choice ? session.selectBranches(spec.drive,choice) : session.drive(spec.drive,0)));
    if (target!==0) r=accepted(read(session.drive(spec.drive,target)));
    if (choice&&!same(signsOf(r),choice)) throw new Error('返回的装配分支与所选分支不同');
    return {session,result:r};
  } catch(e) {
    session.free();
    throw e;
  }
}
const angle=(r,id)=>fmt(r.phases.find(j=>j.constraint_id===id).value/rad);
function refreshOverlay() {
  other?.session.free(); other=null;
  ghost.visible=false;
  if (!pressed('compare')) return;
  other=fresh(signs.map(s=>-s),current.applied);
  ghost.visible=true;
}
function display(ms) {
  const r=current,report=r.report;
  const positions=signsOf(r);
  place(bodies,report);
  redrawGuides();
  if (other) place(alternate,other.result.report);
  const ok=r.reached;
  $('state').textContent=ok?'分支 '+code(positions)+'　·　目标已到达':stops[r.stopped]||'运动受阻';
  $('state').className='status'+(ok?'':' stop');
  $('drive').value=r.requested/rad;
  $('value').textContent=fmt(r.requested/rad);
  const dual=positions.length===2;
  const outputs=dual?[4,7]:[4];
  const names=dual?['右侧输出','左侧输出']:['输出轴'];
  let readings=row('实际输入',angle(r,1));
  outputs.forEach((id,i)=>{readings+=row(names[i]+' · R'+id,angle(r,id));});
  if (other) {
    readings+=row('紫色对照 · '+code(signsOf(other.result)),outputs.map(id=>angle(other.result,id)).join(' / '));
  }
  $('angles').innerHTML=readings;
  $('meters').innerHTML=r.branches.map((b,i)=>{
    const margin=Math.max(0,Math.min(1,b.margin));
    const label=dual?(i===0?'右环':'左环'):'闭环';
    return '<div class="branch-title"><span>'+label+'　·　'+code([b.side])+' 分支</span><span>'+
      margin.toFixed(4)+'</span></div><div class="meter"><div style="width:'+(margin*100)+
      '%;background:'+(margin<.16?'#e07f1e':'#008b79')+'"></div></div>';
  }).join('');
  $('duration').textContent=ms.toFixed(2)+' ms';
  $('diagnostics').innerHTML=row('剩余自由度',report.dof_remaining)+row('最大残差',report.max_residual.toExponential(2))+
    row('接受子步 / 重试',r.steps+' / '+r.retries)+row('最大子步转角',fmt(r.max_rotation/rad));
  document.querySelectorAll('#branches button').forEach((el,i)=>el.setAttribute('aria-pressed',String(same(options[i],positions))));
  render();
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
    $('state').textContent=e?.error?.message || e.message || String(e);
    $('state').className='status error';
  }
}
function drive(degrees) {
  const t=performance.now();
  const path=read(active.driveTrace(spec.drive,degrees*rad));
  current=path.result;
  if (!current.reached) pause();
  if (!same(signs,signsOf(current))) throw new Error('检测到意外换支');
  if (other) {
    other.result=read(other.session.drive(spec.drive,current.applied));
    if (!other.result.reached) {
      press('compare',false);
      refreshOverlay();
      pause();
      trace(path.frames,false);
      display(performance.now()-t);
      throw new Error('对照分支未到达同一输入，已关闭叠加');
    }
  }
  const elapsed=performance.now()-t;
  trace(path.frames,false);
  display(elapsed);
}
function switchBranch(choice,target) {
  pause();
  const t=performance.now();
  const next=fresh(choice,target);
  active?.free();
  active=next.session;
  current=next.result;
  signs=signsOf(current);
  if (!signs.length || signs.some(v=>!v)) throw new Error('未识别初始装配分支');
  refreshOverlay();
  const elapsed=performance.now()-t;
  trace([current],true);
  display(elapsed);
}
function direction(next) {
  sign=next;
  $('reverse').dataset.sign=String(next);
  $('reverse').querySelector('span').textContent=next>0?'正向':'反向';
}
function select() {
  const key=location.hash.slice(1);
  spec=examples.find(s=>s.key===key)||examples[0];
  const [name,type,caption]=title[spec.key];
  $('title').textContent=name;
  $('code').textContent=type+'　/　'+spec.input.model.entities.length+' 个刚体';
  $('description').textContent=caption;
  $('metric').textContent=(spec.key==='cardan'||spec.key==='rocker'?'球面传动角正弦的绝对值':'两球心投影半径夹角正弦的绝对值')+'，趋近 0 时两支接近合并。';
  $('hint').textContent=spec.key==='dual'?'按右环、左环选择。切换时保持输入角度，重新求解相应分支。':
    spec.key==='cardan'?'两支输出相差 180°。叉耳对称，可观察金色标记。':'切换时保持输入角度，重新求解另一条分支。';
  for (const button of $('pick').children) button.setAttribute('aria-pressed',String(button.dataset.key===spec.key));
  Object.assign($('drive'),{min:spec.min,max:spec.max,step:spec.key==='narrow-rssr'?.001:.1});
  $('ticks').innerHTML=[spec.min,0,spec.max].map(d=>'<span>'+fmt(d)+'</span>').join('');
  const [lo,hi]=spec.safe;
  $('lower').textContent=fmt(lo);
  $('upper').textContent=fmt(hi);
  $('challenge').hidden=!spec.gap;
  $('limit').hidden=$('gap').hidden=!spec.gap;
  if (spec.gap) {
    const [start,end]=spec.gap;
    const percent=100/(spec.max-spec.min);
    const left=(start-spec.min)*percent, width=(end-start)*percent;
    Object.assign($('gap').style,{left:'calc('+left+'% + '+(8-.16*left)+'px)', width:'calc('+width+'% - '+(.16*width)+'px)'});
    $('limit').textContent='独立几何检查 · '+fmt(start)+' 至 '+fmt(end)+' 无法通过';
  }
  $('challenge').textContent='尝试 '+fmt(spec.max);
  $('lower').onclick=()=>jump(lo);
  $('upper').onclick=()=>jump(hi);
  $('challenge').onclick=()=>jump(spec.max);
  direction(1);
  press('compare',false);
  $('branches').replaceChildren();
  resetRig();
  switchBranch(null,0);
  options=signs.reduce((v)=>v.flatMap(s=>[[...s,1],[...s,-1]]),[[]]);
  for (const value of options) {
    const b=document.createElement('button');
    b.textContent=code(value);
    b.setAttribute('aria-label','分支 '+b.textContent);
    b.setAttribute('aria-pressed',String(same(signs,value)));
    b.onclick=()=>action(()=>switchBranch(value,current.applied));
    $('branches').append(b);
  }
}
function jump(value) {
  pause();
  action(()=>drive(value));
}
function animate(now) {
  if (playing && now-last>=30) action(()=>{
    const [lo,hi]=spec.safe;
    const from=current.applied/rad;
    // Only the input coordinate is time-dependent. All other motion comes
    // from the current, branch-locked WASM solution.
    if (from>=hi) direction(-1);
    else if (from<=lo) direction(1);
    const step=(hi-lo)*Math.min(80,now-last)/(hi===spec.max?10200:6100);
    const next=from+sign*step;
    const bounded=from>hi||from<lo ? next : Math.min(hi,Math.max(lo,next));
    last=now;
    drive(bounded);
  });
  requestAnimationFrame(animate);
}
for (const item of examples) {
  const b=document.createElement('button');
  b.dataset.key=item.key;
  b.textContent=title[item.key][0];
  b.onclick=()=>{if(location.hash!=='#'+item.key) location.hash=item.key;};
  $('pick').append(b);
}
$('drive').oninput=()=>jump(+$('drive').value);
$('zero').onclick=()=>action(()=>switchBranch(signs,0));
$('home').onclick=resetView;
$('play').onclick=()=>{
  if (playing) {pause();return;}
  playing=true;
  last=performance.now();
  press('play',true);
  $('play').setAttribute('aria-label','暂停');
};
$('reverse').onclick=()=>direction(-sign);
$('compare').onclick=()=>action(()=>{
  pause();
  press('compare',!pressed('compare'));
  const t=performance.now();
  refreshOverlay();
  display(performance.now()-t);
});
for (const [id,group] of [['axes',axes],['trail',paths]]) $(id).onclick=()=>{
  press(id,!pressed(id));
  group.visible=pressed(id);
  render();
};
action(()=>{
  initSync({module:Uint8Array.from(atob($('wasm').textContent),c=>c.charCodeAt(0))});
  $('version').textContent='WASM '+version();
  select();
  addEventListener('hashchange',()=>action(select));
  document.addEventListener('visibilitychange',()=>{if(document.hidden) pause();});
  new ResizeObserver(resize).observe(viewport);
  requestAnimationFrame(animate);
});
