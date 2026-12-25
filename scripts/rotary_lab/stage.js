import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';

const $ = id => document.getElementById(id);
const TAU = Math.PI * 2;
const steel = '#9cb2c2', graphite = '#253e50', black = '#172b38', silver = '#d1dde4';

function group(parent, x=0, y=0, z=0) {
  const g = new T.Group();
  g.position.set(x,y,z);
  parent.add(g);
  return g;
}

function solid(parent, geometry, color, x, y, z, metalness=.46, roughness=.38) {
  const m = new T.Mesh(geometry, new T.MeshStandardMaterial({color, metalness, roughness}));
  m.position.set(x,y,z);
  m.castShadow = m.receiveShadow = true;
  parent.add(m);
  return m;
}

function slab(parent, color, x, y, z, w, h, depth, round=.2) {
  return solid(parent, new RoundedBoxGeometry(w,h,depth,2,round), color,x,y,z);
}

function cylinder(parent,color,x,y,z,r,length,segments=56) {
  const m = solid(parent, new T.CylinderGeometry(r,r,length,segments), color,x,y,z,.63,.3);
  m.rotation.x = Math.PI/2;
  return m;
}

function ring(parent,color,x,y,z,r,thickness) {
  return solid(parent, new T.TorusGeometry(r,thickness,7,64), color,x,y,z);
}

function socket(parent,x,y,z,r) {
  cylinder(parent,black,x,y,z,r,.16,24);
  cylinder(parent,steel,x,y,z+.1,r*.83,.18,24);
  cylinder(parent,black,x,y,z+.2,r*.45,.03,6);
}

function contour(parent, outline, z, opacity) {
  const points = outline.map(([x,y]) => new T.Vector3(x,y,z));
  const line = new T.LineLoop(new T.BufferGeometry().setFromPoints(points),
    new T.LineBasicMaterial({color:0x173246,transparent:true,opacity}));
  parent.add(line);
  return line;
}

function hub(parent,z,r,showKey) {
  cylinder(parent,graphite,0,0,z,r,.58);
  cylinder(parent,steel,0,0,z+.39,r*.92,.52);
  ring(parent,black,0,0,z+.64,r*.73,.075);
  cylinder(parent,graphite,0,0,z+.8,r*.56,.57);
  cylinder(parent,silver,0,0,z+1.09,r*.52,.18);
  cylinder(parent,black,0,0,z+1.19,r*.22,.04,6);
  if (showKey) slab(parent,black,r*.48,0,z+1.19,r*.21,r*.19,.06,.02);
}

// The only external outline comes from RotarySession. Bores, keyways and
// face markings on the display model stay inside the root circle.
function rotor(parent, part, color, load, front) {
  const {kind, outline, width} = part;
  const wheel = kind==='gear' || kind==='ratchet';
  const cam = kind==='cam';
  const roller = kind==='roller';
  const body = new T.Shape(outline.map(([x,y]) => new T.Vector2(x,y)));
  const top = width/2;
  const r = Math.min(...outline.map(([x,y]) => Math.hypot(x,y)));
  const back = -top;
  const holes = [];
  function bore(x,y,r) {
    const path = new T.Path();
    path.absarc(x,y,r,0,TAU,true);
    body.holes.push(path);
    holes.push([x,y,r]);
  }
  if (wheel && r>10) {
    for (let i=0; i<6; ++i) {
      const a = (i+.5)*TAU/6;
      bore(.61*r*Math.cos(a),.61*r*Math.sin(a),.155*r);
    }
  }
  if (cam) {
    const {radius,eccentricity} = load.cam;
    for (const x of [-1,1]) bore(x*radius*.48,-eccentricity-radius*.31,.126*radius);
  }
  const geom = new T.ExtrudeGeometry(body,{depth:width,bevelEnabled:false,curveSegments:16});
  const mesh = solid(parent, geom, color,0,0,back,.32,.365);
  // Darker side walls preserve the tooth profile under grazing light.
  const wall = mesh.material.clone();
  wall.color.multiplyScalar(.69);
  mesh.material = [mesh.material,wall];
  contour(parent,outline,top+.008,.52);
  contour(parent,outline,back-.008,.27);
  for (const [x,y,r] of holes) {
    ring(parent,steel,x,y,top,r+.055,.075);
    ring(parent,graphite,x,y,back,r+.055,.07);
  }
  if (wheel) {
    ring(parent,graphite,0,0,top,r*.87,.082);
    ring(parent,color,0,0,top,r*.84,.12);
    if (r>10) ring(parent,color,0,0,top,r*.389,.12);
    const index = r*.24;
    slab(parent,'#f2f8f8', r*.717,0,top+.05,index,r*.047,.107,.05);
    if (front) hub(parent,top,Math.min(.32*r,5.1),true);
    else cylinder(parent,steel,0,0,top,r*.244,1.65);
  } else if (cam) {
    const {radius,eccentricity} = load.cam;
    ring(parent,graphite,0,-eccentricity,top,radius-.87,.085);
    ring(parent,color,0,-eccentricity,top,radius-1.21,.12);
    slab(parent,'#eef8fa',0,-(radius+eccentricity)*.73,top+.06,.74,radius*.4,.15);
    hub(parent,top,r*.51,true);
  } else if (roller) {
    cylinder(parent,graphite,0,0,top,r*.77,.45);
    cylinder(parent,steel,0,0,top+.2,r*.61,.48);
    socket(parent,0,0,top+.47,r*.39);
  } else if (kind==='pawl') {
    const w=Math.max(...outline.map(p=>p[0]));
    const h=Math.max(...outline.map(p=>p[1]));
    slab(parent,graphite,w/2,h*.744,top+.045,w*.23,w*.82,.13);
  }
}

// The return spring illustrates the current guide travel. It supplies no
// follower pose, load or joint equation to the solver.
function guide(scene, input, p, pose) {
  const cam = p.kind==='roller';
  const spec = input.load;
  const preloaded = !cam || spec.return_mode==='preloaded';
  const travel = cam ? 2*spec.cam.eccentricity : spec.ratchet.tip_radius-spec.ratchet.root_radius;
  const height = Math.max(...p.outline.map(q=>q[1]));
  const x = pose.center[0]+(cam ? 0 : Math.max(...p.outline.map(q=>q[0]))/2);
  const y0 = pose.center[1]-pose.lift;
  const rest = y0+height+2;
  const anchor = rest+travel+7;
  const mount = group(scene,x,0,p.z);
  const moving = group(mount);
  const pin = cylinder(moving,silver,0,(anchor+rest+5)/2,0,1.03,anchor-rest+9);
  pin.rotation.x=0;
  if (cam) {
    slab(moving,steel,0,y0+height*.8,-p.width*.55,3.8,2*height,.63,.42);
    slab(moving,steel,0,y0+height+.86,0,3.8,1.8,p.width+1.2,.34);
  }
  const collar = (obj,y,r,h,color) => {
    const b=cylinder(obj,color,0,y,0,r,h);
    b.rotation.x=0;
  };
  collar(moving,rest,2.62,1.1,graphite);
  collar(moving,rest+.38,2.64,.53,steel);
  collar(mount,anchor,2.76,1.24,graphite);
  collar(mount,anchor+.41,2.83,.55,steel);
  collar(mount,anchor+4.91,1.63,.64,graphite);
  collar(mount,anchor+5.25,1.58,.26,steel);
  collar(moving,anchor+6.8,1.37,.52,graphite);
  slab(mount,graphite,0,anchor+2.65,0,10.4,4.6,6.8,.54);
  slab(mount,steel,0,anchor+2.65,3.44,10,4.14,.63,.31);
  for (const s of [-1,1]) socket(mount,3.55*s,anchor+2.65,3.86,.8);
  slab(mount,black,0,anchor+2.65,3.83,.76,2.63,.11);
  if (spec.max_lift!=null) {
    const stop=rest+spec.max_lift+.38+.53/2;
    for (const sign of [-1,1]) {
      // Cantilevered from the top guide. Keep both posts entirely within
      // the cam's own axial layer, clear of the wheel on the layer behind.
      slab(mount,graphite,3.86*sign,(stop+anchor+1)/2,0,.92,anchor-stop+1,2.26);
      slab(mount,'#d94322',3.43*sign,stop+.55,0,2.15,1.1,3.4,.12);
      socket(mount,3.86*sign,stop+.55,1.73,.34);
    }
  }
  let spring;
  if (preloaded) {
    const path = new T.CatmullRomCurve3(Array.from({length:129},(_,i) => {
      const a = TAU*6*i/128;
      return new T.Vector3(2*Math.cos(a),12*i/128,2*Math.sin(a));
    }));
    spring=solid(mount,new T.TubeGeometry(path,176,.29,8,false),steel,0,0,0,.66,.23);
  }
  return {mount,anchor,x,top:anchor+travel+7.1,update(lift) {
    moving.position.y=lift;
    if (spring) {
      spring.position.y=rest+lift+.64;
      spring.scale.y=(anchor-.59-spring.position.y)/12;
    }
  }};
}

function frame(parent, extent, back, bearing, clamp) {
  const {min,max}=extent;
  const x=(min.x+max.x)/2, y=(min.y+max.y)/2;
  const w=max.x-min.x+10, h=max.y-min.y+9;
  slab(parent,graphite,x,y,back-2.65,w+.5,h+.5,4,2);
  slab(parent,steel,x,y,back-.87,w,h,1.45,.69);
  slab(parent,'#8196a6',x,y,back-.2,w-1.6,h-1.6,.36,.17);
  for(const sx of [-1,1]) for(const sy of [-1,1]) {
    socket(parent,x+sx*(w/2-3.7),y+sy*(h/2-3.7),back,1.05);
  }
  for (const [sx,sy] of bearing) {
    cylinder(parent,graphite,sx,sy,back+.4,5.2,1.4);
    cylinder(parent,steel,sx,sy,back+1.15,4.8,.53);
    ring(parent,black,sx,sy,back+1.43,3.44,.102);
  }
  if (clamp) slab(parent,graphite,clamp.x,clamp.anchor+2.65,back+.3,8.8,4.3,.9);
}

function dispose(obj) {
  obj.traverse(o => {
    o.geometry?.dispose();
    if (Array.isArray(o.material)) o.material.forEach(m => m.dispose());
    else o.material?.dispose();
  });
  obj.clear();
}

export function createStage() {
  const el = $('viewport');
  const renderer = new T.WebGLRenderer({antialias:true,alpha:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  renderer.domElement.setAttribute('aria-label','旋转机构三维视图');
  el.prepend(renderer.domElement);
  const scene = new T.Scene();
  const env = new RoomEnvironment();
  const pmrem = new T.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(env,.025).texture;
  env.dispose();
  pmrem.dispose();
  const camera = new T.OrthographicCamera(-1,1,1,-1,.1,1600);
  const orbit = new OrbitControls(camera,renderer.domElement);
  orbit.minZoom=.4;
  orbit.maxZoom=20;
  const sun = new T.DirectionalLight(0xfffafa,2.05);
  sun.position.set(-56,95,120);
  sun.castShadow=true;
  sun.shadow.mapSize.set(1024,1024);
  Object.assign(sun.shadow.camera,{left:-110,right:110,top:110,bottom:-110,near:3,far:380});
  sun.shadow.normalBias=.024;
  sun.shadow.bias=-.00015;
  const rim = new T.DirectionalLight(0xeffaff,1.25);
  rim.position.set(35,-25,25);
  scene.add(sun,sun.target,rim,new T.HemisphereLight(0xf3f7ff,0xb7c3d0,1.3));
  const assembly=group(scene);
  let input, assemblyBox, clip, report, slider, guidePart, axisHolder;
  let parts=[], shaftEnds=[], marks=[], expanded=false, focusIndex=0;
  const origin = new T.Vector3();

  function draw() {
    renderer.render(scene,camera);
    const w=el.clientWidth,h=el.clientHeight;
    const project = p => {
      p.project(camera);
      return [(p.x+1)*w/2,(1-p.y)*h/2];
    };
    for (const {dot,path,line,point,normal,half} of marks) {
      const [x,y]=project(new T.Vector3(...point));
      const [nx,ny]=project(new T.Vector3(...point).add(new T.Vector3(...normal,0)));
      const near=project(new T.Vector3(...point).add(new T.Vector3(0,0,half)));
      const far=project(new T.Vector3(...point).add(new T.Vector3(0,0,-half)));
      line.setAttribute('points',near.join(',')+' '+far.join(','));
      const a=Math.atan2(ny-y,nx-x);
      dot.setAttribute('cx',x);
      dot.setAttribute('cy',y);
      path.setAttribute('d','M 5 0 H 29 M 23 -4 L 29 0 23 4');
      path.setAttribute('transform','translate('+x+' '+y+') rotate('+(a*180/Math.PI)+')');
    }
  }

  function resize() {
    const w=el.clientWidth,h=el.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w,h,false);
    if (clip) {
      const size=Math.max(clip.x/(w*.9),clip.y/(h-Math.min(146,h*.32)));
      camera.left=-w*size/2;
      camera.right=w*size/2;
      camera.top=h*size/2;
      camera.bottom=-h*size/2;
      camera.updateProjectionMatrix();
    }
    draw();
  }

  function fit(target, view, box) {
    camera.zoom=1;
    camera.position.copy(target).add(view.normalize().multiplyScalar(260));
    orbit.target.copy(target);
    camera.lookAt(target);
    camera.updateMatrixWorld();
    const bounds=box.clone().applyMatrix4(camera.matrixWorldInverse);
    clip=bounds.getSize(new T.Vector3());
    orbit.update();
    resize();
  }

  function home(front=false) {
    focusIndex=0;
    el.classList.remove('closeup');
    const view=front ? new T.Vector3(0,0,1) :
      new T.Vector3(expanded ? -.94 : -.35, .33, 1);
    fit(origin,view,assemblyBox);
  }

  function inspect() {
    el.classList.add('closeup');
    const choices=[...new Map(report.contacts.map(c=>[c.pair.join('-'),c])).values()];
    const contact=choices.length ? choices[focusIndex++%choices.length] : null;
    let target;
    if (contact) {
      const [x,y,z]=contact.point;
      target=new T.Vector3(x,y,depth(z));
    } else {
      // If teeth are in backlash there is no witness yet. Show the two rims.
      const first=parts[0];
      const pose=report.poses.find(p=>p.body===first.body);
      target=new T.Vector3(...pose.center,first.z);
      if (first.pitch_radius) target.x+=first.pitch_radius;
      else target.y+=input.load.cam.radius;
    }
    const span=parts.length>2 ? 18 : 14;
    const box=new T.Box3().setFromCenterAndSize(target,new T.Vector3(span,span,1));
    fit(target,new T.Vector3(0,0,1),box);
  }

  function depth(z) {
    return expanded ? z*3.2 : z;
  }

  function show(result) {
    report=result;
    const poses=new Map(result.poses.map(p=>[p.body,p]));
    for (const part of parts) {
      const pose=poses.get(part.body);
      part.group.position.set(...pose.center,depth(part.z));
      part.group.rotation.z=pose.angle;
    }
    if (slider) {
      slider.mount.position.z=depth(guidePart.z);
      slider.update(poses.get(guidePart.body).lift);
    }
    marks=result.contacts.map(c => {
      const dot=document.createElementNS($('markers').namespaceURI,'circle');
      const path=document.createElementNS($('markers').namespaceURI,'path');
      const line=document.createElementNS($('markers').namespaceURI,'polyline');
      const half=Math.min(...parts.filter(p=>c.pair.includes(p.id)).map(p=>p.width))/2;
      dot.setAttribute('r',5.4);
      dot.dataset.pair=c.pair.join('-');
      dot.dataset.point=c.point.join(',');
      return {dot,path,line,half,point:[c.point[0],c.point[1],depth(c.point[2])],normal:c.normal};
    });
    $('markers').replaceChildren(...marks.flatMap(m=>[m.line,m.path,m.dot]));
    draw();
  }

  function layout() {
    const back=-8;
    for (const item of shaftEnds) {
      const z=depth(item.z)-back;
      item.pin.scale.y=z;
      item.pin.position.z=back+z/2;
    }
    if (slider) {
      const dz=depth(guidePart.z)-back;
      axisHolder.position.z=back+dz/2;
      axisHolder.scale.z=dz;
    }
    assemblyBox=new T.Box3().setFromObject(assembly,true);
    assemblyBox.max.z+=1;
    if (slider) assemblyBox.max.y=Math.max(assemblyBox.max.y,slider.top);
    assemblyBox.getCenter(origin);
    sun.target.position.copy(origin);
    sun.position.copy(origin).add(new T.Vector3(-56,95,120));
    $('mode').textContent=expanded ? '分层示意　轴向间距放大 3.2 倍' : '正交投影　单位 mm';
  }

  function select(spec,geometry,initial,styles) {
    dispose(assembly);
    input=spec;
    expanded=false;
    shaftEnds=[];
    parts=geometry.parts.map(p=>({...p,group:group(assembly)}));
    const extent=new T.Box3();
    const poses=new Map(initial.poses.map(p=>[p.body,p]));
    const bearing=[];
    const front=new Map();
    for (const p of parts) front.set(p.body,Math.max(front.get(p.body)??-Infinity,p.z));
    for (const shaft of input.shafts) {
      const [x,y]=shaft.center;
      bearing.push(shaft.center);
      shaftEnds.push({pin:cylinder(assembly,steel,x,y,0,1.55,1),z:front.get(shaft.body)});
    }
    for (const p of parts) {
      rotor(p.group,p,styles.get(p.id).color,input.load,front.get(p.body)===p.z);
      if (p.kind==='roller' || p.kind==='pawl') continue;
      const [x,y]=poses.get(p.body).center;
      const r=Math.max(...p.outline.map(q=>Math.hypot(...q)));
      extent.expandByPoint(new T.Vector3(x-r,y-r,0));
      extent.expandByPoint(new T.Vector3(x+r,y+r,0));
    }
    guidePart=parts.find(p=>p.kind==='roller'||p.kind==='pawl');
    slider=guidePart ? guide(assembly,input,guidePart,poses.get(guidePart.body)) : null;
    if (slider) {
      extent.max.y=slider.anchor+5.8;
      axisHolder=slab(assembly,graphite,slider.x,slider.anchor+2.65,0,6.9,4.1,1);
    }
    frame(assembly,extent,-8,bearing,slider);
    $('separate').hidden=input.stages.length<2;
    $('separate').setAttribute('aria-pressed','false');
    show(initial);
    layout();
    home();
  }

  orbit.addEventListener('change',draw);
  $('home').onclick=()=>home();
  $('front').onclick=()=>home(true);
  $('inspect').onclick=inspect;
  $('annotations').onclick=()=>{
    $('markers').toggleAttribute('hidden');
    $('annotations').setAttribute('aria-pressed',String(!$('markers').hasAttribute('hidden')));
  };
  $('separate').onclick=()=>{
    expanded=!expanded;
    $('separate').setAttribute('aria-pressed',String(expanded));
    show(report);
    layout();
    home();
  };
  new ResizeObserver(resize).observe(el);
  return {select,show};
}
