import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';

const $ = id => document.getElementById(id);
const center = new T.Vector3(5.5, 0, -.3);

function part(parent, geometry, color, x, y, z) {
  const mesh = new T.Mesh(geometry, new T.MeshStandardMaterial({
    color, metalness:.22, roughness:.46
  }));
  mesh.castShadow = mesh.receiveShadow = true;
  mesh.position.set(x,y,z);
  parent.add(mesh);
  return mesh;
}

function plate(parent, size, color, x, y, z, radius=.035) {
  return part(parent, new RoundedBoxGeometry(...size, 2, radius), color, x, y, z);
}

function fastener(parent, x, y, z) {
  const ring = part(parent, new T.CylinderGeometry(.135,.145,.024,24), 0x344351, x,y,z);
  ring.rotation.x = Math.PI/2;
  const head = part(parent, new T.CylinderGeometry(.103,.12,.03,24), 0xc6d3db, x,y,z+.012);
  head.rotation.x = Math.PI/2;
  const socket = part(parent, new T.CylinderGeometry(.062,.062,.01,6), 0x223442, x,y,z+.027);
  socket.rotation.x = Math.PI/2;
}

// The front scale is a texture on the stand. Its ticks share the model's X coordinates.
function ruler(parent,first) {
  const canvas = document.createElement('canvas');
  canvas.width = 14*160;
  canvas.height = 96;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#d7e3e9';
  ctx.fillRect(0,0,canvas.width,canvas.height);
  ctx.fillStyle = '#2d4556';
  ctx.font = 'bold 42px Consolas,monospace';
  ctx.textAlign = 'center';
  for (let i=0; i<=65; i++) {
    const x = 80+i*32;
    ctx.fillRect(x-2,0,4,i%5 ? 21 : 39);
    if (i%5===0) ctx.fillText(i/5+first,x,83);
  }
  const map = new T.CanvasTexture(canvas);
  map.colorSpace = T.SRGBColorSpace;
  map.anisotropy = 4;
  const face = new T.Mesh(new T.PlaneGeometry(14,.6), new T.MeshBasicMaterial({map}));
  face.rotation.x = Math.PI/2;
  face.position.set(5.5,-1.706,-1.67);
  parent.add(face);
}

function stand(assembly,wedge) {
  const world = new T.Group();
  assembly.add(world);
  if (wedge) {
    world.position.set(-3,0,-Math.SQRT2*2);
    // Decorative upright behind the two boxes. Keep the entire guide at Y > 1.
    plate(assembly, [2.6,.34,10], 0x40576b, 6,1.32,1);
    plate(assembly, [.85,.07,9.93], 0x263844, 6,1.13,1);
    for (const x of [5.25,6.75]) plate(assembly, [.45,.12,10], 0xc6d2df, x,1.09,1);
  }
  plate(world, [15.6,3.4,.78], 0x40576b, 5.5,0,-1.68,.1);
  plate(world, [15.4,3.24,.15], 0x263844, 5.5,0,-2.1);
  plate(world, [15.2,3.13,.1], 0x9cb0be, 5.5,0,-1.25);
  plate(world, [14.4,.75,.04], 0x314455, 5.5,0,-1.19);
  for (const sign of [-1,1]) {
    plate(world, [14.55,.53,.12], 0x304655, 5.5,sign*.64,-1.14);
    plate(world, [14.55,.59,.1], 0xd5e2ea, 5.5,sign*.64,-1.05);
    for (const x of [-1.6,12.6]) fastener(world, x,sign*1.23,-1.2);
  }
  ruler(world,wedge ? -4 : -1);
  const floor = new T.Mesh(new T.PlaneGeometry(50,50), new T.ShadowMaterial({opacity:.16}));
  floor.position.set(5.5,0,-2.18);
  floor.receiveShadow = true;
  world.add(floor);
}

function block({center,half_extents}, {color,mark}, wedge) {
  const group = new T.Group();
  const shell = plate(group, half_extents.map(v => v*2), color, ...center,.055);
  // Engraved face marks identify the driver and stop even with annotations hidden.
  if (mark==='drive') {
    const symbol = new T.Group();
    shell.add(symbol);
    if (wedge) {
      symbol.rotation.y = Math.PI/4;
      for (const x of [-1.05,1.05]) {
        plate(shell, [.08,.01,6], 0x046456, x,-1,0);
      }
    }
    for (const x of [-.28,.17]) {
      for (const side of [-1,1]) {
        const stroke = plate(symbol, [.53,.022,.12], 0xf3fffc, x,-1,side*.16);
        stroke.rotation.y = side*.7;
      }
    }
  } else if (mark==='stop') {
    for (const x of [-.18,.18]) plate(shell, [.18,.022,.85], 0xfff4ef, x,-1,0);
  } else {
    for (const x of [-.3,0,.3]) plate(shell, [.105,.022,.76], 0x55442d, x,-1,0);
  }
  const screws = new T.Group();
  shell.add(screws);
  if (wedge) screws.rotation.x = Math.PI/2;
  const [dx,,dz] = half_extents;
  const inset = wedge ? dz-.33 : .67;
  for (const x of [-dx+.33,dx-.33]) {
    for (const y of [-inset,inset]) fastener(screws, x,y,1);
  }
  return group;
}

export function createStage(styles) {
  const viewport = $('viewport');
  const renderer = new T.WebGLRenderer({antialias:true, alpha:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  renderer.domElement.setAttribute('aria-label','直线导轨三维视图，拖动旋转，滚轮缩放');
  viewport.prepend(renderer.domElement);
  const world = new T.Scene();
  const camera = new T.OrthographicCamera(-1,1,1,-1,.1,100);
  camera.up.set(0,0,1);
  const orbit = new OrbitControls(camera,renderer.domElement);
  orbit.minZoom = .5;
  orbit.maxZoom = 12;
  const sun = new T.DirectionalLight(0xfff9f0,2.35);
  sun.position.set(2,-5,11);
  sun.target.position.copy(center);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024,1024);
  Object.assign(sun.shadow.camera,{left:-10,right:10,bottom:-8,top:8,near:.1,far:30});
  sun.shadow.normalBias = .02;
  sun.shadow.bias = -.00025;
  const fill = new T.DirectionalLight(0xe5f2ff,1.55);
  fill.position.set(9,3,4);
  world.add(sun, sun.target, fill, new T.HemisphereLight(0xf6fbff,0xb4c8db,1.85));
  const assembly = new T.Group();
  world.add(assembly);
  let wedge = false;
  const bodies = new Map();
  let markers = [];

  function project(point) {
    const p = point.project(camera);
    return {x:(p.x+1)*viewport.clientWidth/2, y:(1-p.y)*viewport.clientHeight/2};
  }

  function draw() {
    renderer.render(world,camera);
    for (const {point,dot,outline,vertices} of markers) {
      const corners = vertices.map(v => {
        const p = project(new T.Vector3(...v));
        return p.x+','+p.y;
      });
      outline.setAttribute('points',corners.join(' '));
      const {x,y} = project(new T.Vector3(...point));
      dot.setAttribute('cx',x);
      dot.setAttribute('cy',y);
    }
    const placed = [];
    for (const {group,tag,anchor} of bodies.values()) {
      if ($('labels').hidden) continue;
      const {x,y} = project(group.localToWorld(anchor.clone()));
      if (tag.classList.contains('side')) {
        const stem = viewport.clientWidth<400 ? 14 : 20;
        tag.style.left = x+stem+'px';
        tag.style.top = y+'px';
        tag.style.setProperty('--stem',stem+'px');
        continue;
      }
      let top = y - Math.min(45,viewport.clientHeight*.085);
      for (const pos of placed) {
        if (Math.abs(pos.x-x)<64 && Math.abs(pos.top-top)<22) top = pos.top-24;
      }
      placed.push({x,top});
      tag.style.left = x+'px';
      tag.style.top = top+'px';
      tag.style.setProperty('--stem', (y-top)+'px');
    }
  }

  function resize() {
    const w = viewport.clientWidth, h = viewport.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w,h,false);
    const scale = Math.max(17.7/w, (wedge ? (h<400 ? 19.5 : 16.5) : 9.9)/h)/2;
    camera.left = -w*scale;
    camera.right = w*scale;
    // Leave room for the toolbar above the leftmost label on narrow screens.
    const pad = wedge ? 0 : T.MathUtils.clamp((465-h)*.12,0,24);
    camera.top = (h+2*pad)*scale;
    camera.bottom = (-h+2*pad)*scale;
    camera.updateProjectionMatrix();
    draw();
  }

  function home(front=false) {
    camera.zoom = 1;
    const view = wedge ? new T.Vector3(6,-23,6) : new T.Vector3(11,-23,16);
    camera.position.copy(center).add(front ? new T.Vector3(0,-24,0) : view);
    orbit.target.copy(center);
    orbit.update();
    resize();
  }

  function select(boxes,vertical) {
    wedge = vertical;
    assembly.traverse(obj => {
      obj.geometry?.dispose();
      obj.material?.map?.dispose();
      obj.material?.dispose();
    });
    assembly.clear();
    bodies.clear();
    $('labels').replaceChildren();
    if (wedge) center.set(2.5,0,1.1);
    else center.set(5.5,0,-.3);
    sun.target.position.copy(center);
    sun.position.copy(center).add(new T.Vector3(-3.5,-5,11));
    stand(assembly,wedge);
    for (const box of boxes) {
      const id = box.entity;
      const group = block(box,styles[id],wedge);
      assembly.add(group);
      const tag = document.createElement('div');
      tag.className = 'legend';
      tag.style.setProperty('--swatch',styles[id].color);
      tag.textContent = styles[id].name;
      $('labels').append(tag);
      const anchor = new T.Vector3(0,0,1.03);
      if (wedge && id===2) anchor.set(Math.SQRT2,0,4);
      if (wedge && id!==2) {
        anchor.set(1,0,0);
        tag.classList.add('side');
      }
      bodies.set(id,{group,tag,anchor});
    }
  }

  // In the straight fixtures the whole YZ face touches. On the ramp the slider
  // touches along its lower left edge and meets the overhead stop on its XY face.
  function contactOutline([x,,z],pair) {
    const square = [[-1,-1],[-1,1],[1,1],[1,-1]];
    if (!wedge) return square.map(([u,v]) => [x,u,v]);
    if (pair.includes(2)) return [[x,-1,z],[x,1,z]];
    return square.map(([u,v]) => [6+u,v,z]);
  }

  function show({report,contacts}) {
    for (const {id,geometry:{pose}} of report.entities) {
      const body = bodies.get(id);
      if (!body) continue;
      const {x,y,z} = pose.translation;
      body.group.position.set(x,y,z);
      const axis = new T.Vector3(...pose.rotation.vector);
      const angle = axis.length();
      if (angle) body.group.quaternion.setFromAxisAngle(axis.normalize(),angle);
      else body.group.quaternion.identity();
    }
    markers = contacts.map(({point,pair}) => {
      const outline = document.createElementNS($('markers').namespaceURI,'polygon');
      const dot = document.createElementNS($('markers').namespaceURI,'circle');
      dot.dataset.point = point.join(',');
      dot.dataset.pair = pair.join('-');
      dot.setAttribute('r',6);
      return {point,dot,outline,vertices:contactOutline(point,pair)};
    });
    $('markers').replaceChildren(...markers.flatMap(m => [m.outline,m.dot]));
    draw();
  }

  orbit.addEventListener('change',draw);
  $('home').onclick = () => home();
  $('front').onclick = () => home(true);
  $('annotations').onclick = () => {
    $('labels').hidden = !$('labels').hidden;
    $('annotations').setAttribute('aria-pressed',String(!$('labels').hidden));
    draw();
  };
  new ResizeObserver(resize).observe(viewport);
  home();
  return {select,show,home};
}
