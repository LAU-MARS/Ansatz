// Replay the exact offline buffers and check both the solver and the surface
// witnesses. Run after building the native mesh_drive example and mesh_lab.py.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { initSync, MeshMotionSession, MotionSession } from '../../crates/ansatz-wasm/pkg-web/ansatz_wasm.js';

const root = fileURLToPath(new URL('../..', import.meta.url));
const folder = resolve(process.argv[2] || join(root, 'local-data/fusion360/lab'));
const exe = join(root, 'target/release/examples', process.platform === 'win32' ? 'mesh_drive.exe' : 'mesh_drive');
const page = readFileSync(join(folder, 'mesh.html'), 'utf8');
const data = id => page.match(new RegExp('<script id="' + id + '"[^>]*>(.*?)</script>', 's'))[1];
const { examples } = JSON.parse(data('scenes'));
const wasm = Buffer.from(data('wasm'), 'base64');
assert.deepEqual(wasm, readFileSync(join(root, 'crates/ansatz-wasm/pkg-web/ansatz_wasm_bg.wasm')));
initSync({ module: wasm });

function unwrap(envelope) {
  assert.ok(envelope.ok, envelope.error?.message);
  return envelope.result;
}

const add = (a,b) => a.map((x,i) => x+b[i]);
const sub = (a,b) => a.map((x,i) => x-b[i]);
const scale = (a,k) => a.map(x => x*k);
const dot = (a,b) => a.reduce((s,x,i) => s+x*b[i], 0);
const cross = (a,b) => a.map((_,i) => a[(i+1)%3]*b[(i+2)%3]-a[(i+2)%3]*b[(i+1)%3]);

// Independent Rodrigues transform and projection onto the reported face.
function world(pose, p) {
  const {x,y,z} = pose.translation;
  const w = pose.rotation.vector;
  const angle = Math.hypot(...w);
  if (!angle) return add(p, [x,y,z]);
  const k = scale(w,1/angle);
  const offset = add(scale(cross(k,p),Math.sin(angle)),scale(k,dot(k,p)*(1-Math.cos(angle))));
  return add(add([x,y,z],scale(p,Math.cos(angle))),offset);
}

function checkContact(scene, { motion, contact, stats }) {
  assert.equal(motion.stopped, 'collision');
  assert.equal(motion.reached, false);
  assert.equal(motion.report.outcome, 'converged');
  assert.deepEqual(contact.pair, scene.expectedPair);
  assert.equal(stats.pairs+stats.excluded, scene.parts.length*(scene.parts.length-1)/2);
  assert.ok(stats.triangle_tests > 0 && stats.candidates > 0);
  assert.ok(contact.gap >= scene.clearance-1e-10 && contact.gap < scene.clearance+1e-6);
  assert.ok(Math.abs(Math.hypot(...contact.normal)-1)<1e-10);
  for (const [side,id] of contact.pair.entries()) {
    const mesh = scene.parts.find(m => m.entity===id);
    const pose = motion.report.entities.find(e => e.id===id).geometry.pose;
    const face = contact.triangles[side]*3;
    const [a,b,c] = mesh.indices.slice(face,face+3).map(i => world(pose, mesh.positions.slice(3*i,3*i+3)));
    const witness = add(contact.point, scale(contact.normal,(side-.5)*contact.gap));
    const normal = cross(sub(b,a),sub(c,a));
    const unit = scale(normal,1/Math.hypot(...normal));
    assert.ok(Math.abs(dot(sub(witness,a),unit)) < 1e-8, 'witness off plane');
    for (const [u,v] of [[a,b],[b,c],[c,a]]) {
      const edge = sub(v,u);
      assert.ok(dot(cross(edge,sub(witness,u)),unit) >= -1e-8*Math.hypot(...edge), 'witness outside face');
    }
  }
}

function replay(scene, targets, check) {
  const { input, driver, channel, exclude, clearance } = scene;
  const meshes = scene.parts.map(({entity,positions,indices}) => ({entity,positions,indices}));
  const guard = { meshes, exclude, clearance };
  const native = spawnSync(exe, [], {
    input:JSON.stringify({input,driver,channel,guard,targets}), encoding:'utf8', maxBuffer:64*1024*1024,
  });
  assert.equal(native.status,0,native.error?.message || native.stderr);
  const expected = JSON.parse(native.stdout);
  const session = new MeshMotionSession(input,guard);
  const drive = x => unwrap(session.drive(driver,channel,x));
  try {
    const results = targets.map(x => {
      const result = drive(x);
      assert.deepEqual(unwrap(session.snapshot()),result.motion.report);
      return result;
    });
    // Compare the JSON contract, normalizing JS negative zero.
    assert.deepEqual(JSON.parse(JSON.stringify(results)), JSON.parse(JSON.stringify(expected)));
    check(results,drive);
  } finally { session.free(); }
}

function checkInterception(scene) {
  const {input,driver,channel,start,target} = scene;
  replay(scene,[start,target,target,start],([initial,hit,retry,back],drive) => {
    assert.ok(initial.motion.reached && !initial.contact);
    assert.ok(back.motion.reached && !back.contact && back.motion.applied===start);
    checkContact(scene,hit);
    checkContact(scene,retry);
    assert.ok(Math.abs(retry.motion.applied-hit.motion.applied)<1e-7);

    // An ordinary session should progress beyond contact. This distinguishes
    // a mesh interception from a hardcoded drive limit.
    const free = new MotionSession(input);
    try {
      const probe = hit.motion.applied+.02*(target-hit.motion.applied);
      const unguarded = unwrap(channel ? free.driveCoordinate(driver,channel,probe) : free.drive(driver,probe));
      assert.ok(unguarded.reached);
    } finally { free.free(); }
    const pieces = 47;
    let stepped;
    for (let i=1; i<=pieces; ++i) {
      stepped = drive(start+(target-start)*i/pieces);
      if (stepped.motion.stopped) break;
    }
    checkContact(scene,stepped);
    assert.ok(Math.abs(stepped.motion.applied-hit.motion.applied)<1e-5);
    assert.ok(drive(start).motion.reached);
    if (scene.crank) {
      const {top,piston} = scene.crank;
      const y = hit.motion.report.entities.find(e => e.id===piston).geometry.pose.translation.y;
      assert.ok(Math.abs((top-y)*10-39.99)<1e-5);
      const reverse = drive(-target);
      checkContact(scene,reverse);
      assert.ok(Math.abs(reverse.motion.applied+hit.motion.applied)<1e-6);
      assert.ok(drive(start).motion.reached);
    }
    console.log(scene.key, hit.stats.pairs, 'pairs, hit', hit.contact.pair,
      (hit.motion.applied*180/Math.PI).toFixed(6)+' deg, gap', (10*hit.contact.gap).toFixed(7)+' mm');
  });
}

// Independent slider-crank kinematics in cm. Check the revolute input,
// swinging rod and both translating bodies, including the old failure angle.
function checkCrank(scene) {
  const {shaft,rod,slider,piston} = scene.crank;
  const pose = (entities,id) => entities.find(e=>e.id===id).geometry.pose;
  const initial = scene.input.model.entities;
  const R=3.5, L=9.75;
  let maxError = 0;
  function inspect(result,angle) {
    const {motion,contact} = result;
    assert.ok(motion.reached && !contact && motion.stopped===null);
    const entities = motion.report.entities;
    const near = (x,y) => {
      maxError = Math.max(maxError, Math.abs(x-y));
      assert.ok(Math.abs(x-y)<1e-6, 'crank at '+angle+': '+x+' vs '+y);
    };
    near(motion.applied,angle);
    const crankZ = R*Math.sin(angle);
    const dy = R*Math.cos(angle)+Math.sqrt(L*L-crankZ*crankZ)-R-L;
    for (const id of [piston,slider]) {
      const start = pose(initial,id).translation;
      const end = pose(entities,id);
      near(end.translation.x,start.x);
      near(end.translation.y,start.y+dy);
      near(end.translation.z,start.z);
      near(Math.hypot(...end.rotation.vector),0);
    }
    const crank = pose(entities,shaft);
    near(crank.translation.x, pose(initial,shaft).translation.x);
    near(crank.translation.y,R*Math.cos(angle));
    near(crank.translation.z,crankZ);
    const conrod = pose(entities,rod);
    near(conrod.rotation.vector[0],-Math.asin(crankZ/L));
    near(conrod.rotation.vector[1],0);
    near(conrod.rotation.vector[2],0);
    near(conrod.translation.z,0);
    near(conrod.translation.y,R+L+dy);
    // Check the slider at the housing slot even though this initially
    // touching pair is not part of the generic positive-clearance test.
    const bar = scene.parts.find(m=>m.entity===slider);
    const housing = pose(entities,31);
    near(Math.hypot(...housing.rotation.vector),0);
    const vertices = [];
    for (let i=0; i<bar.positions.length; i+=3) {
      vertices.push(sub(world(pose(entities,slider),bar.positions.slice(i,i+3)),world(housing,[0,0,0])));
    }
    // Intersect every triangle edge with the two slot lips. A side sweep
    // through the casing is possible even when all vertices miss the lips.
    let samples = 0;
    for (let i=0; i<bar.indices.length; i+=3) {
      for (let j=0;j<3;++j) {
        const a=vertices[bar.indices[i+j]], b=vertices[bar.indices[i+(j+1)%3]];
        for (const y of [15.99717525,16.25]) {
          if ((a[1]<y)===(b[1]<y)) continue;
          const z=a[2]+(b[2]-a[2])*(y-a[1])/(b[1]-a[1]);
          assert.ok(Math.abs(z)<=.750005, 'slider outside housing slot at '+angle);
          ++samples;
        }
      }
    }
    assert.ok(samples>0);
  }
  const targets = [0,-23.205*Math.PI/180,0,Math.PI/2,Math.PI,1.5*Math.PI,scene.target,0];
  replay(scene,targets,(results,drive) => {
    results.forEach((r,i)=>inspect(r,targets[i]));
    for (let step=1;step<=72;step++) {
      const angle=scene.target*step/72;
      inspect(drive(angle),angle);
    }
    inspect(drive(0),0);
    console.log('engine 70 mm slider-crank, pairs',results[0].stats.pairs,'max error',maxError);
  });
}

for (const scene of examples) {
  const {input,clearance} = scene;
  const meshes = scene.parts.map(({entity,positions,indices}) => ({entity,positions,indices}));
  // No initially separate pair may be removed from the test.
  for (const pair of scene.exclude) {
    const subset = meshes.filter(m => pair.includes(m.entity));
    assert.throws(() => new MeshMotionSession(input, {meshes:subset, clearance}),
      e => e.error?.message.includes('Initial mesh contact'), 'unexpected exclusion '+pair);
  }
  if (scene.crank) {
    checkCrank(scene);
    checkInterception({...scene,input:scene.withStop.input,parts:[...scene.parts,scene.withStop.part]});
  } else {
    checkInterception(scene);
  }
}
assert.equal(examples.length,4);
console.log('Native and WASM trajectories, exclusions, witnesses, fine steps and return travel passed.');
