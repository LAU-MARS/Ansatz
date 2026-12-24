// Compare the actual offline page with the native CLI. Independently check
// all four world transforms, including the offset cross pin, at every step.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { initSync, MotionSession } from '../../crates/ansatz-wasm/pkg-web/ansatz_wasm.js';

const root = fileURLToPath(new URL('../..', import.meta.url));
const cli = join(root, 'target/release', process.platform === 'win32' ? 'ansatz-cli.exe' : 'ansatz-cli');
const folder = resolve(process.argv[2] || join(root, 'local-data/fusion360/lab'));
const page = readFileSync(join(folder, 'helical.html'), 'utf8');
const data = id => page.match(new RegExp('<script id="' + id + '"[^>]*>(.*?)</script>', 's'))[1];
const scene = JSON.parse(data('scenes'));
const { input, sample } = scene;
const wasm = Buffer.from(data('wasm'), 'base64');
assert.deepEqual(wasm, readFileSync(join(root, 'crates/ansatz-wasm/pkg-web/ansatz_wasm_bg.wasm')));
initSync({ module: wasm });
assert.equal(sample, '82401_c5e8a654');
const raw = readFileSync(join(folder, 'inputs/helical-clamp.json'), 'utf8');
assert.deepEqual(input, JSON.parse(raw));
const joint = input.model.constraints.find(c => c.id === 1).kind;
assert.equal(joint.type, 'helical');
assert.equal(joint.lead, 0.15);
assert.deepEqual(input.welds, [[2, 3], [2, 4]]);
const tau = 2 * Math.PI, lead = 0.15;
const starts = new Map(input.model.entities.map(e => [e.id, e.geometry.pose]));
const unwrap = env => {
  assert.equal(env.ok, true, JSON.stringify(env.error));
  return env.result;
};
let frames = 0, maxError = 0, previous = 0;
function near(actual, expected) {
  const error = Math.abs(actual - expected);
  assert.ok(error < 1e-8, 'expected ' + expected + ', got ' + actual);
  maxError = Math.max(maxError, error);
}
function checkFrame({report, applied}, axis) {
  const angle = axis === 'rotation' ? applied : applied / lead * tau;
  const travel = angle / tau * lead;
  assert.ok(travel >= -1e-9 && travel <= 5.18 + 1e-9);
  assert.ok(Math.abs(angle - previous) <= Math.PI / 18 + 1e-9);
  previous = angle;
  assert.equal(report.outcome, 'converged');
  assert.equal(report.dof_remaining, 0);
  assert.equal(report.coordinates.length, 1);
  assert.equal(report.coordinates[0].coordinate, axis);
  near(report.joints[0].value, angle);
  const c = Math.cos(angle), s = Math.sin(angle);
  const pivot = joint.a_axis.origin;
  assert.equal(report.entities.length, 4);
  for (const {id, geometry: {pose}} of report.entities) {
    const src = starts.get(id);
    if (id === 1) {
      assert.deepEqual(pose, src);
      continue;
    }
    // Matrix form of a rotation about the clamp's +Y axis.
    const dx = src.translation.x - pivot.x, dz = src.translation.z - pivot.z;
    near(pose.translation.x, pivot.x + c * dx + s * dz);
    near(pose.translation.y, src.translation.y + travel);
    near(pose.translation.z, pivot.z - s * dx + c * dz);
    const [rx, ry, rz] = pose.rotation.vector;
    near(rx, 0);
    near(rz, 0);
    near(Math.cos(ry), c);
    near(Math.sin(ry), s);
  }
  frames++;
}

function run(commands) {
  const session = new MotionSession(input);
  previous = 0;
  try {
    assert.equal(unwrap(session.snapshot()).dof_remaining, 1);
    compare(session, commands);
  } finally {
    session.free();
  }
}

function compare(session, commands) {
  const args = ['track', '--trace', ...commands.map(([axis, value]) => '--drive=1.' + axis + '=' + value)];
  const proc = spawnSync(cli, args, { input: raw, encoding: 'utf8', maxBuffer: 32 << 20, timeout: 30000 });
  if (proc.error) throw proc.error;
  assert.equal(proc.status, commands.at(-1)[2] ? 1 : 0, proc.stderr);
  const native = proc.stdout.trim().split(/\r?\n/).map(line => JSON.parse(line));
  assert.equal(native.length, commands.length);
  for (const [i, [axis, target, blocker]] of commands.entries()) {
    const path = unwrap(session.driveCoordinateTrace(1, axis, target));
    assert.deepEqual(path, native[i], 'CLI / WASM mismatch on ' + axis + '=' + target);
    assert.equal(path.result.reached, !blocker);
    assert.equal(path.result.stopped, blocker ? 'joint_limit' : null);
    if (blocker) {
      assert.equal(path.result.blocking_coordinate, blocker);
      near(path.result.applied, axis === 'slide' ? 5.18 : 5.18 / lead * tau);
    } else near(path.result.applied, target);
    for (const f of path.frames) checkFrame(f, axis);
    near(unwrap(session.coordinateValue(1, 'rotation')), previous);
    near(unwrap(session.coordinateValue(1, 'slide')), previous / tau * lead);
  }
}
// A stopped command ends a CLI path. Compare the other paths in fresh sessions.
run([['rotation', tau], ['slide', 3.7], ['rotation', 36 * tau, 'slide']]);
run([['slide', 5.18], ['rotation', 0]]);
near(previous, 0);
run([['slide', 6, 'slide']]);

// Use the visible pad, not the cylinder proxy or the collision report, as
// the independent witness. The centered workpiece covers the whole pad in
// X/Z. All vertices above its front plane implies all triangles are clear.
const vertices = scene.parts.find(p => p.entity === 4).positions;
function padFront(pose, box) {
  const {translation:t, rotation:{vector:[rx,ry,rz]}} = pose;
  near(rx, 0);
  near(rz, 0);
  const c = Math.cos(ry), s = Math.sin(ry);
  let y = Infinity;
  for (let i = 0; i < vertices.length; i += 3) {
    const x = t.x + c * vertices[i] + s * vertices[i + 2];
    const z = t.z - s * vertices[i] + c * vertices[i + 2];
    if (box.center[0] === 0) {
      assert.ok(Math.abs(x - box.center[0]) < box.half_extents[0]);
      assert.ok(Math.abs(z - box.center[2]) < box.half_extents[2]);
    } else {
      assert.ok(x < box.center[0] - box.half_extents[0]);
    }
    y = Math.min(y, t.y + vertices[i + 1]);
  }
  return y;
}

let guarded = 0, collisions = 0;
function checkGuard(mm, x = 0) {
  const box = {
    moving:4, obstacle:5, center:[x,scene.jaw + mm / 20,3.8], half_extents:[1.2,mm / 20,1.25],
    radius:scene.padRadius, length:scene.padLength, front:scene.padFront
  };
  const face = box.center[1] + box.half_extents[1];
  const zero = padFront(starts.get(4), box);
  near(zero, scene.padFront);
  const touch = face - zero;
  const session = new MotionSession(input);
  const value = axis => unwrap(session.coordinateValue(1, axis));
  function drive(axis, target, expected, reason = null) {
    const start = value('slide');
    const {motion, contact} = unwrap(session.driveCoordinateGuarded(1, axis, target, box));
    assert.equal(motion.requested, target);
    assert.equal(motion.reached, reason === null);
    assert.equal(motion.stopped, reason);
    assert.equal(motion.report.outcome, 'converged');
    const angle = expected / lead * tau;
    near(motion.applied, axis === 'slide' ? expected : angle);
    near(value('slide'), expected);
    near(value('rotation'), angle);
    const pad = motion.report.entities.find(e => e.id === 4).geometry.pose;
    const y = padFront(pad, box);
    near(y - zero, expected);
    near(Math.cos(pad.rotation.vector[1]), Math.cos(angle));
    near(Math.sin(pad.rotation.vector[1]), Math.sin(angle));
    if (x === 0) assert.ok(y >= face - 1e-8, 'visible pad penetrated the workpiece');
    if (reason === 'collision') {
      near(y, face);
      assert.equal(contact.moving, 4);
      assert.equal(contact.obstacle, 5);
      assert.ok(contact.toi >= 0 && contact.toi <= 1);
      const targetSlide = axis === 'slide' ? target : target / tau * lead;
      const end = Math.max(0, Math.min(5.18, targetSlide));
      near(start + (end - start) * contact.toi, touch);
      near(contact.point[1], face);
      near(Math.abs(contact.normal[1]), 1);
      collisions++;
    } else {
      assert.ok(contact == null);
    }
    guarded++;
  }
  try {
    // Make room before inserting stock, exactly as in the interactive lab.
    assert.ok(unwrap(session.driveCoordinate(1, 'slide', 3.7)).reached);
    if (x !== 0 || touch < 0) {
      drive('slide', 0, 0);
      drive('rotation', -tau, 0, 'joint_limit');
      return;
    }
    drive('slide', 6, 5.18, 'joint_limit');
    drive('rotation', -3 * tau, touch, 'collision');
    drive('rotation', -3 * tau, touch, 'collision');
    for (let i = 0; i < 3; i++) {
      drive('rotation', (touch / lead + 1) * tau, touch + lead);
      drive('slide', 0, touch, 'collision');
      drive('slide', 3.7, 3.7);
      drive('rotation', 0, touch, 'collision');
    }
  } finally {
    session.free();
  }
}
for (const mm of [6, 12, 16]) checkGuard(mm);
checkGuard(0.1); // Thinner than the zero-pose clearance. Travel limit wins.
checkGuard(12, 4); // Laterally clear despite sweeping the same axial interval.
console.log(JSON.stringify({sample, frames, guarded, collisions, maxError}));
