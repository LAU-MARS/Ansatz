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
const { input, sample } = JSON.parse(data('scenes'));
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
console.log(JSON.stringify({sample, frames, maxError}));
