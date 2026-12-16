// Build the release CLI and pkg-web, then run:
//   python scripts/fusion360/spatial_cases.py
//   node scripts/fusion360/spatial_parity.mjs
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { initSync, MotionSession } from '../../crates/ansatz-wasm/pkg-web/ansatz_wasm.js';

const root = fileURLToPath(new URL('../../', import.meta.url));
const cli = join(root, 'target/release', process.platform === 'win32' ? 'ansatz-cli.exe' : 'ansatz-cli');
initSync({ module: readFileSync(join(root, 'crates/ansatz-wasm/pkg-web/ansatz_wasm_bg.wasm')) });

// Stop probes must be last: the CLI exits with code 1 on a geometric stop.
// Both endpoints are feasible, but the continuous path must be rejected.
const turns = [0, 90, 360, 0, -360, 0];
const cases = [
  { name: 'cardan', degrees: turns },
  { name: 'rocker', degrees: [0, -85, 30, 0], blocked: 180 },
  { name: 'rssr', degrees: [0, -90, 32, 0], blocked: 180 },
  { name: 'dual', degrees: turns },
  { name: 'narrow-rssr', degrees: [0, -2, 1.5, 0], blocked: 5 },
];
const modes = [[1], [-1]];
const dualModes = [[1, 1], [1, -1], [-1, 1], [-1, -1]];
const joint = 1;
let branches = 0, paths = 0, frames = 0, stops = 0;

function unwrap(envelope, label) {
  assert.equal(envelope.ok, true, label + ' ' + JSON.stringify(envelope.error));
  return envelope.result;
}

for (const { name, degrees, blocked } of cases) {
  const input = readFileSync(join(root, 'target/fusion360/spatial', name + '.json'), 'utf8');
  const targets = degrees.concat(blocked === undefined ? [] : [blocked]).map(d => d * Math.PI / 180);
  for (const signs of name === 'dual' ? dualModes : modes) {
    const label = name + ' [' + signs + ']';
    const args = ['track', '--trace', '--branches=' + signs.join(','),
      ...targets.flatMap(value => ['--drive', joint + '=' + value])];
    const run = spawnSync(cli, args, { input, encoding: 'utf8', timeout: 30000, maxBuffer: 16 << 20 });
    if (run.error) throw run.error;
    assert.equal(run.status, blocked === undefined ? 0 : 1, label + ' ' + run.stderr);
    const native = run.stdout.trim().split(/\r?\n/).map(line => JSON.parse(line));
    assert.equal(native.length, targets.length, label);
    const session = new MotionSession(JSON.parse(input));
    try {
      const selected = unwrap(session.selectBranches(joint, signs), label);
      assert.equal(selected.reached, true, label);
      assert.deepEqual(selected.branches.map(b => b.side), signs, label);
      let previous = selected;
      for (const [i, target] of targets.entries()) {
        const step = label + ' target=' + target;
        const path = unwrap(session.driveTrace(joint, target), step);
        // Compare the entire contract, including signed zeros and every accepted substep.
        assert.deepEqual(path, native[i], step);
        const { result, frames: accepted } = path;
        const stop = blocked !== undefined && i === targets.length - 1;
        assert.equal(result.reached, !stop, step);
        assert.equal(result.stopped, stop ? 'singular' : null, step);
        assert.equal(accepted.length, result.steps, step);
        assert.deepEqual(unwrap(session.snapshot(), step), result.report, step);
        for (const sample of [...accepted, result]) {
          assert.deepEqual(sample.branches.map(b => b.side), signs, step);
        }
        if (stop) {
          assert.equal(accepted.length, 0, step);
          // Rollback restores the measured phase, which may have rounding error at zero.
          assert.equal(result.applied, previous.phases.find(p => p.constraint_id === joint).value, step);
          assert.deepEqual(result.report, previous.report, step);
          stops++;
        } else {
          assert.ok(accepted.length > 0, step);
          assert.deepEqual(accepted.at(-1).report, result.report, step);
        }
        previous = result;
        frames += accepted.length;
        paths++;
      }
      branches++;
    } finally {
      session.free();
    }
  }
}
assert.equal(branches, 12);
assert.equal(stops, 6);
console.log('Spatial CLI/WASM parity passed', { assemblies: cases.length, branches, paths, frames, stops });
