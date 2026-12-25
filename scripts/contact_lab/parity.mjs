// Compare full native and web reports, then check the known geometry of each lab.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { initSync, ContactSession } from '../../crates/ansatz-wasm/pkg-web/ansatz_wasm.js';

const url = path => new URL(path, import.meta.url);
const cli = fileURLToPath(url('../../target/release/ansatz-cli' + (process.platform === 'win32' ? '.exe' : '')));
initSync({ module: readFileSync(url('../../crates/ansatz-wasm/pkg-web/ansatz_wasm_bg.wasm')) });
const close = (a, b) => assert.ok(Math.abs(a-b) < 1e-9, `${a} != ${b}`);
let count = 0;
for (const name of ['push', 'chain', 'wedge']) {
  const input = readFileSync(url(name + '.json'), 'utf8');
  const stop = name === 'push' ? 7 : 5;
  for (const targets of [[1e6, 0, 4, 10], [0, 1.75, 2, 2.25, 3.5, stop, 10, 10, -1]]) {
    const run = spawnSync(cli, ['contact', ...targets.flatMap(q => ['--target', String(q)])],
      { input, encoding:'utf8', timeout:30000 });
    if (run.error) throw run.error;
    assert.equal(run.status, 1, run.stderr); // A stop does not cancel later targets.
    const native = run.stdout.trim().split(/\r?\n/).map(line => JSON.parse(line));
    assert.equal(native.length, targets.length);
    const session = new ContactSession(JSON.parse(input));
    let peak = 0;
    try {
      for (const [i, target] of targets.entries()) {
        const envelope = session.drive(target);
        assert.ok(envelope.ok, JSON.stringify(envelope.error));
        const report = envelope.result;
        assert.deepEqual(report, native[i], name + ' target=' + target);
        assert.equal(report.reached, target <= stop);
        assert.equal(report.stopped, target > stop ? 'blocked' : null);
        const pos = id => report.report.entities.find(e => e.id === id).geometry.pose.translation;
        const x = Math.min(target, stop);
        peak = Math.max(peak, x);
        close(pos(2).x, x);
        // Side length 2. The ramp's face has equation X + Z = x + 2.
        if (name === 'wedge') {
          close(pos(3).x, 6);
          close(pos(3).z, Math.max(0, peak - 2));
          assert.ok(pos(3).x + pos(3).z - 2 >= x + 2 - 1e-9);
        } else {
          close(pos(3).x, Math.max(4, peak + 2));
          if (name === 'chain') close(pos(5).x, Math.max(7, peak + 4));
        }
        for (const c of report.contacts) close(c.gap, 0);
        count++;
      }
    } finally {
      session.free();
    }
  }
}
console.log('Contact lab passed', count, 'native/WASM comparisons and geometric checks.');
