// Verify plan and sequence against the native reports, including signed zero.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createRequire} from 'node:module';
import {fileURLToPath} from 'node:url';
import {join} from 'node:path';

const wasm = createRequire(import.meta.url)('../../crates/ansatz-wasm/pkg-node/ansatz_wasm.js');
const inputs = process.argv[2] ?? fileURLToPath(new URL('../../local-data/grabcad/lab/inputs/', import.meta.url));
const read = name => JSON.parse(readFileSync(join(inputs, name + '.json'), 'utf8'));
for (const name of ['right', 'left']) {
  for (const action of ['plan', 'sequence']) {
    const prefix = name + '.' + action;
    const response = wasm[action](read(prefix));
    assert.equal(response.ok, true, JSON.stringify(response.error));
    assert.deepStrictEqual(response.result, read(prefix + '.report'));
    console.log(prefix, 'CLI/WASM parity OK');
  }
}
