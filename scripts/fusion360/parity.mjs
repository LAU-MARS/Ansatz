// Compare both web APIs with the native CLI on the identical per-frame input.
import assert from 'node:assert/strict';
import { readFileSync, readdirSync } from 'node:fs';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';

const [pkg, out] = process.argv.slice(2);
if (!out) throw new Error('usage: node parity.mjs <pkg-web> <sample-output>');
const wasm = await import(pathToFileURL(join(pkg, 'ansatz_wasm.js')).href);
wasm.initSync({ module: readFileSync(join(pkg, 'ansatz_wasm_bg.wasm')) });

// Keep every numeric comparison exact except for the sign of zero.
function normalizeZeros(value) {
  if (value === 0) return 0;
  if (value && typeof value === 'object') {
    for (const key of Object.keys(value)) value[key] = normalizeZeros(value[key]);
  }
  return value;
}

const reports = JSON.parse(readFileSync(join(out, 'reports.json'), 'utf8'));
const corpus = join(out, 'corpus');
assert.ok(reports.length > 0, 'empty trajectory');
assert.equal(readdirSync(corpus, { withFileTypes: true }).filter(d => d.isDirectory()).length,
  reports.length, 'frame count differs from reports');
for (const [index, result] of reports.entries()) {
  const frame = String(index).padStart(4, '0');
  const input = readFileSync(join(corpus, frame, 'model.json'), 'utf8');
  assert.equal(result.outcome, 'converged', frame);
  const expected = { ok: true, result: normalizeZeros(result) };
  const structured = wasm.solve(JSON.parse(input));
  const text = JSON.parse(wasm.solveJson(input));
  assert.deepStrictEqual(normalizeZeros(structured), expected, `frame ${frame}: WASM solve`);
  assert.deepStrictEqual(normalizeZeros(text), expected, `frame ${frame}: WASM solveJson`);
}
console.log(JSON.stringify({ version: wasm.version(), frames: reports.length, passed: reports.length }));
