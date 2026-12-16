// Node 冒烟测试：加载 wasm-pack --target nodejs 产物（pkg-node），
// 对 core tests/parity 下的全部算例做「位级一致性」断言——
// 与 Rust 测试用的是同一份期望文件（十六进制位模式，非 epsilon 比较）。
//
// 运行前提：
//   wasm-pack build crates/ansatz-wasm --release --target nodejs --out-dir pkg-node
//   node crates/ansatz-wasm/smoke/node.mjs

import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { readFileSync, readdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));
const require = createRequire(import.meta.url);
const wasm = require(path.join(here, '..', 'pkg-node', 'ansatz_wasm.js'));

const PARITY_DIR = path.join(here, '..', '..', 'ansatz-core', 'tests', 'parity');

// f64 -> 0x… 位模式（与 Rust 的 to_bits 一致，大端规范序）
const buf = new ArrayBuffer(8);
const f64 = new Float64Array(buf);
const u64 = new BigUint64Array(buf);
const hexOf = (n) => {
  f64[0] = n;
  return '0x' + u64[0].toString(16).padStart(16, '0').toUpperCase();
};
const bitsOf = (n) => {
  f64[0] = n;
  return u64[0];
};
const parseHex = (s) => BigInt(s);

console.log(`wasm version() = ${wasm.version()}`);

const cases = readdirSync(PARITY_DIR)
  .filter((f) => f.endsWith('.model.json'))
  .map((f) => f.slice(0, -'.model.json'.length))
  .sort();
assert.ok(cases.length > 0, 'parity 目录下至少要有一个算例');

for (const name of cases) {
  const model = JSON.parse(readFileSync(path.join(PARITY_DIR, `${name}.model.json`), 'utf8'));
  const expected = JSON.parse(readFileSync(path.join(PARITY_DIR, `${name}.expected.json`), 'utf8'));

  // 1) 字符串 API（与 FFI 同形的 JSON 信封）
  const envelope = JSON.parse(wasm.solveJson(JSON.stringify(model)));
  assert.equal(envelope.ok, true, `${name}: envelope.ok`);
  const report = envelope.result;
  assert.equal(report.outcome, expected.outcome, `${name}: outcome`);

  // 2) 位级断言：wasm 输出必须与期望位模式逐位一致
  for (let i = 0; i < expected.entities.length; i++) {
    const g = report.entities[i].geometry;
    const w = expected.entities[i];
    if (g.type === 'point2') {
      assert.equal(bitsOf(g.x), parseHex(w.x), `${name}.x: ${hexOf(g.x)} != ${w.x}`);
      assert.equal(bitsOf(g.y), parseHex(w.y), `${name}.y: ${hexOf(g.y)} != ${w.y}`);
    } else if (g.type === 'rigid3') {
      const t = g.pose.translation, rv = g.pose.rotation.vector;
      const fields = [['tx', t.x], ['ty', t.y], ['tz', t.z], ['rx', rv[0]], ['ry', rv[1]], ['rz', rv[2]]];
      for (const [f, val] of fields) {
        assert.equal(bitsOf(val), parseHex(w.pose[f]), `${name}.${f}: ${hexOf(val)} != ${w.pose[f]}`);
      }
    } else {
      assert.fail(`未支持的 parity 实体类型 ${g.type}`);
    }
  }
  const diag = report.diagnostics;
  assert.equal(diag.dof_total, expected.dof_total);
  assert.equal(diag.dof_remaining, expected.dof_remaining);
  const maxAbs = Math.abs(diag.max_residual.residual);
  assert.equal(bitsOf(maxAbs), parseHex(expected.max_residual_abs), `${name}.max_residual_abs`);
  assert.equal(
    bitsOf(diag.jacobian_condition_estimate),
    parseHex(expected.jacobian_condition_estimate),
    `${name}.cond`
  );
  for (const field of ['residuals', 'joints']) {
    const value = field === 'joints' ? 'value' : 'residual';
    assert.equal(diag[field].length, expected[field].length);
    diag[field].forEach((entry, i) => {
      assert.equal(entry.constraint_id, expected[field][i].constraint_id);
      assert.equal(bitsOf(entry[value]), parseHex(expected[field][i][value]), `${name}.${field}[${i}]`);
    });
  }

  // 3) 结构化 API（serde-wasm-bindgen 路径）与字符串 API 结果一致
  const structured = wasm.solve(model);
  assert.equal(structured.ok, true);
  assert.deepEqual(structured, envelope, `${name}: complete structured/JSON envelope parity`);
  assert.equal(structured.result.outcome, expected.outcome);
  const sg = structured.result.entities[0].geometry;
  const wg = expected.entities[0];
  let firstNum, wantFirst;
  if (sg.type === 'point2') {
    firstNum = sg.x; wantFirst = wg.x;
  } else {
    firstNum = sg.pose.translation.x; wantFirst = wg.pose.tx;
  }
  assert.equal(bitsOf(firstNum), parseHex(wantFirst), `${name} structured first field`);

  console.log(`${name}: 位级一致`);
}

// 4) 错误路径：非法 JSON / 冲突模型
const bad = JSON.parse(wasm.solveJson('{ not json'));
assert.equal(bad.ok, false);
assert.equal(bad.error.kind, 'invalid_json');

const conflict = wasm.solve({
  entities: [{ id: 1, geometry: { type: 'point2', x: 3, y: 4 } }],
  constraints: [
    { id: 1, kind: { type: 'distance', a: 1, b: null, value: 3 } },
    { id: 2, kind: { type: 'distance', a: 1, b: null, value: 5 } },
  ],
});
assert.equal(conflict.ok, true); // 求解层结论
assert.equal(conflict.result.outcome, 'inconsistent');
assert.deepEqual(conflict.result.diagnostics.conflicts[0].constraint_ids, [1, 2]);
assert.ok(conflict.result.diagnostics.suggestions.length > 0);

// 结构化 API 的 schema 不符与字符串 API 报同一个 kind
const shapeless = wasm.solve({ entities: 'nope', constraints: [] });
assert.equal(shapeless.ok, false);
assert.equal(shapeless.error.kind, 'invalid_json');

console.log('error paths: ok=false(invalid_json) / inconsistent-with-diagnostics');
// A shared fixed base must separate the two otherwise independent hinges.
const zero = {x:0,y:0,z:0};
const axis = {origin:zero, direction:{...zero, z:1}};
const rig = {
  entities: [1,2,3].map(id=>({id,geometry:{type:'rigid3',pose:{translation:zero,rotation:{vector:[0,0,0]}}}})),
  constraints: [{id:1,kind:{type:'fixed',a:1}}, ...[2,3].map(id=>({id,
    kind:{type:'revolute',a:1,b:id,a_axis:axis,b_axis:axis}}))],
};
const motion = wasm.advance({model:rig,joint_id:2,target:2,max:1,max_step:0.4});
assert.equal(motion.result.reached,true);
assert.equal(motion.result.limit,'max');
assert.equal(motion.result.applied,1);
assert.equal(wasm.advance({model:rig,joint_id:44,target:1}).ok,false);
const compiled = new wasm.AssemblySession({model:rig});
try {
  assert.equal(compiled.snapshot().result.stats.components,2);
  const moved = compiled.drive(2,0.6);
  assert.equal(moved.result.stats.reused_components,1);
  assert.deepEqual(moved.result.stats.affected_entities,[2]);
  assert.equal(compiled.drive(42,1).ok,false);
  assert.deepEqual(compiled.snapshot(),moved);
} finally {
  compiled.free();
}
const tracked = new wasm.MotionSession({model:rig,limits:[{joint_id:2,min:0}]});
try {
  const blocked=tracked.drive(2,-0.1).result;
  assert.equal(blocked.reached,false);
  assert.equal(blocked.stopped,'joint_limit');
  assert.equal(blocked.blocking_joint,2);
  const path=tracked.driveTrace(2,0.4).result;
  assert.equal(path.result.reached,true);
  assert.ok(path.frames.length>1);
  assert.equal(path.frames.length,path.result.steps);
  assert.deepEqual(path.frames.at(-1).report,tracked.snapshot().result);
  assert.equal(tracked.drive(42,1).ok,false);
  assert.deepEqual(tracked.snapshot().result,path.result.report);
} finally {
  tracked.free();
}

// A universal joint with 30° shaft angle. Four revolute axes meet at zero.
// Keep the smoke test independent of the Python fixtures and the web package.
const cardan = {
  entities: [...rig.entities, { id: 4, geometry: rig.entities[0].geometry }],
  constraints: [{ id: 90, kind: { type: 'fixed', a: 1 } }, ...[
    [1, 2, 1, 0, 0],
    [2, 3, 0, 1, 0],
    [3, 4, 0, 0, 1],
    [1, 4, Math.sqrt(3) / 2, 0.5, 0],
  ].map(([a, b, x, y, z], i) => {
    const line = { origin: zero, direction: { x, y, z } };
    return { id: i + 1, kind: { type: 'revolute', a, b, a_axis: line, b_axis: line } };
  })],
};
for (const side of [-1, 1]) {
  const session = new wasm.MotionSession({ model: cardan });
  try {
    const initial = session.snapshot();
    for (const [joint, signs, kind] of [
      [1, [1.5], 'invalid_json'],
      [1, [128], 'invalid_json'],
      [1, [], 'invalid_model'],
      [1, [0], 'invalid_model'],
      [1, [1, -1], 'invalid_model'],
      [44, [1], 'invalid_model'],
    ]) {
      const rejected = session.selectBranches(joint, signs);
      assert.equal(rejected.ok, false);
      assert.equal(rejected.error.kind, kind);
      assert.deepEqual(session.snapshot(), initial);
    }
    const selection = session.selectBranches(1, [side]);
    assert.equal(selection.ok, true);
    assert.equal(selection.result.reached, true);
    const motion = session.driveTrace(1, Math.PI / 4);
    assert.equal(motion.ok, true);
    const { result, frames } = motion.result;
    assert.equal(result.reached, true);
    assert.ok(frames.length > 1);
    for (const report of [selection.result, ...frames, result]) {
      assert.equal(report.branches.length, 1);
      const branch = report.branches[0];
      assert.equal(branch.kind, 'spherical_4r');
      assert.deepEqual(branch.joints, [1, 2, 3, 4]);
      assert.equal(branch.side, side);
      assert.ok(branch.margin > 0);
    }
    // Orthogonality of the two moving cross axes fixes the output phase
    // modulo pi. The positive branch is the half-turn away from the seed.
    const output = result.phases.find(p => p.constraint_id === 4).value;
    const expected = Math.atan(2 / Math.sqrt(3)) + (side === 1 ? Math.PI : 0);
    assert.ok(Math.abs(output - expected) < 1e-10);
    const late = session.selectBranches(1, [-side]);
    assert.equal(late.ok, false);
    assert.equal(late.error.kind, 'invalid_model');
    assert.deepEqual(session.snapshot().result, result.report);
  } finally {
    session.free();
  }
}
console.log('wasm smoke: ALL PASS');
