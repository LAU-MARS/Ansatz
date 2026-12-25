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
const wasm = require(process.env.ANSATZ_WASM_DIR
  ? path.resolve(process.env.ANSATZ_WASM_DIR)
  : path.join(here, '..', 'pkg-node', 'ansatz_wasm.js'));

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

const version = readFileSync(path.join(here, '../../../Cargo.toml'), 'utf8')
  .match(/^version\s*=\s*"([^"]+)"/m)?.[1];
assert.equal(wasm.version(), version, 'Rebuild ansatz-wasm or check ANSATZ_WASM_DIR');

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
// A zero-thickness surface crosses a second sheet between two clear poses.
{
  const input = {model: {entities:rig.entities.slice(0,2), constraints:[rig.constraints[0],
    {id:2,kind:{type:'prismatic',a:1,b:2,a_axis:axis,b_axis:axis}}]}};
  const sheet = (entity,z) => ({entity,positions:[0,0,z, 1,0,z, 0,1,z],indices:[0,1,2]});
  const guard = {meshes:[sheet(1,.41), sheet(2,0)], clearance:.01};
  for (const bad of [{...guard, typo:true}, {...guard, meshes:[sheet(1,0),sheet(2,0)]}]) {
    assert.throws(() => new wasm.MeshMotionSession(input,bad), e => e.ok===false);
  }
  const session = new wasm.MeshMotionSession(input,guard);
  try {
    const {motion,contact,stats} = session.drive(2,null,1).result;
    assert.equal(motion.stopped,'collision');
    assert.deepEqual(contact.pair,[1,2]);
    assert.ok(Math.abs(motion.applied-.4)<1e-7 && stats.triangle_tests>0);
    assert.deepEqual(session.snapshot().result,motion.report);
    assert.equal(session.drive(2,'bad',0).ok,false);
    assert.equal(session.drive(2,null,0).result.motion.reached,true);
  } finally {
    session.free();
  }
}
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
const cylinder = { entities: rig.entities.slice(0, 2), constraints: [rig.constraints[0],
  { id: 2, kind: { type: 'cylindrical', a: 1, b: 2, a_axis: axis, b_axis: axis } }] };
for (const Session of [wasm.AssemblySession, wasm.MotionSession]) {
  const s = new Session({ model: cylinder });
  try {
    assert.equal(s.coordinateValue(2, 'slide').result, 0);
    const command = s.driveCoordinate(2, 'slide', 3);
    assert.equal(command.ok, true);
    assert.equal(s.coordinateValue(2, 'slide').result, 3);
    const previous = s.snapshot();
    assert.equal(previous.result.dof_remaining, 1);
    assert.equal(s.driveCoordinate(2, 'rx', 1).ok, false);
    assert.equal(s.driveCoordinate(2, 'bad', 1).ok, false);
    assert.deepEqual(s.snapshot(), previous);
    if (Session === wasm.MotionSession) {
      const path = s.driveCoordinateTrace(2, 'rotation', Math.PI * 2 + 0.1);
      assert.equal(path.result.result.reached, true);
      assert.ok(path.result.frames.length > 72);
      assert.ok(Math.abs(s.coordinateValue(2, 'rotation').result - Math.PI * 2 - 0.1) < 1e-9);
      assert.equal(s.snapshot().result.dof_remaining, 0);
      assert.equal(s.coordinateValue(2, 'slide').result, 3);
    }
  } finally {
    s.free();
  }
}
{
  const session = new wasm.MotionSession({ model: cylinder, limits: [
    { joint_id: 2, coordinate: 'slide', min: 0, max: 0 },
    { joint_id: 2, coordinate: 'rotation', max: 0.1 },
  ] });
  try {
    const pose = session.snapshot().result;
    assert.equal(pose.dof_remaining, 2);
    assert.equal(pose.dof_with_locks, 1);
    const step = session.driveCoordinateTrace(2, 'rotation', 0.3).result.result;
    assert.equal(step.stopped, 'joint_limit');
    assert.equal(step.blocking_coordinate, 'rotation');
    assert.equal(step.report.dof_with_locks, 0);
    assert.equal(step.applied, 0.1);
  } finally {
    session.free();
  }
}
{
  const screw = { ...cylinder, constraints: [cylinder.constraints[0],
    { id: 2, kind: { ...cylinder.constraints[1].kind, type: 'helical', lead: 0.15 } }] };
  const session = new wasm.MotionSession({ model: screw, limits: [
    { joint_id: 2, coordinate: 'slide', min: 0, max: 0.45 },
  ] });
  try {
    assert.equal(session.snapshot().result.dof_remaining, 1);
    const turn = session.driveCoordinate(2, 'rotation', 4 * Math.PI);
    assert.equal(turn.result.reached, true);
    assert.ok(Math.abs(session.coordinateValue(2, 'slide').result - 0.3) < 1e-9);
    const feed = session.driveCoordinate(2, 'slide', 0.075);
    assert.equal(feed.result.report.coordinates.length, 1);
    assert.equal(feed.result.report.dof_remaining, 0);
    assert.ok(Math.abs(session.coordinateValue(2, 'rotation').result - Math.PI) < 1e-9);
    const limit = session.driveCoordinate(2, 'rotation', 8 * Math.PI).result;
    assert.equal(limit.stopped, 'joint_limit');
    assert.equal(limit.blocking_coordinate, 'slide');
    assert.ok(Math.abs(limit.applied - 6 * Math.PI) < 1e-9);
    assert.ok(Math.abs(limit.report.joints[0].value - limit.applied) < 1e-9);
  } finally {
    session.free();
  }
}
// Same grounded screw and welded pad as ansatz-collision/tests/guard.rs.
// The end pose would be clear on the far side of the workpiece.
{
  const y = { origin: zero, direction: { ...zero, y: 2 } };
  const model = { entities: [...rig.entities.slice(0, 2), { ...rig.entities[2], id: 4 }],
    constraints: [rig.constraints[0], { id: 2, kind: {
      type: 'helical', a: 1, b: 2, a_axis: y, b_axis: y, lead: 0.25,
    } }] };
  const session = new wasm.MotionSession({ model, welds: [[2,4]],
    limits: [{ joint_id: 2, coordinate: 'slide', min: -2, max: 2 }] });
  const guard = { moving: 4, obstacle: 5, radius: 0.75, length: 0.25, front: 0,
    center: [0,0,0], half_extents: [1,0.5,1] };
  try {
    assert.equal(session.driveCoordinate(2, 'slide', 1.5).result.reached, true);
    const { motion, contact } = session.driveCoordinateGuarded(2, 'rotation', -12*Math.PI, guard).result;
    assert.equal(motion.stopped, 'collision');
    assert.equal(motion.reached, false);
    assert.equal(motion.applied, 4*Math.PI);
    assert.deepEqual(contact, { moving: 4, obstacle: 5, toi: 1/3, point: [0.75,0.5,0], normal: [0,1,0] });
    const retry = session.driveCoordinateGuarded(2, 'slide', -1, guard).result;
    assert.equal(retry.contact.toi, 0);
    assert.equal(retry.motion.applied, 0.5);
    const before = session.snapshot();
    assert.equal(session.driveCoordinateGuarded(2, 'slide', 0, { ...guard, typo: 1 }).ok, false);
    assert.deepEqual(session.snapshot(), before);
    assert.equal(session.driveCoordinateGuarded(2, 'slide', 1.5, guard).result.contact, null);
  } finally {
    session.free();
  }
}
// The driver pushes a free follower up to a stop, then leaves it there.
{
  const input = JSON.parse(readFileSync(new URL('../../../scripts/contact_lab/push.json', import.meta.url), 'utf8'));
  for (const bad of [
    { ...input, exclusions: [] },
    { ...input, assembly: { ...input.assembly, limit: [] } },
    { ...input, boxes: input.boxes.map(box => ({ ...box, extent: 1 })) },
  ]) {
    assert.throws(() => new wasm.ContactSession(bad),
      e => e.ok === false && e.error.kind === 'invalid_json' && e.error.message.includes('unknown field'));
  }
  for (const invalid of [
    { ...input, driver: 999 },
    { ...input, assembly: { ...input.assembly, limits: [{ joint_id: 11, max: Infinity }] } },
  ]) {
    assert.throws(() => new wasm.ContactSession(invalid),
      e => e.ok === false && e.error.kind === 'invalid_model');
  }
  const session = new wasm.ContactSession(input);
  const follower = r => r.report.joints.find(j => j.constraint_id === 11).value;
  try {
    const initial = session.snapshot();
    assert.equal(initial.ok, true);
    assert.equal(initial.result.applied, 0);
    const push = session.drive(4);
    assert.equal(push.ok, true);
    assert.equal(push.result.reached, true);
    assert.deepEqual(push.result.events, [{ pair: [2, 3], at: 2, kind: 'engage' }]);
    assert.equal(follower(push.result), 6);
    const stop = session.drive(20);
    assert.equal(stop.ok, true);
    assert.equal(stop.result.reached, false);
    assert.equal(stop.result.stopped, 'blocked');
    assert.deepEqual(stop.result.blocking_pair, [3, 4]);
    assert.equal(stop.result.applied, 7);
    assert.equal(follower(stop.result), 9);
    const before = session.snapshot();
    assert.equal(session.drive(NaN).error.kind, 'invalid_model');
    assert.deepEqual(session.snapshot(), before);
    const retreat = session.drive(-1);
    assert.equal(retreat.result.reached, true);
    assert.equal(retreat.result.applied, -1);
    assert.deepEqual(retreat.result.events, [{ pair: [2, 3], at: 7, kind: 'release' }]);
    assert.equal(follower(retreat.result), follower(stop.result));
  } finally {
    session.free();
  }
}
// Terminal cam travel applies to the entire gear chain, including long drives.
{
  const load = name => JSON.parse(readFileSync(new URL('../../../scripts/rotary_lab/' + name + '.json', import.meta.url), 'utf8'));
  const input = load('reducer');
  for (const bad of [
    { ...input, driver: 1 },
    { ...input, load: { ...input.load, limit: 2 } },
  ]) {
    assert.throws(() => new wasm.RotarySession(bad), e => !e.ok && e.error.kind === 'invalid_json');
  }
  assert.throws(() => new wasm.RotarySession({ ...input, load: { ...input.load, max_lift: Infinity } }),
    e => !e.ok && e.error.kind === 'invalid_model');
  input.load.max_lift = 6;
  const train = new wasm.RotarySession(input);
  try {
    assert.equal(train.geometry().result.parts.length, 6);
    const r = train.drive(24 * Math.PI).result;
    assert.equal(r.stopped, 'joint_limit');
    assert.deepEqual(r.blocking_pair, [5, 6]);
    assert.ok(Math.abs(r.poses.at(-1).lift - 6) < 1e-9);
    const before = train.snapshot();
    assert.equal(train.drive(NaN).error.kind, 'invalid_model');
    assert.deepEqual(train.snapshot(), before);
    assert.ok(train.drive(r.applied - 0.001).result.reached);
    assert.ok(train.drive(0).result.reached);
  } finally {
    train.free();
  }
}
// A shaft can pass through a housing only when the host supplies that evidence.
{
  const housing = { id: 1, min: [0, 0, 0], max: [10, 10, 5], fixed: true };
  const shaft = { id: 2, min: [4, 4, -1], max: [6, 6, 6], directions: [{ axis: [0, 0, -1] }] };
  const cap = { id: 3, min: [4, 4, 6], max: [6, 6, 7], directions: [{ axis: [0, 0, 1] }] };
  const input = { parts: [shaft, cap, housing], clearance: 0.5 };
  const partial = wasm.plan(input);
  assert.equal(partial.ok, true);
  assert.equal(partial.result.complete, false);
  assert.deepEqual(partial.result.steps.map(s => s.id), [3]);
  assert.deepEqual(partial.result.blocked, [{
    id: 2, after: [], directions: [{ axis: [0, 0, -1], source: 'swept_aabb', blockers: [1] }],
  }]);
  shaft.directions[0].blockers = [];
  const success = wasm.plan(input);
  assert.equal(success.ok, true);
  assert.equal(success.result.complete, true);
  assert.deepEqual(success.result.steps.map(s => s.source), ['swept_aabb', 'host']);
  assert.equal(hexOf(success.result.steps[1].offset[2]), '0xC01E000000000000'); // -7.5
  assert.deepEqual(success.result.blocked, []);
  const invalid = wasm.plan({ ...input, clearance: -1 });
  assert.equal(invalid.ok, false);
  assert.equal(invalid.error.kind, 'invalid_model');
  assert.equal(wasm.plan({ parts: 'not an array' }).error.kind, 'invalid_json');
}

// The solver drives a cylinder, then releasing the joint enables free travel.
{
  const drive = { action: 'drive', joint_id: 2, coordinate: 'slide', target: 1, duration_ms: 200 };
  const release = { action: 'release', constraints: [2] };
  const translate = { action: 'translate', id: 2, offset: [0, 0, 3], duration_ms: 300 };
  const blocked = wasm.sequence({ model: cylinder, steps: [drive, translate] });
  assert.equal(blocked.ok, true);
  assert.equal(blocked.result.complete, false);
  assert.equal(blocked.result.segments.length, 1);
  assert.equal(blocked.result.blocked.step, 1);
  assert.deepEqual(blocked.result.blocked.constraints, [2]);
  const limited = wasm.sequence({
    model: cylinder, steps: [drive, release], limits: [{ joint_id: 2, coordinate: 'slide', max: 0.5 }],
  });
  assert.equal(limited.ok, true);
  assert.equal(limited.result.complete, false);
  assert.equal(limited.result.blocked.stopped, 'joint_limit');
  assert.equal(limited.result.blocked.blocking_joint, 2);
  assert.deepEqual(limited.result.segments, []);
  assert.deepEqual(limited.result.final_poses.find(p => p.id === 2).translation, [0, 0, 0]);
  const success = wasm.sequence({ model: cylinder, steps: [drive, release, translate] });
  assert.equal(success.ok, true);
  assert.equal(success.result.complete, true);
  assert.equal(success.result.blocked, null);
  const [driven, released, moved] = success.result.segments;
  assert.ok(driven.frames.length >= 2);
  assert.ok(driven.max_residual !== null && driven.max_residual <= 1e-9);
  assert.deepEqual(released.frames, []);
  assert.equal(moved.max_residual, null);
  assert.equal(moved.frames[0].t, 0);
  assert.equal(moved.frames.at(-1).t, 1);
  const pose = success.result.final_poses.find(p => p.id === 2);
  assert.equal(hexOf(pose.translation[2]), '0x4010000000000000'); // 4
  assert.deepEqual(moved.frames.at(-1).poses, [pose]);
  const invalid = wasm.sequence({ model: cylinder, steps: [{ ...drive, duration_ms: 0 }] });
  assert.equal(invalid.ok, false);
  assert.equal(invalid.error.kind, 'invalid_model');
  assert.equal(wasm.sequence({ model: cylinder, steps: [{ action: 'fly' }] }).error.kind, 'invalid_json');
}
console.log('wasm smoke: ALL PASS');
