// Check every public drive against the installed npm build AND native release CLI.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { createRequire } from 'node:module'
import { readFileSync, writeFileSync, readdirSync } from 'node:fs'
import { join, resolve } from 'node:path'

const wasm = createRequire(import.meta.url)(resolve(process.env.DSH_ANSATZ_WASM ||
  'target/assembly-tools/node_modules/ansatz-wasm'))
const cli = resolve('target/release/ansatz-cli' + (process.platform === 'win32' ? '.exe' : ''))
const root = resolve('target/assembly-demos/demos')
assert.match(wasm.version(), /^0\.[56]\.0$/)
assert.equal(spawnSync(cli,['--version'],{encoding:'utf8'}).stdout.trim(), 'ansatz-cli ' + wasm.version())
const unwrap = env => {
  if (!env.ok) throw new Error(JSON.stringify(env.error))
  return env.result
}
function check(slug) {
  const dir = join(root, slug)
  const input = readFileSync(join(dir,'tracking.json'),'utf8')
  const demo = JSON.parse(readFileSync(join(dir,'demo.json')))
  const seed = unwrap(wasm.solve(JSON.parse(input).model))
  assert.equal(seed.outcome, 'converged')
  const ids = seed.entities.map(e=>e.id)
  assert.deepEqual(ids, demo.parts.map(p=>p.id))
  let frames = 0, maxResidual = 0
  const results = []
  for (const d of demo.drives) {
    const targets = [d.max, d.min, 0]
    const args = ['track','--trace', ...targets.flatMap(v=>['--drive', d.cli + '=' + v])]
    const out = spawnSync(cli,args,{input,encoding:'utf8',timeout:45000,maxBuffer:64<<20})
    if (out.error) throw out.error
    const native = out.stdout.trim().split(/\r?\n/).filter(Boolean).map(line=>JSON.parse(line))
    if (out.status !== 0) throw new Error(d.cli+' CLI stop '+JSON.stringify(native.at(-1)?.result?.stopped)+' '+out.stderr)
    assert.equal(native.length, targets.length)
    const session = new wasm.MotionSession(JSON.parse(input))
    try {
      const before = unwrap(session.snapshot())
      const moved = new Set()
      let steps = 0
      for (const [k,t] of targets.entries()) {
        const path = unwrap(d.named ? session.driveCoordinateTrace(d.joint_id,d.coordinate,t)
                                    : session.driveTrace(d.joint_id,t))
        assert.deepEqual(path, native[k])
        assert.ok(path.result.reached && Math.abs(path.result.applied-t)<1e-7)
        for (const {report} of path.frames) {
          assert.equal(report.outcome, 'converged')
          assert.ok(Number.isFinite(report.max_residual) && report.max_residual < 1e-6)
          assert.deepEqual(report.entities.map(e=>e.id),ids)
          maxResidual = Math.max(maxResidual, report.max_residual)
          for (const e of report.entities) {
            const {translation:v,rotation:r} = e.geometry.pose
            const delta = Math.hypot(v.x, v.y, v.z, ...r.vector)
            assert.ok(Number.isFinite(delta))
            if (delta > 1e-6) moved.add(e.id)
          }
        }
        steps += path.frames.length
      }
      assert.ok(moved.size > 0 && !moved.has(1))
      const end = unwrap(session.snapshot())
      let returnMm = 0, returnRad = 0
      for (const e of end.entities) {
        const {translation:t,rotation:r} = e.geometry.pose
        returnMm = Math.max(returnMm, Math.hypot(t.x,t.y,t.z))
        returnRad = Math.max(returnRad, Math.abs(2*Math.sin(Math.hypot(...r.vector)/2)))
      }
      results.push({drive:d.cli, targets, steps, moved:[...moved], returnMm, returnRad,
                    dof:before.dof_remaining, drivenDof:end.dof_remaining})
      frames += steps
    } finally {session.free()}
  }
  const evidence = {version:wasm.version(), id:slug, frames, maxResidual, results}
  writeFileSync(join(dir,'validation.json'), JSON.stringify(evidence)+'\n')
  console.log(slug, frames, maxResidual.toExponential(2), 'return mm / rad',
    ...['returnMm','returnRad'].map(k=>Math.max(...results.map(r=>r[k])).toExponential(2)))
}
const list = process.argv.slice(2)
for (const slug of list.length?list:readdirSync(root)) {
  try { check(slug) } catch(e) {console.error(slug, String(e).slice(0,360));process.exitCode=1}
}
