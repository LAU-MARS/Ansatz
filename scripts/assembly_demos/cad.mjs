// Replay .dcprt in a separate dsh-cad worker, check entity bindings and export STEP.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync, mkdirSync, readdirSync } from 'node:fs'
import { resolve, join } from 'node:path'
import { pathToFileURL } from 'node:url'
import { createRequire } from 'node:module'

const lib = resolve(process.env.DSH_CAD_DIR || '../dsh-cad', 'lib')
const mod = p => import(pathToFileURL(join(lib, p)))
const { createModelClient } = await mod('modeling/client.js')
const { isDcPrtDocument } = await mod('feature_script/dc_prt.js')
const { solveModel } = await mod('modeling/ansatz-bridge.js')
const { buildSolverModel, rigid3ToInstance } = await mod('modeling/constraints.js')
const wasmDir = resolve(process.env.DSH_ANSATZ_WASM || 'target/assembly-tools/node_modules/ansatz-wasm')
const wasm = createRequire(import.meta.url)(wasmDir)
assert.match(wasm.version(), /^0\.[56]\.0$/)
const data = resolve('target/assembly-demos/demos')
const scratch = resolve('target/assembly-preview')
mkdirSync(scratch, { recursive: true })
async function check(slug) {
  const dir = join(data, slug)
  const read = name => JSON.parse(readFileSync(join(dir, name), 'utf8'))
  const doc = read(slug + '.dcprt')
  const input = read('tracking.json')
  const demo = read('demo.json')
  assert.ok(isDcPrtDocument(doc))
  const client = createModelClient()
  const run = op => client.run(op)
  try {
    await run({kind:'reset'})
    for (const [index, op] of doc.features.entries()) {
      try { await run(op) } catch (e) {
        throw new Error(slug + ' op ' + index + ' ' + JSON.stringify(op).slice(0,180) + ': ' + e.message)
      }
    }
    const { instances } = await run({kind:'assembly_list'})
    const { meshes } = await run({kind:'tessellate_all'})
    const refs = doc.features.at(-1).model
    assert.equal(instances.length, demo.parts.length)
    assert.equal(meshes.length, demo.parts.length)
    const model = buildSolverModel(refs, instances)
    assert.deepEqual(model, input.model)
    const report = await solveModel(model, {wasmDir})
    assert.equal(report.outcome, 'converged')
    const geometry = []
    for (const m of meshes) {
      const { volume } = await run({kind:'volume',target:m.bodyId})
      assert.ok(volume > 0 && Number.isFinite(volume), m.name)
      assert.ok(m.positions.every(Number.isFinite) && m.indices.length > 0)
      assert.ok(m.indices.every(i => i >= 0 && 3*i+2 < m.positions.length))
      geometry.push({bodyId:m.bodyId,name:m.name,positions:Array.from(m.positions),indices:Array.from(m.indices)})
    }
    const triangles = geometry.reduce((n, m) => n + m.indices.length / 3, 0)
    writeFileSync(join(scratch,slug+'.json'), JSON.stringify(geometry))
    const step = join(dir, slug+'.step')
    const {bytes} = await run({kind:'export_assembly',format:'step'})
    // Strip local build paths if a backend ever adds them to its STEP header.
    const content = Buffer.from(bytes)
    assert.ok(!/([A-Z]:\\|\/Users\/|\/home\/)/i.test(content.subarray(0, 1024).toString('latin1')))
    writeFileSync(step, content)
    const { stepStructure } = await run({kind:'import_step',path:step})
    assert.equal(stepStructure.leaves.length, instances.length, slug + ' STEP leaf count')
    assert.deepEqual(stepStructure.leaves.map(l => l.name).sort(), instances.map(i=>i.name).sort())
    const d = demo.drives[0]
    const session = new wasm.MotionSession(input)
    try {
      const target = (d.max || d.min)*.37
      const move = d.named ? session.driveCoordinate(d.joint_id, d.coordinate, target) :
                             session.drive(d.joint_id, target)
      assert.ok(move.ok && move.result.reached, JSON.stringify(move.error))
      for (const e of move.result.report.entities) {
        const instanceId = demo.parts.find(p=>p.id===e.id).instance
        await run({kind:'assembly_transform',instanceId,...rigid3ToInstance(e.geometry.pose)})
      }
      const changed = await run({kind:'assembly_list'})
      assert.notDeepEqual(changed.instances, instances)
      const roundTrip = buildSolverModel(refs,changed.instances)
      const solved = await solveModel(roundTrip,{wasmDir})
      assert.equal(solved.outcome, 'converged')
    } finally { session.free() }
    const result = {instances:instances.length,triangles,stepLeaves:stepStructure.leaves.length,
                    dof:report.diagnostics.dof_remaining}
    writeFileSync(join(scratch,slug+'.cad-result'), JSON.stringify(result))
    console.log(slug, JSON.stringify(result))
  } finally { client.dispose() }
}
const list = process.argv.slice(2)
for (const id of list.length ? list : readdirSync(data)) {
  try { await check(id) } catch (e) { console.error(id, String(e).slice(0,600)); process.exitCode = 1 }
}
