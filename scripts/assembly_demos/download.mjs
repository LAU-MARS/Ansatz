// Node.js 20+, no dependencies for download. --solve supports ansatz-wasm 0.5.0 and 0.6.0.
import { mkdir, readFile, writeFile, rename, rm } from 'node:fs/promises'
import { join } from 'node:path'
import { createHash, randomUUID } from 'node:crypto'
import { setTimeout as delay } from 'node:timers/promises'

const base = 'https://www.modelscope.cn/datasets/hikane6/ansatz-assembly/resolve/master/'
const args = process.argv.slice(2)
const name = args.find(a => !a.startsWith('--'))
const hash = bytes => createHash('sha256').update(bytes).digest('hex')
async function load(path) {
  for (let attempt = 0; ; attempt++) {
    try {
      const res = await fetch(base + path, {signal:AbortSignal.timeout(60000)})
      if (res.ok) return Buffer.from(await res.arrayBuffer())
      await res.body?.cancel()
      throw Object.assign(new Error(path + ' HTTP ' + res.status), {status:res.status})
    } catch (error) {
      if (attempt >= 3 || (error.status < 500 && ![408,429].includes(error.status))) throw error
      await delay(500 * 2**attempt)
    }
  }
}
const catalog = JSON.parse(await load('index.json'))
if (catalog.schemaVersion !== 1 || catalog.baseUrl !== base) throw new Error('Unexpected index')
if (!name || args.includes('--list')) {
  for (const d of catalog.items) console.log(d.id, d.title, d.parts + ' parts', d.dof + ' DOF')
} else {
  const demo = catalog.items.find(d => d.id === name)
  if (!demo || !/^[a-z0-9-]+$/.test(name)) throw new Error('Unknown demo. Use --list.')
  const dir = join('ansatz-assembly',name)
  await mkdir(dir,{recursive:true})
  const files = {cad:name+'.dcprt',tracking:'tracking.json',metadata:'demo.json'}
  if (args.includes('--step')) files.step = name+'.step'
  if (args.includes('--preview')) files.preview = 'preview.png'
  await Promise.all(Object.entries(files).map(async ([key,file]) => {
    const info = demo.files[key]
    if (info.path !== 'demos/'+name+'/'+file) throw new Error('Unexpected file path')
    const dest = join(dir,file)
    const old = await readFile(dest).catch(e=> { if(e.code!=='ENOENT') throw e })
    if (old && hash(old) === info.sha256) return
    if (old) throw new Error('Different file exists, move it before downloading: '+dest)
    const data = await load(info.path)
    if (data.length !== info.bytes || hash(data) !== info.sha256) throw new Error('Invalid download '+file)
    const temp = dest+'.'+randomUUID()+'.tmp'
    try {
      await writeFile(temp,data,{flag:'wx'})
      await rename(temp,dest)
    } finally {await rm(temp,{force:true})}
  }))
  console.log(join(dir,files.cad))
  if (args.includes('--solve')) {
    const {MotionSession,version} = await import('ansatz-wasm')
    if (!['0.5.0', '0.6.0'].includes(version())) throw new Error('Install ansatz-wasm@0.6.0')
    const input = JSON.parse(await readFile(join(dir,files.tracking)))
    const session = new MotionSession(input)
    try {
      const d = demo.drives[0]
      for (const v of [d.max,d.min,0]) {
        const env = d.named ? session.driveCoordinate(d.joint_id,d.coordinate,v) : session.drive(d.joint_id,v)
        if (!env.ok) throw new Error(env.error.message)
        const {report, reached, applied, stopped} = env.result
        if (!reached || report.outcome !== 'converged') throw new Error(stopped ?? report.outcome)
        console.log(d.cli, applied, d.unit, report.outcome, 'residual', report.max_residual)
      }
    } finally {session.free()}
  }
}
