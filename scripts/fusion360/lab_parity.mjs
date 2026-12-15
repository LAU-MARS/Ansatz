// Compare complete WASM and CLI results with exactly the same inputs. Use
// JSON serialization to canonicalize the sign of zero before both calls.
import { readFileSync } from 'node:fs';
import { execFileSync, spawnSync } from 'node:child_process';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';
import assert from 'node:assert/strict';
import { initSync, advance, solve, AssemblySession, MotionSession } from '../../crates/ansatz-wasm/pkg-web/ansatz_wasm.js';

const root = fileURLToPath(new URL('../../',import.meta.url));
const cli = join(root,'target/release',process.platform === 'win32' ? 'ansatz-cli.exe' : 'ansatz-cli');
const input = name => json(JSON.parse(readFileSync(join(root,'local-data/fusion360/lab/inputs', name+'.json'),'utf8')));
const json = value => JSON.parse(JSON.stringify(value));
const deg = Math.PI / 180;
initSync({module:readFileSync(join(root,'crates/ansatz-wasm/pkg-web/ansatz_wasm_bg.wasm'))});
function native(args, value) {
  const out = execFileSync(cli,args,{input:JSON.stringify(value),encoding:'utf8',timeout:30000,maxBuffer:8<<20});
  return args[0]==='incremental' ? out.trim().split(/\r?\n/).map(l=>JSON.parse(l)) : [JSON.parse(out)];
}
let frames=0;
function compare(env,expected) {
  assert.equal(env.ok,true,JSON.stringify(env.error));
  assert.deepStrictEqual(json(env.result),json(expected));
  frames++;
  return env.result;
}
for (const [key,id,v] of [['lock',10,0.3],['lock',5,-0.8],['drawer',1,20]]) {
  const model = input(key);
  model.constraints.find(c=>c.id===id).kind.drive=v;
  compare(solve(model), native(['solve'],model)[0]);
}
for (const [key,id,targets] of [
  ['bar',1,[90,0,1,3,16,37,77,90,60,2,0]],
  ['door',2,[0,110,32,-15,90]],
  ['gears',6,[0,179,181,365,540,720,181,0]],
]) {
  const model=input(key);
  if (key==='gears') model.constraints.find(c=>c.id===101).kind.ratio=-0.5;
  const req={model,joint_id:id,phases:[],max_step:key==='bar'?Math.PI/2:Math.PI/9};
  if (key==='door') Object.assign(req,{min:0,max:Math.PI/2});
  for (const value of targets) {
    req.target=value*deg;
    const r=compare(advance(json(req)),native(['advance'],req)[0]);
    assert.equal(r.reached,true);
    model.entities=r.report.entities;
    req.phases=r.phases;
  }
}
for (const [key,ids] of [['engine',[9,11,19,21,109,123]],['grip',[23,18]],['rollers',[6,3,4,35]]]) {
  const req=input(key);
  for (const id of ids) {
    const targets=[0,.1,-.12,-.12,0];
    const session=new AssemblySession(req);
    try {
      compare(session.snapshot(),native(['incremental'],req)[0]);
      const args=targets.flatMap(v=>['--drive',id+'='+v]);
      const reports=native(['incremental',...args],req);
      assert.equal(reports.length,targets.length);
      for (const [i,t] of targets.entries()) compare(session.drive(id,t),reports[i]);
    } finally {
      session.free();
    }
  }
}
const samples = {
  '55627_971fde61':'loop-engine', '56344_3a89f085':'loop-lever',
  '56366_f2495266':'loop-grip', '56433_67c97ec6':'loop-pedal', '60738_365811c2':'loop-bar'
};
const probes=JSON.parse(readFileSync(new URL('loop_cases.json',import.meta.url),'utf8'));
for (const c of probes.filter(c=>c.status!=='passed'||c.sweep)) {
  const req=input(samples[c.id]), id=c.driver;
  const blocked=c.sweep||['limit_exceeded','drive_not_converged'].includes(c.status);
  for (const sign of blocked ? [1,-1] : [1]) {
    const targets=[0,2.5,5,2.5,0].map(t=>t===0?0:t*deg*sign);
    const args=targets.flatMap(v=>['--drive',id+'='+v]);
    const run=spawnSync(cli,['track','--trace',...args],{
      input:JSON.stringify(req),encoding:'utf8',timeout:30000,maxBuffer:16<<20
    });
    const stop=blocked&&sign===1;
    assert.equal(run.status,stop?1:0,run.error?.message||run.stderr);
    const reports=run.stdout.trim().split(/\r?\n/).map(l=>JSON.parse(l));
    assert.equal(reports.length,stop?(c.sweep?3:2):targets.length);
    const session=new MotionSession(req);
    try {
      for (const [i,path] of reports.entries()) {
        const r=compare(session.driveTrace(id,targets[i]),path).result;
        assert.equal(r.reached,!(stop&&i===reports.length-1));
        assert.deepStrictEqual(json(session.snapshot().result),json(r.report));
      }
    } finally {
      session.free();
    }
  }
}
console.log('Fusion CLI/WASM reports matched:',frames);
