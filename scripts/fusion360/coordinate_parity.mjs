// Run after building the release CLI, pkg-web and coordinate_lab.py.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { initSync, MotionSession } from '../../crates/ansatz-wasm/pkg-web/ansatz_wasm.js';

const root=fileURLToPath(new URL('../../',import.meta.url));
const cli=join(root,'target/release',process.platform==='win32'?'ansatz-cli.exe':'ansatz-cli');
const folder=resolve(process.argv[2]||join(root,'local-data/fusion360/lab'));
const page=readFileSync(join(folder,'stage-6.html'),'utf8');
const data=id=>page.match(new RegExp('<script id="'+id+'"[^>]*>(.*?)</script>','s'))[1];
const {examples}=JSON.parse(data('scenes'));
// Test the actual WASM binary embedded in the page.
initSync({module:Buffer.from(data('wasm'),'base64')});
let paths=0,frames=0,stops=0,coordinates=0,branches=0,locked=0;
const degrees=Math.PI/180;
function unwrap(env,label) {
  assert.equal(env.ok,true,label+' '+JSON.stringify(env.error));
  return env.result;
}
function replay(scene,commands,side=null) {
  const input=readFileSync(join(folder,'inputs','coordinate-'+scene.key+'.json'),'utf8');
  assert.deepEqual(scene.input,JSON.parse(input));
  const label=scene.key+(side?' branch '+side:'');
  const args=['track','--trace'];
  if (side) args.push('--branches='+side);
  for (const {id,axis,target} of commands) {
    args.push('--drive',id+(axis?'.'+axis:'')+'='+target);
  }
  const run=spawnSync(cli,args,{input,encoding:'utf8',timeout:30000,maxBuffer:32<<20});
  if (run.error) throw run.error;
  assert.equal(run.status,commands.at(-1).stop?1:0,label+' '+run.stderr);
  const native=run.stdout.trim().split(/\r?\n/).map(line=>JSON.parse(line));
  assert.equal(native.length,commands.length,label);
  const session=new MotionSession(scene.input);
  try {
    const start=unwrap(session.snapshot(),label);
    if (side) {
      const selected=unwrap(session.selectBranches(commands[0].id,[side]),label);
      assert.deepEqual(selected.branches.map(b=>b.side),[side],label);
      branches++;
    } else if (scene.key!=='rccr') {
      const unique=new Set(commands.map(c=>c.id+'.'+c.axis));
      assert.equal(start.dof_remaining,unique.size,label);
      for (const {id,axis} of commands) {
        assert.ok(Math.abs(unwrap(session.coordinateValue(id,axis),label))<1e-8,label);
      }
      coordinates+=unique.size;
    }
    const retained=new Map();
    let previous;
    for (const [i,{id,axis,target,stop}] of commands.entries()) {
      const key=id+(axis?'.'+axis:'');
      const context=label+' '+key+'='+target;
      const path=unwrap(axis?session.driveCoordinateTrace(id,axis,target):
        session.driveTrace(id,target),context);
      assert.deepEqual(path,native[i],context);
      const {result,frames:accepted}=path;
      assert.equal(result.reached,!stop,context);
      assert.equal(result.stopped,stop||null,context);
      assert.deepEqual(unwrap(session.snapshot(),context),result.report,context);
      assert.equal(result.steps,accepted.length,context);
      if (stop) {
        assert.equal(accepted.length,0,context);
        assert.deepEqual(result.report,previous.report,context);
        if (stop==='locked_coordinate') locked++;
        else stops++;
      } else {
        assert.ok(accepted.length>0,context);
        assert.equal(result.applied,target,context);
        assert.deepEqual(result.report,accepted.at(-1).report,context);
      }
      if (axis) {
        if (!stop) retained.set(key,target);
        assert.equal(result.coordinate,axis);
        const invariant=commands.at(-1).stop==='locked_coordinate';
        assert.equal(result.report.dof_remaining,start.dof_remaining-(invariant?0:retained.size),context);
        assert.equal(result.report.coordinates.length,retained.size,context);
        for (const state of result.report.coordinates) {
          const value=retained.get(state.joint_id+'.'+state.coordinate);
          assert.equal(state.target,value,context);
          assert.equal(state.value,unwrap(session.coordinateValue(state.joint_id,state.coordinate),context));
          assert.ok(Math.abs(state.value-value)<1e-7,context);
        }
      }
      for (const entry of [...accepted,result]) {
        assert.equal(entry.report.outcome,'converged',context);
        assert.ok(entry.report.max_residual<1e-7,context);
        if (side) {
          assert.deepEqual(entry.branches.map(b=>[b.kind,b.side]),[['rccr',side]],context);
        } else if (scene.key==='rccr' && commands.at(-1).stop!=='locked_coordinate') {
          assert.deepEqual(entry.branches.map(b=>[b.kind,b.side]),[['rccr',-1]],context);
        }
      }
      paths++;
      frames+=accepted.length;
      previous=result;
    }
  } finally {
    session.free();
  }
}
for (const scene of examples) {
  if (scene.key==='rccr') {
    for (const side of [-1,1]) {
      for (const id of [1,6]) {
        const goals=id===1?[0,90,360,-360,0]:[0,-1,22,35];
        replay(scene,goals.map(value=>({id,target:value*degrees,stop:value===35?'singular':null})),side);
      }
    }
    for (const [id,axis,goals,stop] of [
      [5,'rotation',[0,Math.PI/2,2*Math.PI,-2*Math.PI,0],null],
      [8,'slide',[0,-3.1,1.2,2],'singular'],
      [5,'slide',[0,1],'locked_coordinate'],
      [8,'rotation',[0,degrees*20],'locked_coordinate'],
    ]) {
      replay(scene,goals.map((target,i)=>({id,axis,target,stop:i===goals.length-1?stop:null})));
    }
  } else {
    const commands=[];
    for (const control of scene.controls) {
      for (const [axis,lo,hi] of control.axes) {
        const scale=['slide','u','v'].includes(axis) ? .1:degrees;
        // Leave earlier coordinates set while editing another axis.
        commands.push({id:control.id,axis,target:(hi||lo)*scale});
      }
    }
    replay(scene,commands.concat(commands.toReversed().map(c=>({...c,target:0}))));
  }
}
assert.equal(examples.length,5);
assert.equal(coordinates,22);
assert.equal(branches,4);
assert.equal(stops,3);
assert.equal(locked,2);
console.log('Coordinate CLI/WASM parity passed',{assemblies:examples.length,coordinates,branches,paths,frames,stops,locked});
