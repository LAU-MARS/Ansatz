// Full host parity plus geometry checks independent of the contact implementation.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { initSync, RotarySession } from '../../crates/ansatz-wasm/pkg-web/ansatz_wasm.js';

const url = path => new URL(path, import.meta.url);
const cli = fileURLToPath(url('../../target/release/ansatz-cli' + (process.platform === 'win32' ? '.exe' : '')));
initSync({ module: readFileSync(url('../../crates/ansatz-wasm/pkg-web/ansatz_wasm_bg.wasm')) });
const close = (a, b) => assert.ok(Math.abs(a-b) < 1e-8, `${a} != ${b}`);
const tau = 2*Math.PI;
const fixture = name => JSON.parse(readFileSync(url(name+'.json'),'utf8'));
function native(input,args) {
  const run = spawnSync(cli,['rotary',...args],{
    input:JSON.stringify(input),encoding:'utf8',timeout:30000,maxBuffer:16<<20
  });
  if (run.error) throw run.error;
  assert.ok(run.status === 0 || run.status === 1,run.stderr);
  return run.stdout.trim().split(/\r?\n/).map(s=>JSON.parse(s));
}
function unwrap(result) {
  assert.equal(result.ok,true,JSON.stringify(result.error));
  return result.result;
}

// Check the tooth indexed by each witness on both gears. The local polar
// angle at radius r includes the involute function of the pressure angle.
function flank(gear,pose,tooth,[x,y],[nx,ny]) {
  const {teeth,module,pressure_angle:alpha,thinning} = gear;
  const dx=x-pose.center[0], dy=y-pose.center[1];
  const pitch=teeth*module/2, base=pitch*Math.cos(alpha);
  const r=Math.hypot(dx,dy);
  assert.ok(r<=pitch+module+1e-8 && r>=Math.max(base,pitch-1.25*module)-1e-8);
  close(Math.abs(dx*ny-dy*nx),base);
  const a=Math.acos(base/r);
  const half=(Math.PI*module/2-thinning)/(2*pitch)+Math.tan(alpha)-alpha-Math.tan(a)+a;
  const phase=Math.atan2(dy,dx)-pose.angle-tooth*tau/teeth;
  close(Math.abs(Math.atan2(Math.sin(phase),Math.cos(phase))),half);
}
function audit(input,report) {
  const {poses,contacts}=report;
  assert.equal(report.report.outcome,'converged');
  close(poses[0].angle,report.applied);
  for (const c of contacts) {
    close(Math.hypot(...c.normal),1);
    close(c.gap,0);
    if (c.kind==='flank') {
      const i=(c.pair[0]-1)/2, stage=input.stages[i];
      flank(stage.pinion,poses[i],c.teeth[0],c.point,c.normal);
      flank(stage.wheel,poses[i+1],c.teeth[1],c.point,c.normal);
    }
  }
  if (input.load?.type==='cam') {
    const {cam,max_lift}=input.load;
    const {center:[x,y],angle:q}=poses.at(-2);
    const [a,b]=poses.at(-1).center;
    const distance=Math.hypot(a-x-cam.eccentricity*Math.sin(q),b-y+cam.eccentricity*Math.cos(q));
    assert.ok(distance>=cam.radius+cam.roller_radius-1e-8);
    if (input.load.return_mode==='preloaded') close(distance,cam.radius+cam.roller_radius);
    if (max_lift!=null) assert.ok(poses.at(-1).lift<=max_lift+1e-8);
  }
  if (report.stopped==='locked') {
    const step=tau/input.load.ratchet.teeth;
    const output=poses.at(-2).angle;
    close(output,Math.round(output/step)*step);
    close(poses.at(-1).lift,0);
  }
}

let frames=0;
const free=fixture('cam'), limited=fixture('reducer');
free.load.return_mode='free';
limited.load.max_lift=6;
const sweep=Array.from({length:120},(_,i)=>(i+1)*tau/60);
for (const [input,targets] of [
  [fixture('cam'),[0,Math.PI/3,Math.PI,tau,-18*tau]],
  [free,[1,-2,3*tau,0,Math.PI]],
  [fixture('gears'),[0,0.001,...sweep,2*tau-0.001,-7*tau,0]],
  [fixture('ratchet'),[1.3,-1,1.4,6*tau,0,6*tau+0.01]],
  [fixture('reducer'),[0,0.01,0.021,0.04,...sweep,12*tau,0,-2*tau]],
  [limited,[12*tau,12*tau,11.294,0,-12*tau,0]]
]) {
  const session=new RotarySession(input);
  try {
    assert.deepEqual(unwrap(session.geometry()),native(input,['--geometry'])[0]);
    assert.deepEqual(unwrap(session.snapshot()),native(input,[])[0]);
    const rows=native(input,targets.flatMap(t=>['--target',String(t)]));
    assert.equal(rows.length,targets.length);
    for (const [i,t] of targets.entries()) {
      const r=unwrap(session.drive(t));
      assert.deepEqual(r,rows[i], 'target='+t);
      audit(input,r);
      frames++;
    }
  } finally {session.free();}
}
console.log('Rotary contact passed',frames,'native/WASM comparisons, surface and limit checks.');
