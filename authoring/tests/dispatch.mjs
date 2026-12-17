// Device routing and policy checks with scripted replies. This tests the
// production transport, not the shaders. No ADMM arithmetic is emulated.
import assert from 'node:assert/strict';
import {setTimeout as wait} from 'node:timers/promises';
import {liveDispatch} from '../../solver/live-dispatch.js';
import {releaseIdleSolvers,solveQP,solveBatch} from '../../solver/solve.js';
import {labels} from '../../solver/hardware.js';
globalThis.location={protocol:'https:'};
const messages=[],workers=new Set(),status=[];
const data={q:[-1],P:[1]};
let respond;
globalThis.Worker=class{
  constructor(){workers.add(this);}
  terminate(){workers.delete(this);}
  postMessage({type,engine,model,options}){
    const phase=type==='probe'?'probe':model.q.length===2?'check':'live';
    const request={phase,engine,worker:this,options};
    messages.push(request);
    const device=respond(request)||{};
    if(device.hang)return;
    const reply=()=>{
      if(!workers.has(this))return;
      if(device.fail){this.onmessage({data:{error:device.fail}});return;}
      const gpu=engine!=='cpu';
      const info={backend:labels[engine],software:false,adapter:engine,
        ...(gpu?{kernel:engine==='webgpu'?'Fused compute':'Transform feedback',readbacks:1,execution:'worker'}:{}),
        ...device};
      const result=type==='probe'?{available:true,...info}:
        {x:phase==='check'?[.75,.5]:[1],converged:true,...info};
      this.onmessage({data:{result}});
    };
    if(device.delay)setTimeout(reply,device.delay);else queueMicrotask(reply);
  }
};
const latest=()=>status.at(-1);
const probes=()=>messages.filter(m=>m.phase==='probe').map(m=>m.engine);
async function until(f){
  const started=performance.now();
  while(!f()){
    if(performance.now()-started>1500)throw Error('Timed out waiting for worker status.');
    await wait(2);
  }
}
async function exercise(fn){
  respond=()=>({});messages.length=0;status.length=0;
  const dispatch=liveDispatch(s=>status.push(s));
  try{await fn(dispatch);}
  finally{dispatch.dispose();releaseIdleSolvers();assert.equal(workers.size,0);}
}
await exercise(async d=>{
  respond=({phase})=>phase==='probe'?{delay:15}:{};
  const selection=d.select();
  assert(!d.solve.available());
  await assert.rejects(d.solve(data),/Checking GPU/);
  await selection;
  assert(d.solve.available());
  assert.deepEqual(probes(),['webgpu']);
  assert.equal(latest().key,'webgpu');
  assert.equal((await d.solve(data)).backend,labels.webgpu);
  assert.deepEqual(messages.map(m=>m.phase),['probe','check','live']);
  assert(messages.every(m=>m.worker===messages[0].worker));
  assert(messages.at(-1).options.realtime);
  assert.equal((await d.select('cpu')).label,'Ipopt WASM');
  assert.equal((await d.solve(data)).backend,labels.cpu);
  assert.throws(()=>d.select('bogus'),RangeError);
});
for(const failure of [{adapter:'llvmpipe'},{software:true},{available:false},{fail:'No API'}]){
  await exercise(async d=>{
    respond=({engine})=>engine==='webgpu'?failure:{};
    await d.select();
    assert.deepEqual(probes(),['webgpu','webgl']);
    assert.equal(latest().key,'webgl');
    respond=()=>failure;
    for(const key of ['webgl','webgpu','auto']){
      await d.select(key);assert.equal(latest().key,null);
      assert(!d.solve.available());
      await assert.rejects(d.solve(data),/GPU unavailable/);
    }
    assert(messages.every(m=>m.engine!=='cpu'));
  });
}
for(const bad of [{x:[1,.75]},{converged:false},{backend:labels.cpu},{readbacks:0},{kernel:''},{software:true}]){
  await exercise(async d=>{
    respond=({phase,engine})=>phase==='check'&&engine==='webgpu'?bad:{};
    await d.select('auto');
    assert.equal(latest().key,'webgl');
  });
}
await exercise(async d=>{
  await d.select();
  respond=({phase})=>phase==='live'?{fail:'P must be symmetric.'}:{};
  await assert.rejects(d.solve(data),/symmetric/);
  assert.equal(latest().key,'webgpu');
  respond=({phase})=>phase==='live'?{fail:'Device lost'}:{};
  await assert.rejects(d.solve(data),/Device lost/);
  await until(()=>latest().key==='webgl');
  await assert.rejects(d.solve(data),/Device lost/);
  assert.equal(latest().key,null);
  assert(messages.every(m=>m.engine!=='cpu'));
});
await exercise(async d=>{
  await d.select();
  respond=()=>({delay:25});
  const s=new AbortController();
  const pending=d.solve(data,{signal:s.signal});
  s.abort(new DOMException('Budget ended','TimeoutError'));
  assert(!d.solve.available());
  await assert.rejects(pending,{name:'TimeoutError'});
  assert(d.solve.available());
  await d.solve(data);
  assert(messages.every(m=>m.worker===messages[0].worker));
  const old=d.solve(data);
  const next=d.select('webgl');
  await assert.rejects(old,{name:'AbortError'});
  await next;
  assert.equal(latest().key,'webgl');
  d.dispose();await assert.rejects(d.solve(data),{name:'AbortError'});
});
await exercise(async d=>{
  respond=()=>({hang:true});
  const pending=d.select();
  respond=()=>({});
  await d.select('webgl');await pending;
  assert.equal(latest().key,'webgl');
});
await assert.rejects(solveQP(data,{engine:'bogus'}));
assert.throws(()=>solveBatch([data],{engine:'bogus'}));
console.log('GPU routing passed. Probe, known solution, readbacks, software rejection, stale results, failover, worker reuse and explicit Ipopt.');

// Synthetic timing under load shrinks the GPU subproblem and reduces
// its iteration cap. The nonlinear planner keeps its full horizon.
{
  const {configuration,continuous}=await import('../../pendulum/continuous.js');
  const config=configuration(1);
  let ms=0;
  const caps=[],sizes=[];
  const sample=async (qp,opts)=>{
    caps.push(opts.maxIterations);
    sizes.push(qp.q.length);
    ms+=.8*1000*config.c.dt;
    return {backend:labels.webgl,kernel:'Transform feedback',iterations:opts.maxIterations,
      readbacks:1,x:new Float64Array(qp.q.length),converged:false};
  };
  sample.isGPU=()=>true;
  const ctrl=continuous(config,sample,{initial:'up',wall:false,now:()=>ms});
  for(let i=0;i<7;i++){
    await ctrl.control();
    assert.equal(ctrl.status.forecast.controls.length,config.c.N);
    ctrl.finish();
  }
  assert.equal(caps[0],64);assert.equal(caps.at(-1),16);
  assert(sizes.at(-1)<sizes[0]);
  assert.equal(ctrl.status.gpuSolves,7);assert.equal(ctrl.status.gpuReadbacks,7);
  config.lookahead=22;
  await ctrl.control();
  assert.equal(caps.at(-1),64);assert.equal(sizes.at(-1),22);
  ctrl.finish();ctrl.dispose();
  console.log('Adaptive GPU cap and readback accounting passed.');
}
