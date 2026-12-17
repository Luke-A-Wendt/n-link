// Paced wall-clock diagnostic, explicitly choosing Ipopt WASM in Node.
// --feedback checks local nonlinear MPC when no GPU is present.
// --cold delays each worker startup by 105 ms. The clock starts at selection.
// Pass a link count as the argument. No DOM, paint or GPU performance is inferred.
import assert from 'node:assert/strict';
import {Worker as Thread,isMainThread,parentPort,workerData} from 'node:worker_threads';
import {setTimeout as wait} from 'node:timers/promises';
import {configuration,continuous,tilt} from '../../pendulum/continuous.js';
import {liveDispatch} from '../../solver/live-dispatch.js';
import {releaseIdleSolvers} from '../../solver/solve.js';
if(!isMainThread){
  globalThis.self={postMessage:(data,transfer)=>parentPort.postMessage(data,transfer)};
  if(process.argv.includes('--cold'))await wait(105);
  const {installNodeWorker}=await import('./engine.mjs');
  await installNodeWorker(workerData);
  parentPort.on('message',data=>self.onmessage({data}));
}else{
  globalThis.location=new URL('https://test.invalid/');
  globalThis.Worker=class{
    constructor(url){
      this.w=new Thread(new URL(import.meta.url),{workerData:url.href,argv:process.argv.slice(2)});
      this.w.on('message',data=>this.onmessage?.({data}));
      this.w.on('error',error=>this.onerror?.(error));
    }
    postMessage(data){this.w.postMessage(data)}
    terminate(){this.onmessage=this.onerror=null;void this.w.terminate()}
  };
  const n=Number(process.argv.slice(2).find(arg=>!arg.startsWith('--'))??2);
  assert(Number.isInteger(n)&&n>=1&&n<=7,'Pass a link count of 1 through 7');
  const o=configuration(n);
  const {c}=o,period=c.dt*1000,times=[];
  const dispatcher=liveDispatch();
  const feedback=process.argv.includes('--feedback');
  if(!feedback)o.c.engine='cpu';
  let readyMs;
  const controller=continuous(o,dispatcher.solve,{onReport:r=>times.push(r.ms)});
  const r=controller.status;
  let atHit;const start=performance.now(),ticks=Math.round(21/c.dt);
  try{
    const selection=dispatcher.select(feedback?'auto':'cpu').then(s=>{
      readyMs=performance.now()-start;
      return s;
    });
    for(let i=0;i<ticks;i++){
      void controller.control();
      assert.equal(r.plans,i+1);
      assert.deepEqual(r.forecast.states[0],r.estimate);
      assert.equal(r.forecast.controls[0],r.request);
      if(i===Math.round(16/c.dt)){
        atHit=r.mode;
        controller.tap({target:'tip',jx:.19},.014);
      }
      await wait(Math.max(0,start+(i+1)*period-performance.now()));
      if(process.argv.includes('--details')&&i%20===19)console.log(i, r.mode, r.solves,r.late, r.H,r.ms?.toFixed(2));
      controller.finish();
    }
    const t=performance.now()-start;
    const engine=(await selection).label;
    const sorted=times.slice().sort((a,b)=>a-b);
    const result={links:n,atHit,wallSeconds:+(t/1000).toFixed(2),engine,readyMs:+readyMs.toFixed(2),ticks,plans:r.plans,solves:r.solves,idleTicks:r.idleTicks,
      p95:sorted.length?+sorted[Math.ceil(.95*sorted.length)-1].toFixed(2):null,budget:period,
      late:r.late,errors:r.failures,mode:r.mode,finalErrorDeg:+tilt(c,r.x).toFixed(3)};
    console.log(result);
    if(feedback){
      assert.equal(engine,'GPU unavailable');
      assert.equal(r.attempts,0);
      assert.equal(r.solves,0);
      assert.equal(r.timings.length,0);
      assert.equal(r.idleTicks,ticks);
    }else{
      assert.equal(engine,'Ipopt WASM');
      assert(r.solves>0);
      assert.equal(r.solver.backend,engine);
    }
    assert.equal(r.attempts+r.idleTicks,ticks);
    assert.equal(r.gpuSolves,0);
    assert.equal(r.gpuIterations,0);
    assert.equal(r.gpuReadbacks,0);
    assert(r.impacts===1&&r.x.every(Number.isFinite));
    assert.equal(r.failures,0);
  }finally{controller.dispose();dispatcher.dispose();releaseIdleSolvers()}
}
