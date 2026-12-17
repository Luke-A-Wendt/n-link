// Ipopt WASM in a Node test worker. This is a reproducible local diagnostic,
// Timings depend on the local machine. Use --clean for a strict, matched
// trajectory. Default runs report real noisy outcomes and safe stops, so
// a failed long-chain capture cannot be mistaken for a complete run.
import {Worker,isMainThread,parentPort} from 'node:worker_threads';
import {readFileSync} from 'node:fs';
import assert from 'node:assert/strict';
import {preset,audit} from '../../pendulum/config.js';
import {seedPlan,problem,optimize,metrics} from '../../pendulum/control-model.js';
import {mpc} from '../../pendulum/feedback.js';
if(!isMainThread){
  globalThis.self={postMessage:(data,transfer)=>parentPort.postMessage(data,transfer)};
  const {installNodeWorker}=await import('./engine.mjs');
  await installNodeWorker();
  parentPort.on('message',data=>self.onmessage({data}));
}else{
  const worker=new Worker(new URL(import.meta.url));
  const solve=(model,options)=>new Promise((resolve,reject)=>{
    worker.on('message',({result,error})=>{
      if(!result&&!error)return;
      worker.removeAllListeners('message');worker.removeAllListeners('error');
      if(error)reject(Error(error));else resolve(result);
    });
    worker.once('error',reject);
    worker.postMessage({type:'solve',model,options,engine:'cpu'});
  });
  const fmt=x=>+x.toFixed(5);
  const clean=process.argv.includes('--clean');
  const ideal=clean?{mass:1,length:1,drag:0,positionNoise:0,orientationNoise:0,stateNoise:0,angleNoise:0,
    cartSensor:0,angleSensor:0,speedSensor:0,rateSensor:0,inputNoise:0}:{};
  try{
    for(let n=1;n<=7;n++){
      const guide=JSON.parse(readFileSync(new URL('../../pendulum/guides/'+n+'.json',import.meta.url)));
      const c=problem({...preset(n,guide),...ideal,engine:'cpu'},guide),p=seedPlan(c);
      const plan=await optimize(c,p,c.outer,{solve});
      const verified=audit(c,plan.best);
      assert(verified.pass);
      assert(plan.history.every((v,i)=>i===0||v<plan.history[i-1]));
      const kick=process.argv.includes('--kick')?c.kick:0;
      const trial=await mpc(c,plan.best,{solve,kick:({t})=>t===49?kick:0});
      const rows=trial.updates.slice(1),times=rows.map(a=>a.ms).sort((a,b)=>a-b);
      assert(rows.length>0&&rows.every(e=>e.attempts.length>0&&e.attempts.every(a=>a.backend==='Ipopt WASM')));
      const {closed,updates,stopped}=trial;
      assert.equal(updates.length,closed.controls.length);
      assert.equal(closed.states.length,updates.length+1);
      assert(closed.states.every(x=>x.every(Number.isFinite)));
      const complete=!stopped&&updates.length===c.steps;
      for(const e of updates){
        assert(e.w.every(Number.isFinite));
        assert.equal(e.eta!==0,!clean);
        if(e.t)assert.equal(e.measurement.some((x,i)=>x!==closed.states[e.t][i]),!clean);
        assert.equal(e.w.some((x,i)=>x!==(i===c.d?e.kick:0)),!clean);
      }
      if(stopped){
        assert.match(stopped,/^No feasible replan|^A state exceeded a limit|^Replan stopped/);
        if(closed.violations){
          assert.equal(closed.violations,1);
          assert.equal(closed.firstViolation,closed.controls.length);
        }else assert(updates.length<c.steps);
      }else assert(complete);

      const stats=metrics(c,trial.closed,plan.best),base=metrics(c,trial.replay,plan.best);
      assert(stats.force<=c.force+1e-8&&stats.slew<=c.slew+1e-8);
      const balanced=complete&&closed.states.at(-1).slice(1,c.d).every(a=>Math.abs(a-Math.PI/2)<=Math.PI/90);
      console.log(JSON.stringify({links:n,kick,profile:clean?'matched':'preset',complete,balanced,stopped,openConverged:plan.attempts.filter(a=>a.converged).length,
        nominalAngle:fmt(verified.stats.maxAngle),maxSpeed:fmt(verified.stats.speed),rmsForce:fmt(verified.stats.rmsForce),
        replans:times.length,p95:fmt(times[Math.ceil(.95*times.length)-1]),max:fmt(times.at(-1)),late:rows.filter(x=>x.missed).length,
        innerPass:rows.filter(e=>e.attempts.at(-1).converged).length,accepted:rows.filter(e=>e.history.length>1).length,
        rms:fmt(stats.rms),fixed:fmt(base.rms),end:complete?fmt(stats.end):null,violations:trial.closed.violations}));
      if(clean&&!kick){
        assert(complete,stopped);
        assert.equal(times.length,c.steps-1);
        assert.equal(closed.violations,0);
        assert(balanced&&stats.end<=2);
      }
    }
  }finally{await worker.terminate();}
}
