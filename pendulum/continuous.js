// Live MPC. Local iterations plan from the current observation, then the
// selected worker refines the remaining controls during the held interval.
import {defaults} from './control-model.js';
import {swingPlanner} from './swing.js';
import {advance} from './contact.js';
import {makePlant,impulseNode} from './plant.js';
import {instruments} from './instruments.js';
import {noiseProfile} from './estimator.js';
const tau=2*Math.PI, rad=Math.PI/180, norm=x=>Math.max(0,...x.map(Math.abs));
const clamp=(v,a,b)=>Math.min(b,Math.max(v,a));
const turn=v=>v-tau*Math.round(v/tau);
export const tilt=(c,x)=>norm(x.slice(1,c.d).map(v=>turn(v-Math.PI/2)))/rad;
const rms=x=>Math.sqrt(x.reduce((s,v)=>s+v*v,0)/x.length);
const diff=(x,y)=>x.map((v,j)=>v-y[j]);
function random(seed){
 let u=seed>>>0;
 const one=()=>((u=(Math.imul(1664525,u)+1013904223)>>>0)+.5)/4294967296;
 return ()=>Math.sqrt(-2*Math.log(one()))*Math.cos(tau*one());
}
export function configuration(n,rate=10){
 if(![10,20].includes(rate))throw RangeError('Select a 10 or 20 Hz controller.');
 const plant=makePlant(n),d=n+1,dt=1/rate;
 const N=rate===10?[0,36,36,36,38,38,45,50][n]:[0,34,44,54,64,80,90,100][n];
 const c={...defaults,links:n,plant,d,size:2*d,dt,N,seconds:N*dt,samples:N+1,
   initial:[0,...Array(n).fill(-Math.PI/2),...Array(d).fill(0)],
   rail:2.1+.45*n,speed:3+.75*n,spin:6+.95*n,force:22*n+5,slew:130*n,tolerance:.0005};
 return {c,levels:{...noiseProfile(c),observer:false},plant:{massScale:c.mass,lengthScale:c.length,drag:c.drag},
         lookahead:0,iterations:64};
}
export function continuous(settings,solve,{onReport=()=>{},now=()=>performance.now(),wall=true,initial='down'}={}){
 const {c,levels}=settings;
 const {N,d,dt:h,links:n}=c,period=1000*h;
 const filter=instruments(c),planner=swingPlanner(c);
 const noise=random(c.seed),sense=random(c.seed^0xa7c8d1e5);
 const target=[0,...Array(n).fill(Math.PI/2),...Array(d).fill(0)];
 let x=(initial==='up'?target:c.initial).slice();
 let actual,bodyKey,estimated=c.plant,last=null,previousForce=0,degraded=0,ready=null;
 let generation=0,interval=null,job=null;
 const r={x,estimate:x.slice(),measurement:x.slice(0,levels.observer?d:2*d),observer:levels.observer,parameters:[1,1,0],force:0,request:0,tick:0,plans:0,
  mode:'Swing-up',solves:0,accepted:0,misses:0,failures:0,late:0,contacts:0,attempts:0,held:0,
  impacts:0,gpuSolves:0,gpuIterations:0,gpuReadbacks:0,idleTicks:0,saturation:0,overLimit:0,solver:null,H:22,backend:'Starting',forecast:null,series:[],timings:[]};
 filter.reset(x);
 function plant(){
   const v=settings.plant, key=[v.massScale,v.lengthScale,v.drag].join(',');
   if(key!==bodyKey){actual=makePlant(n,v);bodyKey=key;}
   return actual;
 }
 function limit(f,prev=previousForce){return clamp(f,Math.max(-c.force,prev-c.slew*h),Math.min(c.force,prev+c.slew*h));}
 function report(ms,error=null,attempt=null){
   r.timings.push({tick:r.tick,ms,late:ms>period||error==='timeout',error,iterations:attempt?.inner,backend:attempt?.backend,alpha:attempt?.alpha});
   if(r.timings.length>240)r.timings.shift();
   if(error==='timeout'||ms>period)r.late++;
   if(error&&error!=='timeout')r.failures++;
   if(attempt?.kernel&&attempt.readbacks&&(!wall||ms<=period)){
     r.gpuSolves++;r.gpuIterations+=attempt.inner;r.gpuReadbacks+=attempt.readbacks;
   }
   if(attempt){r.backend=attempt.backend;r.solver=attempt;r.solves++;if(attempt.alpha)r.accepted++;}
   r.ms=ms;r.error=error;
   onReport(r);
 }
 function cancel(expired=false){
   generation++;
   if(!job)return;
   const j=job;job=null;
   clearTimeout(j.timeout);
   j.abort.abort(new DOMException(expired?'Replan deadline':'Controller changed',expired?'TimeoutError':'AbortError'));
   if(expired){r.misses++;report(now()-j.start,'timeout');}
 }
 function replan(base,start){
   const baseH=h<.1?26:22;
   const recent=r.timings.slice(-6);
   if(recent.length>=4&&recent.filter(v=>v.ms>period*.70).length>=3)degraded=12;
   const H=Math.min(N-1,settings.lookahead||(degraded>0?Math.floor(baseH*.6):baseH));
   // On slow graphics drivers, fewer shader launches and a single
   // synchronization point matter as much as a smaller horizon.
   const limitGPU=degraded>0&&!settings.lookahead&&solve.isGPU?.();
   r.cap=limitGPU?Math.min(16,settings.iterations):settings.iterations;
   if(degraded>0)degraded--;
   r.H=H;
   ready=r.forecast=base;
   r.planningMs=now()-start;
   if(solve.available&&!solve.available()){
     r.idleTicks++;r.ms=null;r.error=null;
     return Promise.resolve();
   }
   const id=++generation,abort=new AbortController(),signal=abort.signal;
   const timeout=wall?setTimeout(()=>{if(generation===id&&job)cancel(true);},Math.max(0,period-(now()-start))):null;
   job={start,abort,timeout};r.attempts++;
   return (async()=>{
     const {qp,refine}=planner.prepare(estimated,base,H,previousForce);
     const result=await solve(qp,{engine:c.engine,maxIterations:r.cap,tolerance:c.tolerance,
       rho:c.rho,signal,deadlineMs:Math.max(1,period-(now()-start))});
     if(id!==generation)return;
     const next=(!wall||now()-start<period)?refine(result.x):base;
     const ms=now()-start,valid=!wall||ms<=period;
     if(valid)ready=r.forecast=next;
     else r.misses++;
     report(ms,null,{backend:result.backend,kernel:result.kernel,execution:result.execution,
       readbacks:result.readbacks,adapter:result.adapter,software:result.software,inner:result.iterations,
       converged:result.converged,primal:result.primalResidual,dual:result.dualResidual,
       alpha:valid&&next!==base?next.alpha:0});
   })().catch(error=>{
     if(id!==generation)return;
     const msg=error.name==='TimeoutError'?'timeout':String(error.message??error);
     if(msg==='timeout')r.misses++;
     report(now()-start,msg);
   }).finally(()=>{clearTimeout(timeout);if(id===generation)job=null;});
 }

 function control(){
   if(interval)throw Error('Finish the current control interval first.');
   cancel(true);
   const start=now();
   if(last){
     r.observer=levels.observer;
     const m=r.observer?d:2*d;
     const measurement=x.slice(0,m).map((v,j)=>v+sense()*levels.sensor[j]);
     // Keep the same future position-noise sequence in both modes.
     for(let j=m;j<2*d;j++)sense();
     const obs=filter.observe(measurement,last.force,{...levels,process:last.process},last.events);
     r.measurement=measurement;
     const q=(levels.filter?obs.estimate:measurement).slice(0,d);
     const rates=(r.observer?obs.estimate:measurement).slice(d);
     r.estimate=q.concat(rates);
     r.parameters=obs.parameters;estimated=obs.model;
     const sample=r.series.at(-1);
     // Simulation truth enters only these diagnostics, never the filter.
     sample.rates=rates;sample.rateError=rates.map((v,j)=>v-x[d+j]);sample.observer=r.observer;
     sample.measured=diff(measurement,x).slice(1,d).map(v=>v/rad);
     sample.estimated=diff(r.estimate,x).slice(1,d).map(v=>v/rad);
     r.sensorError=rms(diff(measurement,x).slice(1,d))/rad;r.estError=rms(diff(r.estimate,x).slice(1,d))/rad;
   }
   const p=plant();
   const z=r.estimate;
   const base=planner.plan(estimated,z,previousForce,ready);
   const command=base.controls[0];
   r.plans++;
   // Status labels are observational only. They never select a control law.
   const angle=tilt(c,z);
   if(angle<2&&Math.abs(z[d])<.4&&norm(z.slice(d+1))<.45)r.held++;
   else r.held=0;
   r.mode=r.held>=4?'Balancing':angle<15?'Stabilizing':'Swing-up';
   if(!Number.isFinite(command))throw Error('Controller returned a nonfinite force.');
   r.request=limit(command);
   const raw=r.request+noise()*levels.input;
   r.force=limit(raw);
   if(Math.abs(r.force-raw)>1e-8||Math.abs(command-r.request)>1e-8)r.saturation++;
   // Freeze diffusion for this interval. A manual edit takes effect on the next tick.
   interval={plant:p,process:levels.process.slice(),x:x.slice(),from:0,force:r.force,events:[],contacts:0};
   return replan(base,start);
 }
 function stateAt(seconds){
   if(!interval)return x.slice();
   const step=clamp(seconds,interval.from,h)-interval.from;
   return step<=0?interval.x.slice():advance(interval.plant,interval.x,interval.force,step,c.rail).state;
 }
 function tap(event,seconds){
   if(!interval)return false;
   if(impulseNode(event?.target,n)<0||![event.jx,event.jy??0,seconds].every(Number.isFinite))return false;
   const at=clamp(seconds,interval.from,h),hit={target:event.target,jx:event.jx,jy:event.jy??0,at};
   const hitState=advance(interval.plant,interval.x,interval.force,at-interval.from,c.rail);
   interval.x=interval.plant.impulse(hitState.state,hit);
   interval.contacts+=hitState.contacts;interval.from=at;interval.events.push(hit);r.impacts++;
   return true;
 }
 function finish(){
   if(!interval)throw Error('Start an interval before advancing the plant.');
   const free=advance(interval.plant,interval.x,interval.force,h-interval.from,c.rail);
   const disturbed=free.state.map((v,j)=>v+noise()*interval.process[j]*Math.sqrt(h));
   const physical=advance(interval.plant,disturbed,interval.force,0,c.rail);
   const hits=interval.contacts+free.contacts+physical.contacts;
   x=physical.state;r.x=x;
   previousForce=r.force;last=interval;interval=null;r.tick++;
   r.contacts+=hits;
   if(Math.abs(x[d])>c.speed||norm(x.slice(d+1))>c.spin)r.overLimit++;
   r.series.push({tick:r.tick,angles:x.slice(1,d).map(v=>turn(v-Math.PI/2)/rad),velocity:x[d],tilt:tilt(c,x),cart:x[0],force:r.force,hit:last.events.length,contact:hits,mode:r.mode});
   if(r.series.length>240)r.series.shift();
 }
 return {control,finish,tap,stateAt,cancel,status:r,dispose:()=>cancel(),get active(){return !!interval;}};
}
