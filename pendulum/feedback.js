import {makePlant} from './plant.js';
import {noiseScales,observer} from './estimator.js';
import {seedPlan,optimize,trackingModel,violation} from './control-model.js';
import {solveQP} from '../solver/solve.js';

function gaussian(seed){
  let s=seed>>>0;
  function uniform(){
    s=(Math.imul(s,1664525)+1013904223)>>>0;
    return (s+.5)/4294967296;
  }
  return ()=>Math.sqrt(-2*Math.log(uniform()))*Math.cos(2*Math.PI*uniform());
}
function angleRms(c,reading,truth){
  let e=0;
  for(let i=1;i<c.d;i++)e+=(reading[i]-truth[i])**2;
  return Math.sqrt(e/c.links)*180/Math.PI;
}
function execute(c,actual,path,command,w,eta){
  const last=path.controls.at(-1)??0, delta=c.dt*c.slew;
  const u=Math.max(-c.force,last-delta,Math.min(command+eta,c.force,last+delta));
  let first=null;
  const inspect=(z,j,count)=>{
    const v=violation(c,z);
    if(v>1e-8&&!first)first={step:path.controls.length+1,substep:j,count,excess:v};
  };
  const x=actual.step(path.states.at(-1),u,c.dt,inspect).map((v,i)=>v+w[i]);
  inspect(x,null,null);
  if(!x.every(Number.isFinite))throw Error('Simulation became nonfinite. Reduce the disturbance or time step.');
  if(Math.abs(u-command-eta)>1e-10)path.clips++;
  path.commands.push(command);path.controls.push(u);path.states.push(x);
  if(first){
    path.violations++;
    if(!path.firstViolation){
      path.firstViolation=first.step;
      path.limit=first;
    }
  }
}
// Only the first command is open loop. The next window uses the instruments
// and readback after the previous command. Simulation truth is confined to
// the instrument model, recording diagnostics and a safety stop.
export async function mpc(c,initialPlan,{solve=solveQP,signal,notify=()=>{},kick=()=>0}={}){
  signal?.throwIfAborted();
  const setup=performance.now();
  const actual=makePlant(c.links,{massScale:c.mass,lengthScale:c.length,drag:c.drag});
  const total=c.steps,H=c.H,deadlineMs=1000*c.dt,window=trackingModel(c,initialPlan);
  const scales=noiseScales(c), observe=observer(c,scales);
  const normal=gaussian(c.seed),outputNormal=gaussian(c.seed^0xa7c8d1e5);
  const path=()=>({states:[c.initial],controls:[],commands:[],violations:0,clips:0});
  const closed=path(),replay=path(),updates=[],setupMs=performance.now()-setup;
  let prev=initialPlan, stopped='';
  for(let t=0;t<total;t++){
    signal?.throwIfAborted();
    const before=performance.now();
    const prior=t?prev.controls.slice(1,H+1):prev.controls.slice(0,H);
    if(prior.length<H)prior.push(initialPlan.controls[t+H-1]??0);
    let entry={t,seed:'open loop',ms:0,sensorMs:0,history:[prev.cost],attempts:[],proposed:prev.controls[0],
      parameters:[1,1,0],estimate:c.initial,measurement:c.initial,innovation:c.initial.map(()=>0),inflated:0,estimateRms:0,measurementRms:0};
    if(t){
      const sensorStart=performance.now(),truth=closed.states.at(-1),applied=closed.controls.at(-1);
      const measurement=truth.map((v,i)=>v+scales.sensor[i]*outputNormal());
      const {model,...observed}=observe(measurement,applied);
      if(model)window.plant=model;
      const sensorMs=performance.now()-sensorStart;
      const start={state:observed.estimate,prev:applied,offset:t};
      let seed;
      try{seed=seedPlan(window,start,prev);}
      catch(e){stopped='No feasible replan from the estimate at step '+t+'. '+e.message;break;}
      let result;
      try{result=await optimize(window,seed,c.perStep,{solve,signal,rolling:true});}
      catch(e){
        if(signal?.aborted||!e.message?.startsWith('Ill-conditioned'))throw e;
        stopped='Replan stopped at step '+t+'. '+e.message;break;
      }
      prev=result.best;
      entry={t,seed:seed.seed,ms:performance.now()-before,history:result.history,attempts:result.attempts,
        reason:result.reason,proposed:seed.controls[0],sensorMs,measurement,...observed,
        estimateRms:angleRms(c,observed.estimate,truth),measurementRms:angleRms(c,measurement,truth)};
    }
    signal?.throwIfAborted();
    const eta=scales.input*normal(), impulse=kick({t,closed,replay})??0;
    if(!Number.isFinite(impulse))throw RangeError('The cart velocity kick must be finite.');
    const w=scales.process.map(a=>a*normal());
    w[c.d]+=impulse;
    const command=prev.controls[0];
    execute(c,actual,closed,command,w,eta);
    // Fixed replay is a counterfactual and can pass through the virtual
    // rail. A nonfinite replay must never interrupt the working controller.
    if(!replay.stopped){
      try{execute(c,actual,replay,initialPlan.controls[t]??0,w,eta);}
      catch(e){replay.stopped=e.message;}
    }
    Object.assign(entry,{eta,w,kick:impulse,deadlineMs,missed:entry.ms>deadlineMs,
      command,previous:prior[0],prior,solved:prev.controls.slice(0,H)});
    updates.push(entry);
    await notify({t:t+1,total,closed,replay,updates,entry,forecast:prev});
    signal?.throwIfAborted();
    if(closed.violations){
      const {step,substep,count}=closed.limit;
      const where=substep?'at integration substep '+substep+' of '+count:'after the state disturbance';
      stopped='A state exceeded a limit '+where+' in interval '+step+'. Execution stopped before the next command.';break;
    }
  }
  return {closed,replay,updates,stopped,setupMs,trackPlan:true};
}
