// Node 22.7+ smoke test of the shipped Ipopt WASM plugin and online problem.
// Default: one link, one nominal QP and one measured-state replan.
// --all: every chain length. --full: use the entire nominal SQP budget
// and four replans. --trajectory: also require the entire clean trajectory.
// The sampled controller is exercised on the shared noisy preset for the
// first few replans, where all chains must still admit a feasible window.
// Timings are in-process Node wall times, excluding startup and rendering.
// The bundled runtime may warn about an unsupported getrusage syscall.
// These tests use performance.now() and do not rely on POSIX CPU accounting.
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import {getIpopt} from './engine.mjs';
import {normalize,measure} from '../../solver/model.js';
import {ipopt} from '../../solver/ipopt.js';
import {preset,audit} from '../../pendulum/config.js';
import {problem,seedPlan,optimize,violation} from '../../pendulum/control-model.js';
import {mpc} from '../../pendulum/feedback.js';
import {makePlant} from '../../pendulum/plant.js';

const all=process.argv.includes('--all'),trajectory=process.argv.includes('--trajectory');
const full=trajectory||process.argv.includes('--full');
const round=x=>Math.round(x*100)/100;
const median=a=>(a[Math.floor((a.length-1)/2)]+a[Math.floor(a.length/2)])/2;
const decreasing=h=>h.every((x,j)=>Number.isFinite(x)&&(!j||x<h[j-1]));
const peak=a=>Math.max(...a.map(Math.abs));

function checkPath(c,plant,states,forces,prev=0,disturbances=null){
  assert.equal(states.length,forces.length+1);
  const inspect=x=>assert(violation(c,x)<=1e-8,'physical bound exceeded');
  inspect(states[0]);
  for(let k=0;k<forces.length;k++){
    const u=forces[k];
    assert(Math.abs(u)<=c.force+1e-8);
    assert(Math.abs(u-prev)/c.dt<=c.slew+1e-8);
    const z=plant.step(states[k],u,c.dt,inspect);
    const defect=peak(z.map((v,i)=>v+(disturbances?.[k].w[i]??0)-states[k+1][i]));
    assert(defect<=1e-8,'state discontinuity at step '+k);
    inspect(states[k+1]);
    prev=u;
  }
}

async function run(links,ca){
  const archive=JSON.parse(await readFile(new URL('../../pendulum/guides/'+links+'.json',import.meta.url),'utf8'));
  const c=problem({...preset(links,archive),engine:'cpu'},archive);
  assert(c.strict&&c.box);
  const seed=seedPlan(c);
  assert(audit(c,seed).pass,'initial guess failed');
  const calls=[];
  async function solve(qp,options){
    const start=performance.now();
    assert.equal(options.engine,'cpu');
    const model=normalize(qp);
    const result=await ipopt(model,options,async()=>ca);
    Object.assign(result,measure(model,result.x,result.lamBound,result.lamRow));
    result.elapsedMs=performance.now()-start;
    const {status,backend,converged,primalResidual:p,dualResidual:d,primalScale,dualScale,iterations}=result;
    assert.equal(backend,'Ipopt WASM');
    assert.equal(status,'Solve_Succeeded','Ipopt reported '+status);
    assert.equal(converged,true);
    assert(result.x.every(Number.isFinite));
    assert(Number.isFinite(result.objective));
    assert(p<=options.tolerance*(1+primalScale),'QP primal residual '+p);
    assert(d<=options.tolerance*(1+dualScale),'QP stationarity residual '+d);
    assert(iterations>=0&&iterations<=options.maxIterations);
    calls.push({p,d,status,ms:result.elapsedMs});
    return result;
  }
  const verify=({best,history})=>{
    assert(decreasing(history));
    assert(audit(c,best).pass,'nonlinear iterate failed verification');
  };
  const plan=await optimize(c,seed,full?c.outer:1,{solve,notify:verify});
  assert(decreasing(plan.history));
  const n=calls.length;
  assert(n>0&&n===plan.attempts.length);
  const report=audit(c,plan.best);
  assert(report.pass,JSON.stringify(report.rows.filter(row=>!row.pass)));
  checkPath(c,c.plant,plan.best.states,plan.best.controls);
  const notify=({entry,forecast,t})=>{
    if(t===1)return;
    assert(decreasing(entry.history));
    assert(entry.attempts.length>0);
    assert.deepEqual(forecast.states[0],entry.estimate);
    assert.equal(forecast.controls[0],entry.command);
    assert.equal(forecast.controls.length,c.H);
    const [massScale,lengthScale,drag]=c.staticModel?[1,1,0]:entry.parameters??[1,1,0];
    checkPath(c,makePlant(c.links,{massScale,lengthScale,drag}),forecast.states,forecast.controls,forecast.start.prev);
  };
  async function checkExecution(config,profile){
    const before=calls.length;
    const run=await mpc(config,plan.best,{solve,notify});
    assert(!run.stopped,run.stopped);
    assert.equal(run.updates.length,config.steps);
    assert.equal(run.closed.violations,0);
    checkPath(config,makePlant(config.links,{massScale:config.mass,lengthScale:config.length,drag:config.drag}),
      run.closed.states,run.closed.controls,0,run.updates);
    assert.equal(calls.length,before+run.updates.reduce((a,e)=>a+e.attempts.length,0));
    for(const entry of run.updates){
      assert.equal(entry.w.length,c.size);
      assert(entry.w.every(x=>Number.isFinite(x)&&(profile?x!==0:x===0)));
      assert.equal(entry.eta!==0,profile);
      if(entry.t){
        const truth=run.closed.states[entry.t];
        assert(entry.measurement.every((x,i)=>Number.isFinite(x)&&((x!==truth[i])===profile)));
      }
    }
    return run;
  }
  const sample=await checkExecution({...c,steps:full?5:2},true);
  const run=trajectory?await checkExecution({...c,mass:1,length:1,drag:0,positionNoise:0,orientationNoise:0,stateNoise:0,angleNoise:0,
    cartSensor:0,angleSensor:0,speedSensor:0,rateSensor:0,inputNoise:0},false):sample;
  const times=run.updates.slice(1).map(e=>e.ms).sort((a,b)=>a-b);
  console.log(JSON.stringify({links,status:[...new Set(calls.map(r=>r.status))],
    timedTrajectory:trajectory?'matched':'preset',noisySteps:sample.updates.length,nominalQPs:n,accepted:plan.history.length-1,replans:times.length,
    maximumPrimal:peak(calls.map(r=>r.p)),maximumStationarity:peak(calls.map(r=>r.d)),
    nominalDefect:report.defect,nominalMaxTerminalAngleDeg:report.stats.maxAngle,
    nodeNominalSolverMs:round(calls.slice(0,n).reduce((s,r)=>s+r.ms,0)),
    nodeMedianReplanMs:round(median(times)),nodeMaxReplanMs:round(times.at(-1)),
    nodeLate:run.updates.filter(e=>e.missed).length}));
}
const ca=await getIpopt();
console.log('Ipopt WASM. In-process Node timings only. No browser or GPU timing claims.');
for(let links=1;links<=(all?7:1);links++)await run(links,ca);
