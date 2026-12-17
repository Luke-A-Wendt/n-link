// Use Node to check estimator causality, substeps, disturbances and the
// production Ipopt WASM backend. --all includes links 2 through 7.
// --seeds repeats one-link control with a velocity impulse across 20 seeds.
import {readFileSync} from 'node:fs';
import assert from 'node:assert/strict';
import {makePlant} from '../../pendulum/plant.js';
import {observer,noiseScales} from '../../pendulum/estimator.js';
import {mpc} from '../../pendulum/feedback.js';
import {preset,audit} from '../../pendulum/config.js';
import {seedPlan,problem,optimize,violation,metrics} from '../../pendulum/control-model.js';
import {solve} from './engine.mjs';

const meanRms=(updates,key)=>Math.sqrt(updates.slice(1).reduce((s,e)=>s+e[key]**2,0)/(updates.length-1));
const abs=Math.abs;
const close=(a,b,tol=1e-10)=>assert(abs(a-b)<tol, [a,b].join(' differs from '));

function checkDynamics(c,run){
  // Reconstruct both paths with identical actuator and process noise.
  const physical=makePlant(c.links,{massScale:c.mass,lengthScale:c.length,drag:c.drag});
  for(const p of [run.closed,run.replay]){
    let failures=0,prev=0;
    for(const {t,w,eta} of run.updates.slice(0,p.controls.length)){
      assert(w.length===c.size&&w.every(x=>Number.isFinite(x)&&x!==0));
      const low=Math.max(-c.force,prev-c.slew*c.dt),hi=Math.min(c.force,prev+c.slew*c.dt);
      const force=p.controls[t];close(force,Math.max(low,Math.min(hi,p.commands[t]+eta)));
      let peak=0;
      const next=physical.step(p.states[t],force,c.dt,s=>{peak=Math.max(peak,violation(c,s));});
      for(let j=0;j<c.size;j++)close(next[j]+w[j],p.states[t+1][j]);
      if(Math.max(peak,violation(c,p.states[t+1]))>1e-8)failures++;
      prev=force;
    }
    assert.equal(failures,p.violations);
  }
}

async function test(c,plan){
  let count=0;
  const run=await mpc(c,plan,{solve,notify:({t,entry:e,forecast,closed})=>{
    assert.equal(t,++count);assert.equal(e.t,t-1);
    assert.deepEqual(forecast.states[0],e.estimate);
    assert.equal(forecast.controls[0],e.command);
    assert.equal(e.missed,e.ms>1000*c.dt);
    assert(e.ms>=e.sensorMs&&e.sensorMs>=0);
    if(!e.t)return;
    assert.equal(e.attempts[0].backend,'Ipopt WASM');
    assert.deepEqual(forecast.start.prev,closed.controls[t-2]);
    assert(e.history.every((v,i)=>!i||v<e.history[i-1]));
    assert(e.parameters.every(Number.isFinite));
    assert(e.estimate.every(Number.isFinite));
    assert.notDeepEqual(e.measurement,closed.states[e.t]);
  }});
  // A shared physical disturbance can prevent long chains from completing
  // the swing. In that case verify the feasibility stop and every sample
  // through that point rather than demanding stability in spite of noise.
  if(run.stopped){
    assert(c.links>=5,run.stopped);
    assert.match(run.stopped,/No feasible replan|state exceeded a limit|Ill-conditioned/i);
    assert(count>1&&count<=c.steps);
  }else{
    assert.equal(count,c.steps);assert.equal(run.closed.violations,0);
  }
  checkDynamics(c,run);
  // Feed a fresh observer just the sensor records, initial state, nominal
  // dynamics and motor readback. The actual parameters are inaccessible.
  const {initial,plant,links,dt}=c;
  const reproduce=observer({initial,plant,links,dt},noiseScales(c));
  for(const e of run.updates.slice(1)){
    const estimate=reproduce(e.measurement,run.closed.controls[e.t-1]);
    assert.deepEqual(estimate.estimate,e.estimate);
    assert.deepEqual(estimate.parameters,e.parameters);
    assert.deepEqual(estimate.innovation,e.innovation);
  }
  const measured=meanRms(run.updates,'measurementRms');
  const estimated=meanRms(run.updates,'estimateRms');
  const {rms,end}=metrics(c,run.closed,plan);
  if(links<=4)assert(end<3&&rms<2);
  console.log({links,commands:count,rms,end,measured,estimated,stopped:run.stopped});
  return run;
}

for(let links=1;links<=(process.argv.includes('--all')?7:1);links++){
  const guide=JSON.parse(readFileSync(new URL('../../pendulum/guides/'+links+'.json',import.meta.url)));
  const c=problem({...preset(links,guide),engine:'cpu'},guide);
  const {best}=await optimize(c,seedPlan(c),c.outer,{solve});
  assert(audit(c,best).pass);
  const run=await test(c,best);
  if(links!==1)continue;
  const last=run.updates.at(-1);
  assert(meanRms(run.updates,'estimateRms')<meanRms(run.updates,'measurementRms'));
  close(last.parameters[0],c.mass,.01);
  close(last.parameters[1],c.length,.01);
  close(last.parameters[2],c.drag,.025);
  const raw=await mpc({...c,filter:false},best,{solve});
  assert(!raw.stopped);
  for(const e of raw.updates){
    assert.deepEqual(e.estimate,e.measurement);
    const other=run.updates[e.t];
    assert.deepEqual(e.w,other.w);assert.equal(e.eta,other.eta);
    for(let i=0;i<c.size;i++)
      close(e.measurement[i]-raw.closed.states[e.t][i],other.measurement[i]-run.closed.states[e.t][i]);
  }
  const exact=await mpc({...c,cartSensor:0,angleSensor:0,speedSensor:0,rateSensor:0,positionNoise:0,orientationNoise:0,stateNoise:0,angleNoise:0,inputNoise:0},best,{solve});
  assert(!exact.stopped);
  for(const e of exact.updates)assert.deepEqual(e.estimate,exact.closed.states[e.t]);
  const impossible=await mpc(c,best,{solve,kick:()=>5*c.speed});
  assert.equal(impossible.closed.violations,1);assert.equal(impossible.updates.length,1);
  assert.equal(impossible.closed.limit.substep,null);assert.match(impossible.stopped,/state disturbance/);
  const abort=new AbortController();
  await assert.rejects(mpc(c,best,{solve,signal:abort.signal,notify:()=>abort.abort()}),{name:'AbortError'});
  if(process.argv.includes('--seeds')){
    const rows=[];
    for(let seed=1016;seed<=1035;seed++){
      const trial=await mpc({...c,seed},best,{solve,kick:({t})=>t===Math.round(.35*c.N)?c.kick:0});
      assert(!trial.stopped,trial.stopped);assert.equal(trial.closed.violations,0);
      const {rms,end}=metrics(c,trial.closed,best);
      const fixed=metrics(c,trial.replay,best).rms;
      assert(rms<fixed);
      rows.push({rms,end,fixed,measured:meanRms(trial.updates,'measurementRms'),estimated:meanRms(trial.updates,'estimateRms')});
    }
    for(const key of Object.keys(rows[0])){
      const vals=rows.map(r=>r[key]);
      console.log('20 one-link trials',key,Math.min(...vals),Math.max(...vals));
    }
  }
}
