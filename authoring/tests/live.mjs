// Node 22.7+, no additional packages. Use --all to include the six longer
// chains. We await Ipopt WASM and use a deterministic clock so that processor
// load does not change the chosen horizon. This test measures simulated
// time and controller behavior, never browser or graphics latency.
// --feedback tests local nonlinear planning without a worker or GPU.
import assert from 'node:assert/strict';
import {configuration as setup,continuous,tilt} from '../../pendulum/continuous.js';
import {makePlant} from '../../pendulum/plant.js';
import {advance} from '../../pendulum/contact.js';
import {solve} from './engine.mjs';

const clock={wall:false,now:()=>0};
// The exact integration and capture checks isolate the controller. A
// separate seeded trial checks every disturbance in the shipped presets.
function clean(o){
  o.levels.process.fill(0);
  o.levels.sensor.fill(0);
  o.levels.input=0;
  o.plant={massScale:1,lengthScale:1,drag:0};
  return o;
}
function configuration(n){
  const o=setup(n);
  o.c.engine='cpu';
  return clean(o);
}
const one=configuration(1);

function equal(x,y,tolerance=1e-11){
  assert.equal(x.length,y.length);
  for(let j=0;j<x.length;j++)assert(Math.abs(x[j]-y[j])<=tolerance,
    'component '+j+' differed: '+x[j]+' versus '+y[j]);
}
function checkState(ctrl,c,previousForce,k){
  const r=ctrl.status;
  assert(!ctrl.active);
  assert.equal(r.tick,k+1);
  assert.equal(r.plans,r.tick);
  assert.equal(r.attempts+r.idleTicks,r.tick);
  assert.equal(r.solves,r.attempts);
  assert.equal(r.forecast.states.length,c.N+1);
  assert.equal(r.forecast.controls.length,c.N);
  equal(r.forecast.states[0],r.estimate);
  assert.equal(r.forecast.controls[0],r.request);
  assert(r.forecast.states.every(x=>x.every(Number.isFinite)));
  let prior=previousForce;
  for(const u of r.forecast.controls){
    assert(Math.abs(u)<=c.force+1e-9);
    assert(Math.abs(u-prior)<=c.slew*c.dt+1e-9);
    prior=u;
  }
  assert.equal(r.mode==='Balancing',r.held>=4);
  assert.equal(r.series.at(-1).tick,k+1);
  assert(r.x.every(Number.isFinite));
  assert(Math.abs(r.x[0])<=c.rail);
  assert(Math.abs(r.force)<=c.force+1e-9);
  assert(Math.abs(previousForce-r.force)<=c.slew*c.dt+1e-9);
  assert(r.series.length<=240&&r.timings.length<=240);
  assert.equal(r.failures,0,r.error||'worker failed');
}

async function sustain(o){
  const {c}=o,ctrl=continuous(o,solve,clock),r=ctrl.status;
  const hold=240,total=200+hold;
  assert.equal(c.dt,.1);
  assert.equal(c.samples,c.N+1);
  assert.equal(tilt(c,r.x),180);
  equal(r.x,c.initial);
  let worst=0,balanced=0,first=null;
  for(let k=0;k<total;k++){
    const previous=r.force;
    await ctrl.control();
    assert(ctrl.active);
    const pose=ctrl.stateAt(c.dt);
    ctrl.finish();
    equal(r.x,pose);
    checkState(ctrl,c,previous,k);
    if(r.mode==='Balancing')first??=r.tick;
    if(k>=total-hold){
      if(r.mode==='Balancing')balanced++;
      worst=Math.max(worst,tilt(c,r.x));
    }
  }
  assert(total>10*c.N,'Must continue through many windows');
  assert.equal(r.mode,'Balancing');
  assert(balanced>=hold*.9&&worst<2,'Sustained hold failed for '+c.links+' links');
  assert.equal(r.solves,total);
  assert.equal(r.solver.backend,'Ipopt WASM');
  assert.equal(r.gpuSolves,0);
  assert.equal(r.gpuIterations,0);
  assert.equal(r.gpuReadbacks,0);
  assert.equal(r.series.length,240);
  assert.equal(r.timings.length,240);
  assert.equal(r.series[0].tick,total-239);
  assert.equal(r.timings[0].tick,total-240);
  assert.equal(r.contacts,0);
  ctrl.dispose();
  console.log(c.links+' link(s), '+r.solves+' live QPs, balanced by '+(first*c.dt).toFixed(2)+
    ' s, worst hold tilt '+worst.toFixed(3)+'° over '+(hold*c.dt)+' s');
}

async function tap(target,jx,fall){
  const {c}=one,plant=makePlant(c.links,one.plant);
  const ctrl=continuous(one,solve,{...clock,initial:'up'}),r=ctrl.status;
  const hit=30,at=.35*c.dt,total=fall?420:115;
  let peak=0,balancedAgain=null;
  for(let k=0;k<total;k++){
    const previous=r.force;
    const pending=ctrl.control();
    let state=r.x.slice(),from=0;
    if(k===hit){
      assert.equal(r.mode,'Balancing');
      const event={target,jx};
      const before=advance(plant,state,r.force,at,c.rail).state;
      equal(ctrl.stateAt(at),before);
      assert(ctrl.tap(event,at));
      state=plant.impulse(before,event);from=at;
      equal(ctrl.stateAt(at),state);
      equal(state.slice(0,c.d),before.slice(0,c.d));
      assert(Math.abs(state[c.d+1]-before[c.d+1])>.01);
    }
    const expected=advance(plant,state,r.force,c.dt-from,c.rail).state;
    await pending;
    equal(ctrl.stateAt(c.dt),expected);
    ctrl.finish();
    // This independent reconstruction starts every interval at the last
    // real state, including passes through multiple angular windings.
    equal(r.x,expected);
    checkState(ctrl,c,previous,k);
    assert.equal(r.series.at(-1).hit,k===hit?1:0);
    if(k<=hit)continue;
    peak=Math.max(peak,tilt(c,r.x));
    if(peak>150&&r.mode==='Balancing')balancedAgain??=k;
  }
  assert.equal(r.mode,'Balancing');
  assert.equal(r.impacts,1);
  assert(tilt(c,r.x)<1);
  if(fall){
    assert(peak>150&&balancedAgain!=null);
    assert(r.held>20);
  }else assert(peak>.1&&peak<15);
  ctrl.dispose();
  console.log(target+' tap '+jx+' N·s, peak '+peak.toFixed(2)+'°'+
    (fall?', balance regained '+((balancedAgain-hit)*c.dt-at).toFixed(2)+' s after tap':''));
  return peak;
}

async function retune(){
  // All 16 state and 16 instrument channels on the longest chain, plus
  // the one motor. No channel can leak directly into another at a sample.
  const o=configuration(7),{c,levels}=o;
  levels.sensor.fill(0);levels.process.fill(0);levels.input=0;levels.filter=false;
  const ctrl=continuous(o,solve,{...clock,initial:'up'}),r=ctrl.status;
  await ctrl.control();ctrl.finish();
  for(let j=0;j<c.size;j++){
    const other=(j+1)%c.size;
    levels.sensor[j]=1e-9;
    levels.process[other]=1e-10;
    await ctrl.control();
    equal(r.measurement,r.estimate);
    for(let i=0;i<c.size;i++)assert.equal(r.measurement[i]!==r.x[i],i===j);
    const free=ctrl.stateAt(c.dt);
    ctrl.finish();
    for(let i=0;i<c.size;i++)assert.equal(r.x[i]!==free[i],i===other);
    levels.sensor[j]=0;levels.process[other]=0;
  }
  levels.input=.0005;
  await ctrl.control();
  assert.notEqual(r.force,r.request);
  equal(r.measurement,r.x);
  ctrl.finish();
  levels.input=0;levels.filter=true;
  for(let k=0;k<3;k++){
    await ctrl.control();
    assert.equal(r.force,r.request);
    equal(r.measurement,r.x);
    const end=ctrl.stateAt(c.dt);ctrl.finish();equal(r.x,end);
  }
  assert.equal(r.tick,c.size+5);
  assert.equal(r.failures,0);
  ctrl.dispose();
  console.log('Independent state, sensor and actuator changes passed without restarting.');
}

async function cancellation(expire){
  let release,signal;
  const gate=new Promise(res=>{release=res;});
  const delayed=async(qp,o)=>{
    if(signal)return solve(qp,o);
    signal=o.signal;
    // A late worker can return even after cancellation.
    const result=await solve(qp,{...o,signal:undefined});
    await gate;
    return result;
  };
  const ctrl=continuous(one,delayed,clock),r=ctrl.status;
  const stale=ctrl.control();
  assert(signal&&!signal.aborted);
  if(!expire)ctrl.cancel();
  ctrl.finish();
  await ctrl.control(); // If late, the next tick preempts the stale job.
  assert(signal.aborted);
  assert.equal(r.solves,1);
  assert.equal(r.misses,expire?1:0);
  const forecast=r.forecast,reports=structuredClone(r.timings);
  release();await stale;
  assert.equal(r.forecast,forecast);
  assert.deepEqual(r.timings,reports);
  assert.equal(r.solves,1);
  ctrl.finish();ctrl.dispose();
}

async function autoHorizon(){
  // Synthetic elapsed times exercise adaptation even on fast machines.
  const o={...one},times=[],budgets=[];
  let stamp=0;
  async function timed(qp,options){
    budgets.push(options.deadlineMs);
    const result=await solve(qp,options);
    stamp+=options.deadlineMs*(budgets.length<=4?.8:.1);
    return result;
  }
  const ctrl=continuous(o,timed,{wall:false,now:()=>stamp,initial:'up'});
  for(let k=0;k<30;k++){
    await ctrl.control();
    times.push(ctrl.status.H);
    ctrl.finish();
  }
  assert.equal(times[0],22);
  assert(Math.min(...times)<times[0]);
  assert.equal(times.at(-1),times[0]);
  o.lookahead=13;
  await ctrl.control();
  assert.equal(ctrl.status.H,13);
  ctrl.finish();
  o.lookahead=100;
  await ctrl.control();
  assert.equal(ctrl.status.H,o.c.N-1);
  ctrl.finish();ctrl.dispose();
  assert(budgets.every(ms=>ms===o.c.dt*1000));
}

async function localMPC(n){
  const o=clean(setup(n));
  assert.equal(o.c.engine,'gpu');
  assert.equal(o.c.N*o.c.dt,o.c.seconds);
  const unavailable=Object.assign(()=>assert.fail('unexpected solver dispatch'),{available:()=>false});
  const ctrl=continuous(o,unavailable,clock),r=ctrl.status;
  const count=n===1?240:3*o.c.N;
  let peak=0,best=180;
  for(let i=0;i<count;i++){
    const last=r.force;
    await ctrl.control();
    ctrl.finish();
    checkState(ctrl,o.c,last,i);
    peak=Math.max(peak,Math.abs(r.force));
    best=Math.min(best,tilt(o.c,r.x));
  }
  assert(peak>0,'The cart never moved out of the hanging equilibrium.');
  if(n<=4)assert.equal(r.mode,'Balancing');
  assert.equal(r.idleTicks,count);
  assert.equal(r.attempts,0);
  assert.equal(r.solves,0);
  assert.equal(r.gpuSolves,0);
  assert.equal(r.gpuIterations,0);
  assert.equal(r.gpuReadbacks,0);
  assert.equal(r.timings.length,0);
  ctrl.dispose();
  console.log(n+' link(s), '+r.plans+' local MPC updates without a QP worker, best tilt '+best.toFixed(2)+'°.');
}

// Reconstruct a seed from the same two independent pseudorandom streams
// used by the plant and instruments. Only the state increments scale with h.
// Use the integrator's pre-disturbance endpoint to isolate the increment.
function normal(seed){
  const uniform=()=>((seed=(1664525*seed+1013904223)>>>0)+.5)/2**32;
  return ()=>Math.sqrt(-2*Math.log(uniform()))*Math.cos(2*Math.PI*uniform());
}
async function sampled(n,feedback,rate=10){
  const o=setup(n,rate),{levels,c}=o;
  assert.equal(c.dt,1/rate);
  assert([...levels.process,...levels.sensor,levels.input].every(x=>Number.isFinite(x)&&x>0));
  const step=normal(c.seed),read=normal((c.seed^0xa7c8d1e5)>>>0);
  const noGPU=Object.assign(()=>assert.fail('QP without solver'),{available:()=>false});
  if(!feedback)o.c.engine='cpu';
  const ctrl=continuous(o,feedback?noGPU:solve,clock),r=ctrl.status;
  for(let i=0;i<12;i++){
    const prev=r.force;
    await ctrl.control();
    if(i)equal(r.measurement,r.x.map((x,j)=>x+levels.sensor[j]*read()));
    else equal(r.measurement,c.initial);
    const lo=Math.max(-c.force,prev-c.slew*c.dt),hi=Math.min(c.force,prev+c.slew*c.dt);
    const u=Math.max(lo,Math.min(hi,r.request+levels.input*step()));
    assert.equal(r.force,u);
    const expected=ctrl.stateAt(c.dt).map((x,j)=>x+Math.sqrt(c.dt)*levels.process[j]*step());
    ctrl.finish();
    assert.equal(r.contacts,0);
    equal(r.x,expected);
    checkState(ctrl,c,prev,i);
  }
  assert.equal(r.solves,feedback?0:12);
  ctrl.dispose();
  console.log(n+' link(s), verified 12 samples of process, instrument and motor noise at '+rate+' Hz.');
}
const chains=process.argv.includes('--all')?7:1;
await sampled(1,process.argv.includes('--feedback'),20);
for(let n=1;n<=chains;n++){
  await sampled(n,process.argv.includes('--feedback'));
  await localMPC(n);
}
if(!process.argv.includes('--feedback')){
  console.log('Impact and hold checks use a matched one-link plant and zero noise.');
  await cancellation(false);
  await cancellation(true);
  await autoHorizon();
  await retune();
  const tip=await tap('tip',.4,false),cart=await tap('cart',.4,false);
  assert(tip>cart);
  await tap('tip',6,true);
  await sustain(one);
}
console.log('Live control checks passed.');
