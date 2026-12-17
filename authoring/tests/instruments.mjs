// Exercise every live measurement and disturbance channel, including
// estimator adaptation after a long hold. No controller or GPU is required.
import assert from 'node:assert/strict';
import {makePlant} from '../../pendulum/plant.js';
import {advance} from '../../pendulum/contact.js';
import {instruments} from '../../pendulum/instruments.js';

const dt=.1, zero=n=>new Float64Array(n);
const model=(n,p)=>makePlant(n,{massScale:p[0],lengthScale:p[1],drag:p[2]});
const close=(x,y,tol)=>assert(Math.abs(x-y)<=tol,'expected '+x+' ≈ '+y+' at '+tol);
let seed=0;
function uniform(){
  seed=(Math.imul(seed,1664525)+1013904223)>>>0;
  return (seed+.5)/4294967296;
}
const gaussian=()=>Math.sqrt(-2*Math.log(uniform()))*Math.cos(2*Math.PI*uniform());
const range=[];
let channels=0,maxRMS=0,maxParam=0;
for(let links=1;links<=7;links++){
  const d=links+1,nx=2*d;
  const initial=[0,...Array(links).fill(-Math.PI/2),...zero(d)];
  const rail=10000; // permit unconstrained motion for the calibration test
  const c={links,initial,dt,rail};
  const base=makePlant(links);
  const exact={sensor:zero(nx),process:zero(nx),input:0};
  const kf=instruments(c);

  // Kinematic taps at arbitrary instants, including the two endpoints.
  let x=initial;
  for(let i=0;i<6;i++){
    const a=.55-i*.25;
    const hits=[{target:'cart',at:0,jx:.05},{target:'tip',at:.035,jx:-.2,jy:.4},{target:'cart',at:.081,jx:.09},{target:'tip',at:dt,jx:.07}];
    let last=0;
    for(const h of hits){
      x=base.impulse(base.step(x,a,h.at-last),h);
      last=h.at;
    }
    const events=hits.slice().reverse();
    const r=kf.observe(x,a,exact,events);
    assert.deepEqual(events,hits.slice().reverse());
    assert.deepEqual(r.estimate,x);
    assert(r.innovation.every(v=>Math.abs(v)<1e-10));
    assert.equal(r.contacts,0);
    assert(!r.refreshed);
  }

  // A false reading has almost no effect with a perfect prior and large
  // measurement variance. With a high process variance, the same reading
  // dominates. All the remaining readouts are exact in both tests.
  for(let j=0;j<nx;j++){
    kf.reset();
    const y=Float64Array.from(initial);
    y[j]+=.025;
    const scale={process:zero(nx),sensor:zero(nx),input:50};
    scale.sensor[j]=.08;
    const rejected=kf.observe(y,0,scale);
    close(rejected.estimate[j],initial[j],1e-10);
    // Change noise without resetting or replacing the scale object.
    scale.process[j]=.5/Math.sqrt(dt);
    const accepted=kf.observe(y,0,scale);
    close(accepted.estimate[j],y[j],.001);
    for(let i=0;i<nx;i++)if(i!==j)assert.equal(accepted.estimate[i],y[i]);
    scale.sensor[j]=0;
    assert.deepEqual(kf.observe(y,0,scale).estimate,Array.from(y));
    channels++;
  }
  // Recorded actuator force conditions the estimate. The requested-noise
  // scale alone cannot affect it, because the realized input is known.
  kf.reset();
  const byReadback=kf.observe(initial,1,{...exact,input:100});
  kf.reset();
  const noiseless=kf.observe(initial,1,exact);
  assert.deepEqual(byReadback.estimate,noiseless.estimate);
  assert.deepEqual(byReadback.innovation,noiseless.innovation);
  assert.deepEqual(byReadback.parameters,noiseless.parameters);

  // Verify re-anchoring when the simulated cart reaches the physical stop.
  const wall=initial.slice();wall[0]=.99;wall[d]=1;
  const contactKF=instruments({...c,rail:1,initial:wall});
  const bounced=advance(base,wall,0,dt,1);
  assert(bounced.contacts);
  const observed=contactKF.observe(bounced.state,0,exact);
  assert.equal(observed.reason,'contact');
  assert.deepEqual(observed.estimate,bounced.state);
  assert(observed.contacts>0);
  // A tap exactly on the control boundary still triggers the wall law.
  const endTap={target:'cart',at:dt,jx:1};
  const atWall=initial.slice();atWall[0]=1;
  contactKF.reset(atWall);
  const afterTap=advance(base,base.impulse(atWall,endTap),0,0,1);
  const contactSample=contactKF.observe(afterTap.state,0,exact,[endTap]);
  assert(contactSample.contacts>0);
  assert.deepEqual(contactSample.estimate,afterTap.state);
  kf.reset();
  const raw=kf.observe(x,0,{...exact,filter:false});
  assert.deepEqual(raw.estimate,x);
  assert(!raw.filtered);
  assert.equal(kf.observe(x,0,exact).reason,'enabled');

  // 250 informed updates before a step change unknown to the observer, then
  // 100 more. Each estimate is computed solely from measurements/readback.
  x=initial;let sim=base;
  kf.reset();
  const target=[1.08,1.03,.08];
  let measured=0,estimated=0,result,refreshes=0;
  for(let t=0;t<350;t++){
    if(t===250)sim=model(links,target);
    const a=6*Math.sin(.18*t)+4*Math.cos(.24*t)+gaussian();
    const waves=t%45>22?.0002:.0005;
    const levels={sensor:Array(nx).fill(.002),process:Array(nx).fill(waves),input:1};
    const events=t%39===0?[{target:t%2?'tip':'cart',at:.025,jx:-.5,jy:.2}]:[];
    let z=x;
    if(events.length){
      const e=events[0];
      z=sim.impulse(sim.step(x,a,e.at),e);
      z=sim.step(z,a,dt-e.at);
    }else z=sim.step(x,a,dt);
    x=z.map((v,j)=>v+levels.process[j]*Math.sqrt(dt)*gaussian());
    const y=x.map((v,j)=>v+levels.sensor[j]*gaussian());
    result=kf.observe(y,a,levels,events);
    for(let j=0;j<nx;j++){
      estimated+=(result.estimate[j]-x[j])**2;
      measured+=(y[j]-x[j])**2;
    }
    if(result.refreshed&&t>=250)refreshes++;
    assert(result.filtered);
  }
  assert(refreshes>0,'model change went undetected');
  // Every synthetic readout has the same numerical SI scale here. This
  // ratio uses per-channel normalized errors, not a physical state norm.
  const ratio=Math.sqrt(estimated/measured);
  assert(ratio<.8);
  maxRMS=Math.max(maxRMS,ratio);
  const err=Math.max(...result.parameters.map((p,j)=>Math.abs(p-target[j])));
  assert(err<.015);
  maxParam=Math.max(maxParam,err);
  range.push(links);

  // Prolonged stationary observations with a variable sensor gain must keep
  // an exact equilibrium compatible with the readouts, even on the unstable
  // upright. No nonzero model adjustment is observable at rest.
  const up=initial.map(v=>v===0?0:-v);
  kf.reset(up);
  for(let i=0;i<300;i++){
    const levels={...exact,sensor:Array.from({length:nx},(_,j)=>.01*((j+i)%3))};
    const r=kf.observe(up,0,levels);
    assert.deepEqual(r.estimate,up);
    assert.deepEqual(r.parameters,[1,1,0]);
  }
  assert.throws(()=>kf.observe(x,0,{sensor:[],process:zero(nx)}));
  assert.throws(()=>kf.observe(x,NaN,exact));
  assert.throws(()=>kf.observe(x,0,exact,[{target:'cart',at:.15,jx:.1}]));
}
console.log('Estimator checks passed',{links:range,channels,maxRMS,maxParam});

// Reconstruct each draw independently of the observer. Compare actual minus
// predicted state directly at two periods. Changing dt rescales diffusion only.
// Force clipping, if active, is checked after applying command noise.
{
  const {configuration,continuous}=await import('../../pendulum/continuous.js');
  const unavailable=Object.assign(()=>assert.fail('unexpected QP'),{available:()=>false});
  function stream(key){
    let state=key>>>0;
    function u(){
      state=(1664525*state+1013904223)%4294967296;
      return (state+.5)/4294967296;
    }
    return ()=>Math.sqrt(-2*Math.log(u()))*Math.cos(2*Math.PI*u());
  }
  let draws=0;
  for(const n of [1,2,3,4,5,6,7]){
    for(const hz of [10,20])for(const initial of ['up','down']){
      const o=configuration(n,hz),{c,levels}=o;
      assert.equal(c.dt,1/hz);
      const ctrl=continuous(o,unavailable,{wall:false,initial}),r=ctrl.status;
      const motion=stream(c.seed),sensor=stream(c.seed^0xa7c8d1e5);
      let previous=0;
      const steps=initial==='up'?6:n===1?hz*16:6;
      for(let k=0;k<steps;k++){
        await ctrl.control();
        assert.equal(r.plans,k+1);
        assert.equal(r.attempts,0);
        assert.deepEqual(r.forecast.states[0],r.estimate);
        if(k)for(let i=0;i<c.size;i++){
          close(r.measurement[i],r.x[i]+levels.sensor[i]*sensor(),1e-12);
          draws++;
        }
        const low=Math.max(-c.force,previous-c.slew*c.dt);
        const high=Math.min(c.force,previous+c.slew*c.dt);
        const raw=r.request+levels.input*motion();
        close(r.force,Math.min(high,Math.max(low,raw)),1e-12);
        draws++;
        previous=r.force;
        const expected=ctrl.stateAt(c.dt);
        ctrl.finish();
        assert.equal(r.contacts,0);
        for(let i=0;i<c.size;i++){
          close(r.x[i],expected[i]+levels.process[i]*Math.sqrt(c.dt)*motion(),1e-12);
          draws++;
        }
      }
      ctrl.dispose();
    }
  }
  console.log('Verified',draws,'motor, state and sensor samples for 1–7 links at 10 and 20 Hz.');
}
