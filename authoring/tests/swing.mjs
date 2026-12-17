// Same start, controller seed and clock. Branch only on the sign of a
// physical impulse partway through a sample. Check for fresh predictions
// as the chain falls, including while it is far from upright.
// --all includes all seven lengths. --live additionally runs Ipopt WASM.
import assert from 'node:assert/strict';
import {advance} from '../../pendulum/contact.js';
import {configuration,continuous,tilt} from '../../pendulum/continuous.js';
import {makePlant} from '../../pendulum/plant.js';
import {solve} from './engine.mjs';

const local=Object.assign(()=>assert.fail('Unexpected worker dispatch'),{available:()=>false});
const hit=6;

async function trial(n,sign,worker){
  const o=configuration(n),{levels,c}=o;
  c.seed=1024;
  if(worker)c.engine='cpu';
  levels.process.fill(0);
  levels.sensor.fill(0);
  levels.input=0;
  o.plant={massScale:1,lengthScale:1,drag:0};
  const body=makePlant(n,o.plant);
  const ctrl=continuous(o,worker?solve:local,{wall:false,now:()=>0,initial:'up'});
  const r=ctrl.status,actions=[],predictions=[];
  let state=r.x.slice(),peak=0,fallen=0;
  const count=hit+2*c.N;
  try{
    for(let k=0;k<count;k++){
      const previous=r.force;
      const pending=ctrl.control();
      const forecast=r.forecast;
      assert.equal(r.plans,k+1);
      assert(Number.isFinite(forecast.cost)&&forecast.cost<=forecast.seedCost);
      assert.deepEqual(forecast.states[0],r.estimate);
      assert.equal(forecast.controls[0],r.request);
      assert.equal(r.force,r.request);
      assert(Math.abs(r.force)<=c.force+1e-9);
      assert(Math.abs(r.force-previous)<=c.dt*c.slew+1e-9);
      actions.push(r.request);
      predictions.push(Array.from(forecast.controls));
      let at=0;
      if(k===hit){
        assert.equal(r.mode,'Balancing');
        at=.48*c.dt;
        const event={target:'tip',jx:sign*6};
        const before=advance(body,state,r.force,at,c.rail).state;
        assert(ctrl.tap(event,at));
        state=body.impulse(before,event);
        assert.deepEqual(state.slice(0,c.d),before.slice(0,c.d));
        assert.deepEqual(ctrl.stateAt(at),state);
      }
      // The solver has no authority to change the physical path or to
      // retroactively replace the first command of a sample in progress.
      state=advance(body,state,r.force,c.dt-at,c.rail).state;
      await pending;
      assert.equal(r.request,actions[k]);
      assert(r.forecast.cost<=forecast.cost);
      assert.equal(r.forecast.controls[0],actions[k]);
      assert.equal(r.failures,0,r.error);
      assert.equal(r.attempts,worker?k+1:0);
      assert.equal(r.solves,r.attempts);
      ctrl.finish();
      assert.deepEqual(r.x,state);
      assert(r.x.every(Number.isFinite)&&Math.abs(r.x[0])<=c.rail);
      const tiltDeg=tilt(c,state);
      peak=Math.max(peak,tiltDeg);
      if(tiltDeg>90)fallen++;
    }
    assert.equal(r.impacts,1);
    assert(fallen>=2,'Impulse was too weak to exercise a fall.');
    return {actions,predictions,peak};
  }finally{ctrl.dispose();}
}

for(const worker of process.argv.includes('--live')?[false,true]:[false]){
  for(let n=1;n<=(process.argv.includes('--all')?7:2);n++){
    const a=await trial(n,1,worker),b=await trial(n,-1,worker);
    // Future predictions and commands must diverge after the impact.
    // Before the perturbation these are identical deterministic runs.
    assert.deepEqual(a.predictions.slice(0,hit+1),b.predictions.slice(0,hit+1));
    const different=(x,y)=>x.some((u,i)=>Math.abs(u-y[i])>1e-4);
    assert(different(a.predictions[hit+1].slice(1),b.predictions[hit+1].slice(1)));
    assert(different(a.actions.slice(hit+1,hit+5),b.actions.slice(hit+1,hit+5)));
    console.log(n+' link(s), '+(worker?'Ipopt':'local')+', opposite impulses, peak tilts '+
      a.peak.toFixed(1)+'° and '+b.peak.toFixed(1)+'°, '+a.actions.length+' MPC updates each.');
  }
}

// Same search proposals, sensors and process draws. Change only the input
// noise. At tick zero the state and request must match. Saturation can
// mask a draw. Compare the first interval where the delivered forces differ
// and the next update when the controller learns of the difference.
async function noisyStart(input){
  const o=configuration(5);
  o.levels.input=input;
  const ctrl=continuous(o,local,{wall:false}),out=[];
  try{
    for(let k=0;k<4;k++){
      await ctrl.control();
      const {force,request,forecast}=ctrl.status;
      out.push({force,request,future:forecast.controls.slice()});
      ctrl.finish();
    }
    return out;
  }finally{ctrl.dispose();}
}
const quiet=noisyStart(0),normal=noisyStart(.3);
const [a,b]=await Promise.all([quiet,normal]);
const changed=a.findIndex((r,i)=>r.force!==b[i].force);
assert(changed>=0&&changed<a.length-1);
for(let i=0;i<=changed;i++)assert.deepEqual(a[i].future,b[i].future);
assert.notDeepEqual(a[changed+1].future,b[changed+1].future);
assert(Math.abs(a[changed+1].request-b[changed+1].request)>1e-4);
console.log('Five-link commands changed with motor noise under identical search proposals.');

// Repeated full-strength impacts can invalidate every screened free-flight
// proposal. Rail contact resolves the physical impact. MPC must continue.
const o=configuration(1);
const ctrl=continuous(o,local,{wall:false});
for(let k=0;k<120;k++){
  await ctrl.control();
  if(k%10===0)assert(ctrl.tap({target:k%30===0?'tip':'cart',jx:k%40?12:-12},.01));
  ctrl.finish();
  assert.equal(ctrl.status.plans,k+1);
  assert(Math.abs(ctrl.status.x[0])<=o.c.rail);
}
assert(ctrl.status.contacts>0);
ctrl.dispose();
console.log('Replanned through repeated rail contacts.');
