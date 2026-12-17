// Test the observer at its measurement boundary, then through the live MPC.
// Run with Node 22+ from the repository root.
import assert from 'node:assert/strict';
import {configuration,continuous} from '../../pendulum/continuous.js';
import {instruments} from '../../pendulum/instruments.js';
import {advance} from '../../pendulum/contact.js';
const local=Object.assign(()=>assert.fail('unexpected QP'),{available:()=>false});
const norm=a=>Math.hypot(...a);
const distance=(a,b)=>norm(a.map((v,i)=>v-b[i]));
let worst=0;
for(let n=1;n<=7;n++){
  const o=configuration(n),{c,levels}=o,{plant,d,dt,initial}=c;
  levels.observer=true;
  const kf=instruments(c);
  // A full-state packet would make the observability test meaningless.
  assert.throws(()=>kf.observe(initial,0,levels),RangeError);
  // An unknown velocity injection at the end of one sample is invisible
  // at that instant. Subsequent coordinate observations must reveal it.
  const fixed={...levels,filter:false,process:initial.map((_,i)=>i>=d?.06:0)};
  const start=kf.observe(initial.slice(0,d),0,fixed);
  assert.deepEqual(start.estimate,initial);
  let x=initial.map((v,i)=>i>=d?.03*Math.cos(i):v),reading;
  for(let k=0;k<5;k++){
    x=plant.step(x,0,dt);
    reading=kf.observe(x.slice(0,d),0,fixed);
    assert.equal(reading.innovation.length,d);
    assert.deepEqual(reading.parameters,[1,1,0]);
    assert(reading.filtered);
  }
  const err=distance(reading.estimate.slice(d),x.slice(d));
  worst=Math.max(worst,err);assert(err<.001,err);
  // Quiet position sensors, known impacts, free rotation.
  const quiet={...levels,process:initial.map(()=>0),sensor:initial.map(()=>0)};
  kf.reset();x=initial.slice();
  for(let j=0;j<7;j++){
    const e={at:.037,target:j%n+1,jx:.38,jy:-.15};
    const force=j-3;
    x=plant.step(plant.impulse(plant.step(x,force,e.at),e),force,dt-e.at);
    const hit=kf.observe(x.slice(0,d),force,quiet,[e]);
    assert(distance(x,hit.estimate)<1e-9);
  }
  // At contact no direct rate sample exists to reset to.
  const near=initial.slice();near[0]=c.rail-.025;near[d]=2;
  kf.reset(near);
  const after=advance(plant,near,0,dt,c.rail);
  const contact=kf.observe(after.state.slice(0,d),0,quiet);
  assert.equal(contact.reason,'contact');
  assert.deepEqual(contact.estimate,after.state);
  // Two identical histories. Give one chain enormous rate-sensor errors.
  // They must have exactly the same controls while the observer is on.
  const other=configuration(n);
  other.levels.observer=true;
  other.levels.sensor.fill(4,d);
  const pair=[o,other].map(settings=>continuous(settings,local,{wall:false}));
  const [a,b]=pair.map(ctrl=>ctrl.status);
  for(let tick=0;tick<13;tick++){
    if(tick===6)levels.filter=other.levels.filter=false;
    if(tick===8)levels.filter=other.levels.filter=true;
    if(tick===10)levels.observer=other.levels.observer=false;
    if(tick===11)levels.observer=other.levels.observer=true;
    for(const ctrl of pair){
      await ctrl.control();
      const r=ctrl.status;
      assert.equal(r.tick,tick);
      assert.equal(r.measurement.length,tick===10?2*d:d);
      assert.deepEqual(r.forecast.states[0],r.estimate);
      assert(r.estimate.every(Number.isFinite));
      if(tick)assert.deepEqual(r.series.at(-1).rates,r.estimate.slice(d));
      if(tick===3)assert(ctrl.tap({target:'tip',jx:.35},.04));
    }
    if(tick<10){
      assert.deepEqual(a.estimate,b.estimate);
      assert.deepEqual(a.forecast.controls,b.forecast.controls);
    }
    if(tick===10){
      assert.deepEqual(a.measurement.slice(0,d),b.measurement.slice(0,d));
      assert.notDeepEqual(a.measurement.slice(d),b.measurement.slice(d));
      for(const r of [a,b])assert.deepEqual(r.estimate.slice(d),r.measurement.slice(d));
    }
    pair.forEach(ctrl=>ctrl.finish());
  }
  pair.forEach(ctrl=>ctrl.dispose());
}
console.log('Velocity observer verified on 1–7 links. Largest numerical recovery error',worst);
