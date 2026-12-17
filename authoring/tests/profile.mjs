// Reproducible disturbance study. Run from the site root with
// node authoring/tests/profile.mjs [count=5] [links=1,2,3,4,5,6,7] [--observer] [--ipopt] [--factor=1]
// The default is the local nonlinear MPC controller. With --ipopt, await a real
// Ipopt replan on each MPC update. Neither configuration times the GPU.
import assert from 'node:assert/strict';
import {configuration,continuous,tilt} from '../../pendulum/continuous.js';
import {noiseScales} from '../../pendulum/estimator.js';
import {trialConfig} from '../../pendulum/ensemble.js';

const args=process.argv.slice(2).filter(k=>!k.startsWith('--'));
const count=Number(args[0]||5),chains=(args[1]||'1,2,3,4,5,6,7').split(',').map(Number);
assert(Number.isSafeInteger(count)&&count>0);
const ipopt=process.argv.includes('--ipopt');
const observer=process.argv.includes('--observer');
const solve=ipopt?(await import('./engine.mjs')).solve:Object.assign(()=>assert.fail('Unexpected QP'),{available:()=>false});
const factor=Number(process.argv.find(a=>a.startsWith('--factor='))?.slice(9)??1);
assert(Number.isFinite(factor)&&factor>=0);
const firstSeed=1024;
const horizon=20;
const round=v=>+v.toFixed(3);
let shared;
console.log(JSON.stringify({engine:ipopt?'Ipopt':'iLQR',firstSeed,count,horizon,factor,observer}));

function scales(o){
  const {levels,c}=o;
  const profile=['positionNoise','orientationNoise','stateNoise','angleNoise','cartSensor','angleSensor','speedSensor','rateSensor','inputNoise','mass','length','drag'];
  const values=profile.map(k=>c[k]);
  shared??=values;
  assert.deepEqual(values,shared);
  assert(values.every(v=>v>0));
  assert([...levels.process,...levels.sensor,levels.input].every(v=>v>0));
  assert.equal(levels.input,c.inputNoise);
  for(const dt of [.05,.1]){
    const raw=noiseScales({...c,dt});
    assert.deepEqual(raw.sensor,levels.sensor);
    assert.deepEqual(raw.process,levels.process.map(v=>v*Math.sqrt(dt)));
    const muted=noiseScales(trialConfig({...c,dt},0,0));
    assert([...muted.process,...muted.sensor,muted.input].every(v=>v===0));
  }
}
async function run(o,initial){
  const {c}=o,ctrl=continuous(o,solve,{initial,wall:false,now:()=>0}),r=ctrl.status;
  const length=Math.round(horizon/c.dt);
  let near=0,span=0,best=0,balanced=false,first=null,peak=180;
  for(let k=0;k<length;k++){
    await ctrl.control();ctrl.finish();
    assert(r.x.every(Number.isFinite));
    assert.equal(r.failures,0);
    assert.equal(r.plans,k+1);
    const angle=tilt(c,r.x);
    peak=Math.min(peak,angle);
    if(angle<2){
      first??=(k+1)*c.dt;
      near++;span++;best=Math.max(best,span);
    }else span=0;
    if(r.mode==='Balancing')balanced=true;
  }
  assert.equal(r.attempts,ipopt?length:0);
  ctrl.dispose();
  return {reached:near>0,balanced,first,held2:best*c.dt>=2,held5:best*c.dt>=5,near:near*c.dt,
    bestTilt:round(peak),longest:round(best*c.dt)};
}
for(const n of chains){
  const o=configuration(n);
  o.levels.observer=observer;
  if(ipopt)o.c.engine='cpu';
  scales(o);
  // Scale stochastic amplitudes, leaving the physical model unchanged.
  for(const k of ['sensor','process'])o.levels[k]=o.levels[k].map(v=>factor*v);
  o.levels.input*=factor;
  const down=[];
  for(let i=0;i<count;i++){
    o.c.seed=firstSeed+i;
    down.push(await run(o,'down'));
  }
  function mean(items,k){return round(items.reduce((sum,s)=>sum+s[k],0)/count);}
  console.log(JSON.stringify({links:n,within2deg:down.filter(t=>t.reached).length,
    balanced:down.filter(t=>t.balanced).length,held2s:down.filter(t=>t.held2).length,
    held5s:down.filter(t=>t.held5).length,meanNearSeconds:mean(down,'near'),
    bestTilt:down.map(t=>t.bestTilt),longest:down.map(t=>t.longest)}));
}
