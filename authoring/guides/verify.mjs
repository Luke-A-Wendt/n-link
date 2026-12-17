// Verify the guide files with the actual nonlinear integrator.
// If an Atlas checkout is available, pass its static root to repeat the baseline.
import {readFileSync} from 'node:fs';
import assert from 'node:assert/strict';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
import {makePlant} from '../../pendulum/plant.js';

const legacy=process.argv[2];
const load=name=>import(pathToFileURL(resolve(legacy,name)).href);
const old=legacy?await load('pendulum/control-model.js'):null;
const read=url=>JSON.parse(readFileSync(url,'utf8'));
const maxDiff=(x,y)=>Math.max(...x.map((v,j)=>Math.abs(v-y[j])));
function evaluate(n,{states,controls},tag){
  const plant=makePlant(n),d=n+1;
  const initial=[0,...Array(n).fill(-Math.PI/2),...Array(d).fill(0)];
  const target=initial.map(x=>-x);
  let p=0,v=0,w=0,slew=0,defect=0,maxAngleStep=0;
  const observe=z=>{
    p=Math.max(p,Math.abs(z[0]));
    v=Math.max(v,Math.abs(z[d]));
    w=Math.max(w,...z.slice(d+1).map(Math.abs));
  };
  assert.equal(states.length,controls.length+1);
  assert(maxDiff(initial,states[0])<1e-12);
  let forward=initial;
  for(let k=0;k<controls.length;k++){
    assert.equal(states[k].length,2*d);
    const next=plant.step(states[k],controls[k],.1,observe);
    defect=Math.max(defect,maxDiff(next,states[k+1]));
    forward=plant.step(forward,controls[k],.1);
    slew=Math.max(slew,Math.abs(controls[k]-(controls[k-1]??0))/.1);
    maxAngleStep=Math.max(maxAngleStep,maxDiff(states[k].slice(1,d),states[k+1].slice(1,d)));
  }
  const peak=Math.max(...controls.map(Math.abs));
  const rms=Math.sqrt(controls.reduce((s,x)=>s+x*x,0)/controls.length);
  const end=maxDiff(states.at(-1),target);
  const replay=maxDiff(forward,target);
  assert(defect<1e-9,'Dynamics defect');
  if(tag==='new'){
    assert.equal(controls.length,140);
    assert(end<1e-7&&Math.abs(controls.at(-1))<1e-5,'Terminal match');
    assert(maxAngleStep<1,'Large angular change');
    assert(p<2.1+.45*n&&v<3+.75*n&&w<6+.95*n,'Substep limit');
    assert(peak<22*n+5&&slew<130*n,'Actuator limit');
  }
  const row=[p,v,w,peak,rms,slew,maxAngleStep].map(value=>value.toFixed(4));
  console.log([n,tag,...row,...[defect,end,replay].map(value=>value.toExponential(3))].join(','));
  return {v,peak,rms,slew};
}

console.log('links,guide,travel_m,speed_m_s,spin_rad_s,force_N,rms_force_N,slew_N_s,node_angle_delta_rad,defect,terminal,raw_replay_terminal');
for(let n=1;n<=7;n++){
  let baseline;
  if(old){
    const path=resolve(legacy,'pendulum/runs/'+n+'.2.json');
    const model=old.problem(old.swingPreset(n),read(path));
    baseline=evaluate(n,old.seedPlan(model),'old');
  }
  const guide=read(new URL('../../pendulum/guides/'+n+'.json',import.meta.url));
  assert.equal(guide.nodes,141);
  assert(guide.time.every((t,i)=>t===i/10));
  for(const [k,x] of guide.states.entries()){
    assert.equal(x[0],guide.cart[k]);
    assert.deepEqual(x.slice(1,n+1),guide.angles[k]);
  }
  const actual=evaluate(n,{states:guide.states,controls:guide.force},'new');
  if(old)for(const key of ['v','peak','rms','slew'])assert(actual[key]<baseline[key],n+' links '+key);
}
