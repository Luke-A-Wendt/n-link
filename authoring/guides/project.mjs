// Make a single-shooting open-loop path in the site's JS arithmetic.
// The small corrections absorb differences in floating-point evaluation order.
import {readFileSync,writeFileSync} from 'node:fs';
import assert from 'node:assert/strict';
import {problem,seedPlan,swingPreset} from '../../pendulum/control-model.js';
const [source,destination]=process.argv.slice(2);
const raw=JSON.parse(readFileSync(source,'utf8'));
const n=raw.states[0].length/2-1;
const p={...swingPreset(n),samples:141,seconds:14,steps:160,strict:true,
         target:0,tilt:0,velocity:0,rail:2.1+.45*n,speed:3+.75*n,spin:6+.95*n,
         force:22*n+5,slew:130*n,effort:.018};
const project=a=>seedPlan(problem(p,a));
const {states,controls:force}=project(raw);
const deviation=(a,b)=>Math.max(...a.map((x,i)=>Math.abs(x-b[i])));
const guide={variant:n+'.2',nodes:states.length,time:raw.time,
             cart:states.map(x=>x[0]),angles:states.map(x=>x.slice(1,n+1)),force,states};
const again=project(guide);
const adjustment=deviation(force,raw.force);
const endpoint=deviation(states.at(-1),raw.states.at(-1));
assert(adjustment<1e-5 && endpoint<1e-7);
assert(deviation(again.controls,force)<1e-5);
assert(deviation(again.states.at(-1),raw.states.at(-1))<1e-7);
console.log('Projected guide, peak force correction',adjustment,'endpoint error',endpoint);
writeFileSync(destination,JSON.stringify(guide)+'\n');
