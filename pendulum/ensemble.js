// Sequential trials reuse a warmed worker. Each trial gets its own estimator,
// optimizer window, two plant trajectories and independent random streams.
import {mpc} from './feedback.js';
import {metrics} from './control-model.js';
import {num,percentile} from './readouts.js';
export function trialConfig(c,id,scale){
  const options={...c,seed:(c.seed+id)>>>0};
  for(const k of ['positionNoise','orientationNoise','stateNoise','angleNoise','inputNoise','cartSensor','angleSensor','speedSensor','rateSensor'])options[k]*=scale;
  return options;
}
export async function testRun(d,id,scale,push,signal,notify,solve){
  const c=trialConfig(d.c,id,scale),at=Math.round(.35*c.N);
  const sim=await mpc(c,d.plan.best,{solve,signal,kick:({t})=>push&&t===at?c.kick:0,notify});
  const {closed,replay,updates,stopped}=sim;
  const tilt=Math.max(...closed.states.at(-1).slice(1,c.d).map(v=>Math.abs(v-Math.PI/2)))*180/Math.PI;
  const times=updates.slice(1).map(a=>a.ms);
  const success=!stopped&&!closed.violations&&tilt<=2&&updates.length===c.steps;
  return {seed:c.seed,scale,kick:push?c.kick:0,kickTime:push?(at+1)*c.dt:null,commands:updates.length,
    success,stopped,tilt,violations:closed.violations,rms:metrics(c,closed,d.plan.best).rms,
    fixed:closed.states.length===replay.states.length?metrics(c,replay,d.plan.best).rms:null,
    p95:percentile(times,.95),max:times.length?Math.max(...times):null,late:updates.filter(e=>e.missed).length,replans:times.length};
}
export function table(rows){
  if(!rows.length)return '';
  const wins=rows.filter(r=>r.success).length;
  const total=k=>rows.reduce((s,r)=>s+r[k],0);
  const row=r=>'<tr><td>'+r.seed+'</td><td class="'+(r.success?'ok':'bad')+'">'+(r.stopped?'Stopped at '+r.commands:r.success?'Upright':'Missed')+'</td><td>'+num(r.rms,3)+'°</td><td>'+num(r.fixed,2)+'°</td><td>'+num(r.tilt,3)+'°</td><td>'+num(r.p95)+' ms</td><td>'+r.late+' / '+r.replans+'</td></tr>';
  return '<p><b>'+wins+' of '+rows.length+' reached upright</b> · '+total('late')+' late replans out of '+total('replans')+'.</p><div class="trialTable"><table><thead><tr><th>Seed</th><th>Result</th><th>MPC RMS</th><th>Fixed RMS</th><th>Final tilt</th><th>p95</th><th>Late</th></tr></thead><tbody>'+rows.map(row).join('')+'</tbody></table></div>';
}
