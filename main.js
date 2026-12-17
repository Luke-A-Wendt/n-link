import {problem,seedPlan,optimize,metrics} from './pendulum/control-model.js';
import {makePlant} from './pendulum/plant.js';
import {preset,audit} from './pendulum/config.js';
import {mpc} from './pendulum/feedback.js';
import {rig,featured} from './pendulum/rig.js';
import {num,dashboard,verification} from './pendulum/readouts.js';
import {telemetry} from './pendulum/plots.js';
import {keepSolversWarm} from './solver/solve.js';
import {liveDispatch} from './solver/live-dispatch.js';
import {testRun,table} from './pendulum/ensemble.js';
import {options,basic} from './pendulum/settings.js';

const $=id=>document.getElementById(id),put=(id,s)=>$(id).textContent=s;
const archives=new Map(),query=new URLSearchParams(location.search);
let model,source,record,cursor=0,live=false,work=null,replaying=false,paused=false,nextStep=false,queued=0;
let trialsBusy=false;
let waitResolve,timer,version=0,deadline=0,speed=-1,animationTick=0;
const time=()=>performance.now(),yieldUI=()=>new Promise(r=>setTimeout(r,0));
function message(v,warn=false){
  put('status',v);$('status').classList.toggle('warn',warn);
  $('statusLamp').dataset.warn=String(warn);
}
function read(){
  const c={...model};
  for(const k of basic)c[k]=k==='engine'?$(k).value:+$(k).value;
  c.steps=c.samples-1+Math.round(c.hold*(c.samples-1)/c.seconds);
  return c;
}
function controls(){
  const busy=!!work,interactive=!!record&&(!busy||live);
  $('controls').disabled=busy||!model;
  for(const id of ['run','plan'])$(id).disabled=busy||!model;
  for(const id of ['plan','run'])$(id).hidden=busy;
  $('reset').disabled=busy;
  for(const b of $('links').children)b.disabled=busy;
  $('stop').hidden=!busy;
  $('play').disabled=!interactive;
  $('seek').disabled=busy||!record;
  $('back').disabled=busy||!record||cursor===0;
  $('step').disabled=!interactive||live&&!paused||!live&&cursor>=maxCursor();
  $('push').disabled=!live||!!queued||cursor>=record?.c.steps;
  put('push',queued?'Push queued':'Push cart');
  $('download').disabled=busy;
  $('trialRun').disabled=busy||!record;
  $('trialRun').hidden=trialsBusy;
  $('trialCancel').hidden=!trialsBusy;
  for(const id of ['multiplier','trialsN','trialPush'])$(id).disabled=busy;
  if(record)put('kickLabel','Push +'+record.c.kick+' m/s at '+num((Math.round(.35*record.c.N)+1)*record.c.dt)+' s');
  put('play',live?paused?'Resume':'Pause':replaying?'Pause':record?.sim?'Replay':'Play');
}
const maxCursor=()=>record?.sim?.closed.controls.length??record?.c.N??0;
function haltReview(){
  animationTick++;replaying=false;deadline=0;
}
function clear(){
  haltReview();cursor=0;record=null;
  $('checks').hidden=$('loop').hidden=$('ghostLabel').hidden=true;
  $('trialReport').replaceChildren();put('trialStatus','The nominal solve runs once. Trials run at full speed without playback.');
  $('stage').replaceChildren();$('plots').replaceChildren();$('score').replaceChildren();
  $('seek').value=0;put('clock','—');put('stepRead','');put('forceRead','');put('mode','Ready');
  controls();
}
function interval(){
  const c=read(),dt=c.seconds/(c.samples-1);
  $('horizon').max=Math.max(1,c.samples-1);
  put('interval',$('settings').checkValidity()&&c.steps<=1024?
    num(dt*1000,2)+' ms budget · '+num(dt*c.horizon,2)+' s forecast · '+c.steps+' actions':
    'Use 6–512 samples, look-ahead ≤ samples − 1 and at most 1,024 actions.');
}
function drawBase(c){
  const chart=rig(c);
  $('stage').innerHTML=chart.background+'<g id="route"></g><g id="pose"></g>';
  return chart;
}
function setupPlan(c,o,seed){
  const result=audit(c,seed);
  if(!result.pass)throw Error('Initial path failed independent verification. Try Reset preset.');
  const g=drawBase(c);
  record={c,o,g,seed,initial:result,test:result,sim:null,forecasts:[],plan:{best:seed,history:[seed.cost],attempts:[],reason:'Verified start'}};
  cursor=featured(c,seed);
  plotPlan();verification(record);display(cursor);
}
function plotPlan(){
  const {c,g,plan:{best}}=record;
  // This trace uses the same physical RK4 substeps as the safety check.
  const tips=[g.tip(best.states[0])],at=[0];
  best.controls.forEach((u,i)=>{
    c.plant.step(best.states[i],u,c.dt,z=>tips.push(g.tip(z)));
    at.push(tips.length-1);
  });
  Object.assign(record,{tips,at});
}
function preview(){
  if(!source||work)return;
  clearTimeout(timer);clear();interval();
  if(!$('settings').checkValidity()||read().steps>1024){message($('interval').textContent,true);return;}
  const o=read();
  try{
    const c=problem(o,source);
    const g=drawBase(c);
    $('pose').innerHTML=g.pose(c.initial,1,null,0);
    const seed=seedPlan(c);
    setupPlan(c,o,seed);put('mode','Verified start');
    message('Preview of a feasible swing. Play from rest or run MPC and push the cart during the swing.');
  }catch(e){put('mode','Check settings');message(e.message,true);}
  controls();
}
async function choose(n,initial=false){
  if(work)return;
  const id=++version;
  clearTimeout(timer);source=null;model=null;clear();
  const engine=initial&&['cpu','gpu','webgl','webgpu'].includes(query.get('engine'))?query.get('engine'):$('engine').value;
  for(const b of $('links').children)b.setAttribute('aria-pressed',String(+b.textContent===n));
  const url=new URL(location.href);url.searchParams.set('links',n);
  if(!initial)for(const k of ['samples','seconds','horizon'])url.searchParams.delete(k);
  history.replaceState(null,'',url);
  message('Preparing the '+n+'-link model…');put('mode','Preparing swing');
  try{
    if(!archives.has(n)){
      const res=await fetch(new URL('./pendulum/guides/'+n+'.json',import.meta.url));
      if(!res.ok)throw Error('Could not load the local guide. Check the site files and retry.');
      archives.set(n,await res.json());
    }
    if(id!==version)return;
    source=archives.get(n);
    model={...preset(n,source),engine};
    if(initial){
      const steps=Number(query.get('samples')),duration=Number(query.get('seconds')),look=Number(query.get('horizon'));
      if(Number.isInteger(steps)&&steps>=6&&steps<=512)model.samples=steps;
      if(duration>=1&&duration<=40)model.seconds=duration;
      model.horizon=Math.min(model.samples-1,Number.isInteger(look)&&look>0?look:model.horizon);
    }
    for(const k of basic)$(k).value=model[k];
    $('push').title='Add +'+model.kick+' m/s to both trials at the end of the next control interval.';
    $('controls').disabled=false;preview();
  }catch(e){if(id===version){put('mode','Unable to load');message(e.message,true);controls();}}
}
function changed(){
  if(!model||work)return;
  clearTimeout(timer);clear();interval();message('Checking the new settings…');timer=setTimeout(preview,420);
}
function pose(t,s=1){
  const {g,sim,c,plan,plant}=record,L=sim?c.length:1;
  function at(path){
    if(!path?.states[t])return null;
    if(!t||s>=1)return path.states[t];
    // Interpolate by integrating the actual held force. Velocity kicks at
    // the endpoint do not change any Cartesian position or joint angle.
    return (sim?plant:c.plant).step(path.states[t-1],path.controls[t-1],c.dt*s);
  }
  const path=sim?.closed||plan.best;
  const u=t?path.controls[t-1]:0;
  $('pose').innerHTML=g.pose(at(path),L,sim&&$('ghost').checked?at(sim.replay):null,u);
  put('clock',((t?t-1+s:0)*c.dt).toFixed(2)+' / '+(sim?c.steps*c.dt:c.seconds).toFixed(2)+' s');
}
function display(t,begin=false){
  if(!record)return;
  const {c,plan,sim,g,tips,at,forecasts}=record;
  t=Math.max(0,Math.min(t,maxCursor()));cursor=t;
  const past=sim?sim.closed.states.slice(Math.max(0,t-24),t+1):null;
  const path=sim?(forecasts[t-1]||tips.slice(0,at[c.H]+1)):tips.slice(at[t]);
  $('route').innerHTML=g.routes(past||[],sim?c.length:1,path,false,sim?null:tips.slice(Math.max(0,at[t]-145),at[t]+1));
  $('ghostLabel').hidden=!sim;
  put('pathKey',sim?'Forecast':'Planned path');
  $('seek').max=sim?(live?c.steps:maxCursor()):c.N;$('seek').value=t;
  put('stepRead',t+' / '+(sim?c.steps:c.N));
  const u=t?(sim?.closed||plan.best).controls[t-1]:0;
  put('forceRead',num(u,2)+' N');
  if(!begin)pose(t);
  dashboard(record,t);
  telemetry($('plots'),c,plan.best,sim,t,work?null:seek);
  if(!work)controls();
}
function seek(t){
  if(!work&&record){haltReview();display(t);put('mode',record.sim?'MPC review':'Open loop');}
}
function pace(t,start,valid,signal){
  const factor=+$('pace').value,now=time(),dt=record.c.dt*1000;
  const period=factor?dt/factor:0;
  if(factor!==speed||!deadline||now-deadline>period)deadline=start;
  speed=factor;deadline=Math.max(now,deadline+period);
  const span=deadline-now;
  if(span<=1||paused){pose(t);return live&&factor?Promise.resolve():yieldUI();}
  return new Promise(resolve=>{
    let id;
    const done=()=>{cancelAnimationFrame(id);signal?.removeEventListener('abort',done);resolve()};
    const draw=clock=>{
      if(!valid()){done();return;}
      const fraction=Math.max(0,Math.min(1,(clock-now)/span));
      pose(t,fraction);
      if(fraction>=1)done();else id=requestAnimationFrame(draw);
    };
    id=requestAnimationFrame(draw);signal?.addEventListener('abort',done,{once:true});
  });
}
async function review(){
  if(!record||work)return;
  if(replaying){haltReview();display(cursor);put('mode','Paused');return;}
  const token=++animationTick;
  replaying=true;deadline=0;
  if(cursor===maxCursor()||$('mode').textContent==='Verified start'||$('mode').textContent==='Optimized plan')display(0);
  put('mode',record.sim?'MPC replay':'Open loop');controls();
  while(cursor<maxCursor()&&token===animationTick){
    const start=time(),t=cursor+1;display(t,true);
    await pace(t,start,()=>animationTick===token);
  }
  if(token===animationTick){haltReview();controls();put('mode','Review');}
}
async function block(signal){
  if(paused&&!nextStep)await new Promise(resolve=>{
    const wake=()=>{signal.removeEventListener('abort',wake);waitResolve=null;resolve()};
    waitResolve=wake;signal.addEventListener('abort',wake,{once:true});
  });
  nextStep=false;signal.throwIfAborted();
}
function liveMode(){
  live=true;paused=false;nextStep=false;deadline=0;controls();
  const {c}=record;
  record.plant=makePlant(c.links,{massScale:c.mass,lengthScale:c.length,drag:c.drag});
  put('mode','Live MPC');$('push').disabled=false;
  put('actionHint','Push adds +'+c.kick+' m/s to both trials. Pause to inspect a replan or advance one sample.');
  message('The controller sees noisy instruments. The fixed commands receive the same physical disturbances.');
  $('lab').scrollIntoView?.({block:'nearest',behavior:'instant'});
}
async function update(data,signal){
  const {t,total,closed,replay,updates,entry,forecast}=data;
  const begin=time()-entry.ms;
  record.sim={closed,replay,updates,stopped:'Stopped by user'};
  record.forecasts.push(forecast.states.slice(0,record.c.H+1).map(z=>record.g.tip(z,entry.parameters?.[1]??1)));
  const a=entry.attempts.at(-1);
  put('mode',paused?'Paused':a?'MPC · '+entry.ms.toFixed(1)+' ms'+(entry.missed?' · late':''):'First command');
  put('push','Push cart');$('push').disabled=t>=total;
  display(t,true);
  if(a){
    put('actionHint',a.backend+' · '+a.inner+' iterations · '+(a.converged?'converged':'inexact')+'. '+(entry.kick?'Push applied. ':'')+'Push adds +'+record.c.kick+' m/s.');
  }
  await pace(t,begin,()=>!signal.aborted,signal);
  signal.throwIfAborted();
  if(t<total&&!closed.violations)await block(signal);
}
async function run(feedback,ensemble=false){
  if(work||!model)return;
  clearTimeout(timer);
  if(!$('settings').reportValidity())return;
  if(read().steps>1024){message('Use a shorter hold or fewer samples. The run exceeds 1,024 actions.',true);return;}
  haltReview();
  const o=read();
  if(!record||JSON.stringify(record.o)!==JSON.stringify(o))preview();
  if(!record)return;
  const {c,seed}=record;
  trialsBusy=ensemble;
  $('trialReport').replaceChildren();record.trials=[];
  put('trialStatus',ensemble?'Solving a nominal trajectory for the trials…':'The nominal solve runs once. Trials run at full speed without playback.');
  work=new AbortController();const {signal}=work;
  const release=keepSolversWarm();
  record.wall=undefined;record.sim=null;record.forecasts=[];record.plan={best:seed,history:[seed.cost],attempts:[],reason:'Verified start'};record.test=record.initial;
  plotPlan();verification(record);controls();display(featured(c,seed));
  try{
    if(o.engine!=='cpu'){
      if(!deviceReady)inspectDevice();
      const device=await deviceReady;
      signal.throwIfAborted();
      if(!device?.key){
        deviceReady=null;
        throw Error('GPU ADMM is unavailable. Select Ipopt to solve on the CPU or retry the graphics check.');
      }
      c.engine=device.key;
    }
    const start=time();
    const plan=await optimize(c,seed,c.outer,{signal,notify:({i,best})=>{
      put('mode','Planning · '+(i+1)+' / '+c.outer);message('Solving the nominal swing. Best feasible cost '+num(best.cost,4)+'.');
      put('actionHint','Solving open-loop QP '+(i+1)+' of '+c.outer+'. The solver runs on this device.');
    }});
    record.wall=time()-start;
    const test=audit(c,plan.best);
    if(!test.pass)throw Error('Path verification failed. No new commands were issued.');
    Object.assign(record,{test,plan});plotPlan();verification(record);display(featured(c,plan.best));
    put('mode','Optimized plan');
    const last=plan.attempts.at(-1);
    if(ensemble){
      const count=+$('trialsN').value,factor=+$('multiplier').value,withPush=$('trialPush').checked;
      if(!count||!Number.isFinite(factor))throw Error('Choose the noise scale and number of trials.');
      for(let i=0;i<count;i++){
        put('mode','Trial '+(i+1)+' / '+count);
        const trial=await testRun(record,i,factor,withPush,signal,({t,total})=>{
          if(t===1||t%10===0)put('trialStatus','Trial '+(i+1)+' / '+count+' · '+t+' / '+total+' commands · '+last.backend);
        });
        record.trials.push(trial);
        $('trialReport').innerHTML=table(record.trials);
        signal.throwIfAborted();
      }
      const note=last.backend+' · '+factor+'× noise · '+(withPush?'push +'+c.kick+' m/s':'no push')+'. Full results are included in the run export.';
      put('trialStatus',note);put('mode','Optimized plan');message('Disturbance trials complete. The display shows the common nominal plan.');
      return;
    }
    if(!feedback){
      message(last.backend+' · '+(plan.history.length-1)+' accepted steps. The path passed all physical checks. '+plan.reason+'. Press Play to see the swing.');
      return;
    }
    liveMode();
    const simulation=await mpc(c,plan.best,{signal,kick:()=>{const push=queued;queued=0;return push;},notify:data=>update(data,signal)});
    record.sim=simulation;
    const {closed,replay,stopped,updates}=simulation;
    const rms=v=>num(metrics(c,v,plan.best).rms,3)+'°';
    const matched=closed.states.length===replay.states.length;
    const maxEnd=Math.max(...closed.states.at(-1).slice(1,c.d).map(x=>Math.abs(x-Math.PI/2)*180/Math.PI));
    const endText=maxEnd>2?'The chain missed the 2° upright test.':'All links finished within 2° of upright.';
    const late=updates.filter(a=>a.missed).length;
    message((stopped||endText)+' RMS angle tracking error '+rms(closed)+' with MPC'+(matched?' and '+rms(replay)+' with fixed commands.':'. Fixed replay diverged.')+' '+late+' late replans out of '+Math.max(0,updates.length-1)+'.',!!stopped||maxEnd>2||late>0);
    put('mode',stopped?'Stopped':'MPC review');
  }catch(e){
    if(ensemble)put('trialStatus',signal.aborted?'Trials stopped. Completed results retained.':e.message);
    message(signal.aborted?'Stopped. The verified plan and completed commands are available for review.':e.message||String(e),!signal.aborted);
    put('mode',signal.aborted?'Stopped':'Solve interrupted');
  }finally{
    release();trialsBusy=false;work=null;queued=0;live=false;paused=false;nextStep=false;deadline=0;controls();display(cursor);
    put('actionHint',record.sim?'Review the run with the slider. Each frame shows the solution available at that command.':'MPC solves the open-loop swing first, then revises the force after every measurement.');
  }
}
$('play').onclick=()=>{
  if(!live){void review();return;}
  paused=!paused;deadline=0;nextStep=false;
  put('mode',paused?'Paused':'Live MPC');controls();waitResolve?.();
};
$('step').onclick=()=>{if(live&&paused){nextStep=true;waitResolve?.();}else seek(cursor+1);};
$('back').onclick=()=>seek(cursor-1);
$('push').onclick=()=>{if(live){queued=record.c.kick;controls();}};
$('stop').onclick=()=>work?.abort();
$('seek').oninput=()=>seek(+$('seek').value);
$('ghost').onchange=()=>{if(record)pose(cursor);};
$('reset').onclick=()=>choose(+(model?.links||$('links').querySelector('[aria-pressed=true]')?.textContent||3));
$('settings').onsubmit=e=>e.preventDefault();
$('settings').addEventListener('input',changed);
$('engine').onchange=()=>{const url=new URL(location.href);url.searchParams.set('engine',$('engine').value);history.replaceState(null,'',url);inspectDevice();changed();};
$('trialRun').onclick=()=>run(false,true);$('trialCancel').onclick=()=>work?.abort();
$('plan').onclick=()=>run(false);$('run').onclick=()=>run(true);
$('download').onclick=()=>{
  if(!record)return;
  const {o,plan,sim,test,wall,forecasts}=record;
  const data=JSON.stringify({options:o,plan,simulation:sim,audit:test,nominalMs:wall,trials:record.trials,predictedTipsInSVG:forecasts},null,2);
  const url=URL.createObjectURL(new Blob([data],{type:'application/json'}));
  const a=document.createElement('a');a.href=url;a.download='swing-'+o.links+'-link.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);
};
options(()=>({...model,...read()}),patch=>{Object.assign(model,patch);clearTimeout(timer);preview();});
for(let i=1;i<=7;i++){
  const b=document.createElement('button');b.textContent=i;b.type='button';b.setAttribute('aria-label',i+' link'+(i===1?'':'s'));b.onclick=()=>choose(i);$('links').append(b);
}
let deviceReady,deviceDispatch;
function inspectDevice(){
  const engine=$('engine').value;
  deviceDispatch?.dispose();deviceDispatch=null;deviceReady=null;
  if(engine==='cpu'){put('plannerDevice','CPU · Ipopt in WebAssembly');return;}
  deviceDispatch=liveDispatch(info=>{
    put('plannerDevice',info.probing?'Checking GPU…':info.key?[info.label,info.adapter,info.kernel].filter(Boolean).join(' · '):
      'GPU unavailable. '+info.note+' Choose Ipopt for CPU solves.');
  });
  deviceReady=deviceDispatch.select(engine==='gpu'?'auto':engine);
}
window.addEventListener('pagehide',e=>{work?.abort();haltReview();if(!e?.persisted)deviceDispatch?.dispose();});
void choose(/^[1-7]$/.test(query.get('links'))?+query.get('links'):3,true).then(()=>{if(model)inspectDevice();});
