import {configuration,continuous,tilt} from './pendulum/continuous.js';
import {rig} from './pendulum/rig.js';
import {noiseMixer} from './pendulum/noise-mixer.js';
import {scope} from './pendulum/scope.js';
import {liveDispatch} from './solver/live-dispatch.js';

const $=id=>document.getElementById(id),put=(id,s)=>{const el=$(id);if(el.textContent!==s)el.textContent=s};
const fmt=(v,k=2)=>Number.isFinite(v)?v.toFixed(k):'—';
const compact=v=>Number.isFinite(v)?String(+v.toPrecision(3)):'—';
const clock=s=>s<60?s.toFixed(1)+' s':Math.floor(s/60)+'m '+(s%60).toFixed(1)+'s';
const clamp=(x,a,b)=>Math.min(Math.max(x,a),b);
const stamp=()=>performance.now(),stage=$('stage'),url=new URL(location.href);
const givenSeed=url.searchParams.get('seed');
const randomSeed=()=>crypto.getRandomValues(new Uint32Array(1))[0];
let experimentSeed=/^\d{1,10}$/.test(givenSeed)&&Number(givenSeed)<=4294967295?Number(givenSeed):randomSeed();
const graphs=scope($('scope'));
let selected=0,model,ctrl,geometry,mixer,backend,gesture,targets,pulse,frame,boundary,intervalStart=0,remaining=0;
let trace=[],lastTrail=-1,lastScope=-1,lastHud=-1,paused=false,sleeping=false,fault=false,hovered=-1;
let initWall=0,rateText='—',rateTicks=0,flashTimer,completedAt=-1;
const isActive=()=>ctrl&&!paused&&!sleeping&&!fault;
const dispatcher=liveDispatch(info=>{
  backend=info;
  put('chip',info.label);
  put('active',info.label);
  const gpu=!!info.kernel,offline=!info.key&&!info.probing;
  $('chip').dataset.state=$('deviceNote').dataset.state=offline?'offline':gpu?'gpu':'other';
  $('useIpopt').hidden=!offline||info.requested==='cpu';
  put('route',gpu?[info.adapter,info.kernel,info.execution==='window'?'Window':'Worker'].filter(Boolean).join(' · '):
     info.key==='cpu'?'CPU · WebAssembly':offline?'Local iLQR · QP solver offline':'Checking a constrained problem with a known solution.');
  put('reason',[info.key?'Startup solve passed.':'',info.note].filter(Boolean).join(' '));
  lastHud=-1;
});
function selectEngine(engine){
  $('engine').value=engine;
  if(ctrl)ctrl.cancel();
  void dispatcher.select(engine).catch(e=>put('reason',e.message));
  url.searchParams.set('engine',engine);history.replaceState(null,'',url);
}
$('engine').onchange=()=>selectEngine($('engine').value);
$('retry').onclick=()=>selectEngine('auto');
$('useIpopt').onclick=()=>selectEngine('cpu');
$('budget').onchange=()=>{if(model)model.iterations=+$('budget').value};
$('horizon').onchange=()=>{if(model)model.lookahead=+$('horizon').value};
$('filter').onchange=()=>{if(model)model.levels.filter=$('filter').checked};
$('noiseSwitch').onchange=()=>mixer?.setEnabled($('noiseSwitch').checked);
$('observerSwitch').onchange=()=>{
  if(!model)return;
  model.levels.observer=$('observerSwitch').checked;
  mixer.refresh();
  flash(model.levels.observer?'Estimating velocities from positions':'Using direct velocity sensors');
  if(ctrl?.active)render(stamp(),true);
};
function note(s,warn=false){put('stateNote',s);$('stateNote').classList.toggle('warn',warn);}
function flash(s){
  clearTimeout(flashTimer);put('rig-message',s);$('rig-message').hidden=false;
  flashTimer=setTimeout(()=>{$('rig-message').hidden=true},1500);
}
function controls(enabled){
  for(const id of ['hang','upright','pause','restorePlant','newSeed','repeatSeed','trialSeed'])$(id).disabled=!enabled;
}
function physical(){
  const root=$('physical'),spec=[['massScale','Mass ratio',.5,1.6],['lengthScale','Length ratio',.7,1.3],['drag','Drag (N·s/m)',0,2]];
  root.innerHTML=spec.map(([key,title,lo,hi])=>'<div><div class="line"><label for="'+key+'">'+title+'</label><input aria-label="'+title+' exact value" id="'+key+'Box" type="number" min="'+lo+'" max="'+hi+'" step="any"></div><input type="range" id="'+key+'" min="'+lo+'" max="'+hi+'" step="any"></div>').join('');
  for(const [key,,lo,hi] of spec){
    const bar=$(key),num=$(key+'Box');
    function write(v,edit=false){
      if(!model||!Number.isFinite(v))return;
      v=clamp(v,lo,hi);
      model.plant[key]=v;bar.value=v;
      if(!edit)num.value=+v.toPrecision(9);
    }
    bar.oninput=()=>write(+Number(bar.value).toPrecision(5));
    num.oninput=()=>{if(num.value!=='')write(+num.value,true)};
    num.onchange=()=>{if(model)write(model.plant[key])};
    write(model.plant[key]);
  }
}
$('restorePlant').onclick=()=>{
  const {mass,length,drag}=model.c;
  Object.assign(model.plant,{massScale:mass,lengthScale:length,drag});physical();
};
function clearClocks(){
  clearTimeout(boundary);cancelAnimationFrame(frame);
}
function fail(error){
  clearClocks();fault=true;ctrl?.cancel();put('mode','Control interrupted');
  $('pause').disabled=true;flash('Control interrupted. Restart to try again.');
  $('statusLamp').dataset.warn='true';
  note(error.message+' Reduce the perturbations and select Restart or Set upright.',true);
}
function timeWithin(t){
  const period=model.c.dt*1000;
  return clamp((isActive()?t-intervalStart:period-remaining)/1000,0,model.c.dt);
}
// One independent clock for simulation, one for display. Never await a GPU
// driver on the physics path, and never catch up by skipping measurements.
function beginPeriod(){
  if(!isActive())return;
  const instance=ctrl;
  void instance.control().catch(e=>{if(instance===ctrl)fail(e)});
}
function scheduler(){
  if(!isActive())return;
  try{
    const dt=model.c.dt*1000;
    if(stamp()>=intervalStart+dt-.2){
      ctrl.finish();
      intervalStart+=dt;
      // A long main-thread stall slows time rather than creating burst ticks.
      if(stamp()-intervalStart>dt*.45)intervalStart=stamp();
      beginPeriod();
    }
    if(isActive())boundary=setTimeout(scheduler,Math.max(.5,intervalStart+dt-stamp()));
  }catch(e){fail(e);}
}
function syncPause(user,value){
  const was=isActive();
  if(was)remaining=Math.max(0,intervalStart+model.c.dt*1000-stamp());
  if(user)paused=value;else sleeping=value;
  if(!ctrl||fault)return;
  if(!isActive()){
    clearClocks();if(!sleeping)render(stamp(),true);
  }else if(!was){
    intervalStart=stamp()-(model.c.dt*1000-remaining);
    initWall=stamp();rateTicks=ctrl.status.tick;
    scheduler();frame=requestAnimationFrame(drawFrame);
  }
  put('playText',paused?'Resume':'Pause');$('pause').dataset.paused=String(paused);
  put('mode',paused?'Paused':ctrl.status.mode);
}
$('pause').onclick=()=>syncPause(true,!paused);
document.addEventListener('visibilitychange',()=>syncPause(false,document.hidden));
window.addEventListener('pagehide',e=>{
  if(e.persisted)syncPause(false,true);
  else{clearClocks();ctrl?.dispose();dispatcher.dispose();graphs.destroy();mixer?.destroy();}
});
window.addEventListener('pageshow',e=>{if(e.persisted)syncPause(false,document.hidden)});

function sizeStage(){
  if(geometry)stage.setAttribute('viewBox',geometry.frame(stage.clientWidth));
}
window.addEventListener('resize',sizeStage);
function setupStage(){
  geometry=rig({...model.c,live:true,length:Math.max(1,model.plant.lengthScale),targetLength:model.plant.lengthScale});
  geometry.physicalLength=model.plant.lengthScale;
  sizeStage();
  const nodes=Array.from({length:selected+1},(_,j)=>
    '<g class="pick" id="node-'+j+'" tabindex="0" role="button" aria-label="'+nameOf(j)+'. Use '+(j?'arrow keys':'left or right')+' to push.">'+
    (j?'<circle r="'+(j===selected?15:12)+'"/>':'<rect x="-38" y="-17" width="76" height="34" rx="7"/>')+'</g>');
  stage.innerHTML=geometry.background+'<g id="path"></g><g id="pose"></g><g id="hotspots">'+nodes.join('')+'</g><g id="effect"></g>';
  hovered=-1;stage.dataset.hit='false';stage.dataset.aim='false';
  nodes.forEach((_,j)=>bindNode(j));
  trace=[];lastTrail=-1;
}
function reset(initial){
  clearClocks();ctrl?.dispose();gesture=pulse=null;
  fault=paused=false;sleeping=document.hidden;
  completedAt=-1;lastScope=lastHud=-1;rateTicks=0;rateText='—';
  controls(true);put('playText','Pause');$('pause').dataset.paused='false';put('impulse-log','No impulses yet');
  try{
    model.c.seed=experimentSeed;
    $('trialSeed').value=experimentSeed;
    url.searchParams.set('seed',experimentSeed);history.replaceState(null,'',url);
    setupStage();
    ctrl=continuous(model,dispatcher.solve,{initial});
    intervalStart=initWall=stamp();remaining=model.c.dt*1000;
    if(!sleeping){beginPeriod();scheduler();render(stamp(),true);frame=requestAnimationFrame(drawFrame);}
    else{const active=ctrl;void active.control().catch(e=>{if(active===ctrl)fail(e)});}
  }catch(e){fail(e);}
}
$('hang').onclick=()=>newTrial();
$('upright').onclick=()=>reset('up');
$('newSeed').onclick=newTrial;
function newTrial(){
  const next=randomSeed();
  experimentSeed=next===experimentSeed?(next+1)>>>0:next;
  reset('down');
}
$('repeatSeed').onclick=()=>{
  const val=$('trialSeed').value,seed=Number(val);
  if(!val||!Number.isInteger(seed)||seed<0||seed>4294967295){
    flash('Enter a whole seed between 0 and 4294967295.');return;
  }
  experimentSeed=seed;reset('down');
};
function choose(n){
  selected=n;clearClocks();clearTimeout(flashTimer);$('rig-message').hidden=true;ctrl?.dispose();ctrl=null;model=null;mixer?.destroy();targets=null;gesture=null;
  $('physical').replaceChildren();
  controls(false);
  put('mode','Preparing');note('Starting a plan from the current state…');
  for(const b of $('links').children)b.setAttribute('aria-pressed',String(+b.textContent===n));
  url.searchParams.set('links',n);history.replaceState(null,'',url);
  $('planningLink').href='planner.html?links='+n;
  try{
    model=configuration(n);
    model.lookahead=+$('horizon').value||0;
    model.iterations=+$('budget').value||64;
    model.levels.filter=$('filter').checked;
    model.levels.observer=$('observerSwitch').checked;
    physical();
    mixer=noiseMixer($('mixer'),model.c,model.levels,enabled=>{
      $('noiseSwitch').checked=enabled;
      lastHud=-1;
    });
    mixer.setEnabled($('noiseSwitch').checked);
    reset('down');
  }catch(e){
    put('mode','Select a link count to retry');flash(e.message);note(e.message+' Select a link count to retry.',true);
  }
}
// Pointer displacements are in CSS pixels. Transform picking into that
// same space, including the letterboxing introduced by the SVG viewport.
function gestureData(g){
  let dx=g.x-g.sx,dy=g.sy-g.y;
  if(Math.hypot(dx,dy)<7)return {jx:1.5,jy:0,tap:true};
  if(!g.node)dy=0;
  const length=Math.hypot(dx,dy);
  if(!length)return {jx:0,jy:0};
  const range=Math.min(210,.42*stage.clientWidth);
  const power=12*Math.min(1,length/range)**2;
  return {jx:dx/length*power,jy:dy/length*power};
}
function nameOf(j){return j===0?'Cart':j===selected?'Tip':'Joint '+j;}
function hit(node,{jx,jy}){
  if(!ctrl||fault||!ctrl.active)return;
  const power=Math.hypot(jx,jy);
  if(!power){render(stamp(),true);return;}
  const t=stamp();
  try{
    if(!ctrl.tap({target:node||'cart',jx,jy},timeWithin(t)))return;
    const direction=Math.abs(jy)>Math.abs(jx)?jy>0?'up':'down':jx>0?'right':'left';
    pulse={t,jx,jy,point:targets[node]};
    put('impulse-log',nameOf(node)+' · '+compact(power)+' N·s '+direction);
    render(t,true);
    if(paused)setTimeout(()=>{
      if(paused&&pulse?.t===t&&ctrl?.active)render(stamp(),true);
    },440);
  }catch(e){fail(e);}
}
function detect(e){
  const m=stage.getScreenCTM?.();
  if(!m||!targets)return -1;
  const scale=Math.hypot(m.a,m.b);
  let closest=-1,best=0;
  targets.forEach(([x,y],j)=>{
    const dx=e.clientX-(m.a*x+m.c*y+m.e),dy=e.clientY-(m.b*x+m.d*y+m.f);
    // A wide cart still has a point pivot. Prefer a nearer joint where
    // several hit areas overlap, as they often do on a phone.
    const dist=Math.hypot(dx,dy);
    const cart=!j&&Math.abs(dx)<38*scale+5&&Math.abs(dy)<18*scale+5;
    const reach=Math.max(e.pointerType==='touch'?26:16,(j?14:19)*scale);
    if((dist<=reach||cart)&&(closest<0||dist<best)){closest=j;best=dist;}
  });
  return closest;
}
function pick(node){
  if(hovered===node)return;
  if(hovered>=0)$('node-'+hovered)?.setAttribute('data-lit','false');
  hovered=node;
  if(node>=0)$('node-'+node)?.setAttribute('data-lit','true');
  stage.dataset.hit=String(node>=0);
}
function bindNode(j){
  const el=$('node-'+j);
  el.onkeydown=e=>{
    if(e.altKey||e.ctrlKey||e.metaKey)return;
    const v={ArrowLeft:[-1,0],ArrowRight:[1,0],ArrowUp:[0,1],ArrowDown:[0,-1],Enter:[1,0],' ':[1,0]}[e.key];
    if(!v||(!j&&v[1]))return;
    e.preventDefault();
    if(e.repeat)return;
    const strength=e.shiftKey?4.5:1.5;
    hit(j,{jx:v[0]*strength,jy:v[1]*strength});
  };
  // Assistive technologies can activate a focused button directly.
  el.onclick=e=>{if(e.detail===0&&!e.pointerType)hit(j,{jx:1.5,jy:0});};
}
stage.addEventListener('pointerdown',e=>{
  if(gesture||fault||!ctrl||e.button!==0)return;
  const node=detect(e);if(node<0)return;
  e.preventDefault();stage.setPointerCapture(e.pointerId);
  gesture={node,id:e.pointerId,sx:e.clientX,sy:e.clientY,x:e.clientX,y:e.clientY};
  stage.dataset.aim='true';pick(node);
});
stage.addEventListener('pointermove',e=>{
  if(gesture?.id===e.pointerId){
    gesture.x=e.clientX;gesture.y=e.clientY;if(paused)render(stamp(),true);
  }else if(!gesture&&e.pointerType!=='touch')pick(detect(e));
});
stage.addEventListener('pointerleave',()=>{if(!gesture)pick(-1);});
function cancelPointer(e){
  if(!gesture||e&&e.pointerId!==gesture.id)return;
  gesture=null;stage.dataset.aim='false';pick(-1);
  if(paused&&ctrl)render(stamp(),true);
}
for(const event of ['lostpointercapture','pointercancel'])stage.addEventListener(event,cancelPointer);
stage.addEventListener('pointerup',e=>{
  if(e.pointerId!==gesture?.id)return;
  const g=gesture;gesture=null;stage.dataset.aim='false';pick(-1);
  hit(g.node,gestureData({...g,x:e.clientX,y:e.clientY}));
});
function arrow(point,J,length,a=1){
  if(!point)return '';
  const [x,y]=point,angle=Math.atan2(-J.jy,J.jx)*180/Math.PI;
  return '<g opacity="'+a+'" transform="translate('+x+' '+y+') rotate('+angle+')"><path d="M0 0 H'+length+' l-12 -7 m12 7 l-12 7" stroke="#ffffff" fill="none" stroke-width="4" stroke-linecap="round"/></g>';
}
function status(t,z){
  const {c}=model,r=ctrl.status;
  const second=(stamp()-initWall)/1000;
  if(second>=1&&!paused){rateText=fmt((r.tick-rateTicks)/second,1)+' Hz';rateTicks=r.tick;initWall=stamp();}
  put('mode',paused?'Paused':r.mode);
  $('statusLamp').dataset.warn=String(paused||fault);
  put('holdTime',r.mode==='Balancing'?'Held '+clock(r.held*c.dt):'');
  put('rate','Peak rate '+fmt(Math.max(...z.slice(c.d+1).map(Math.abs)))+' rad/s');
  put('pos',fmt(z[0],3)+' m');put('velocity',fmt(z[c.d],3)+' m/s');
  put('tilt',fmt(tilt(c,z))+'°');put('rigForce',fmt(r.force)+' N');
  const noSolver=!backend?.key,testing=backend?.probing;
  put('latency',r.error?'Local MPC':fmt(noSolver?r.planningMs:r.ms,1)+' ms');
  put('gpuQPs',String(r.gpuSolves));put('gpuIterations',String(r.gpuIterations));
  put('gpuCopies',String(r.gpuReadbacks));put('lastEngine',r.solver?.backend||'—');
  put('timeBudget',fmt(c.dt*1000,0)+' ms budget');
  put('totalLabel',backend?.kernel?'On-time GPU QPs':'Completed QPs');
  put('total',String(backend?.kernel?r.gpuSolves:r.solves));put('missed',r.late+' late · '+r.failures+' errors');
  put('hz',rateText+' / '+Math.round(1/c.dt)+' Hz target');
  put('window',c.N+' steps · '+compact(c.N*c.dt)+' s');
  put('latest',r.solver?r.solver.inner+' iters · '+(r.solver.converged?'converged':'inexact'):noSolver?'—':'Waiting');
  put('residuals',r.solver?compact(r.solver.primal)+' / '+compact(r.solver.dual):'—');
  put('impacts',String(r.impacts));put('returns',String(r.plans));
  put('velocitySource',r.observer!==model.levels.observer?'Switching next sample':r.observer?'Position observer':'Direct sensors');
  put('contacts',r.contacts+' segments');put('over',r.overLimit+' samples');
  put('resolution','Replan every '+Math.round(c.dt*1000)+' ms over '+compact(c.N*c.dt)+' s. The QP refines the next '+r.H+' commands.'+(r.cap<model.iterations?' The GPU cap is currently '+r.cap+' iterations.':' Auto shortens the QP under sustained load.'));
  put('parameters','Estimated mass ×'+compact(r.parameters[0])+', length ×'+compact(r.parameters[1])+', drag '+compact(r.parameters[2])+' N·s/m.');
  const description=r.mode==='Balancing'?'Holding upright. Drag any joint to disturb the controller.':
    r.mode==='Stabilizing'?'Reducing tilt and speed near upright.':
    'Planning a swing from the latest state estimate.';
  const warning=noSolver&&!testing;
  const activity=warning?'Local iLQR active. Open Solver to retry GPU or choose Ipopt.':
    testing?'Local iLQR active during startup.':
    r.error?'Using the local MPC plan while the QP solver catches up.':compact(c.N*c.dt)+' s forecast · '+Math.round(1/c.dt)+' Hz target.';
  note((paused?'Paused. Resume to continue from this state.':description)+' '+activity,warning||!!r.error&&!paused);
  const ms=r.timings.map(v=>v.ms).sort((a,b)=>a-b);
  put('health',noSolver?(testing?'Testing the solver while local MPC runs.':'The nonlinear planner is running without QP refinement.'):r.timings.length?'Recent p95 '+fmt(ms[Math.ceil(.95*ms.length)-1],1)+' ms · '+r.accepted+' improved plans · '+r.saturation+' saturated commands. '+(r.error?'Latest controller note · '+r.error+'. ':'')+(r.solver?.kernel?'Last GPU batch · '+r.solver.kernel+' · '+r.solver.readbacks+' readback'+(r.solver.readbacks===1?'':'s')+'.':''):'Waiting for the first solve.');
}
function render(t,force=false){
  if(!ctrl||!ctrl.active)return;
  const r=ctrl.status,c=model.c,dt=timeWithin(t),z=ctrl.stateAt(dt);
  if(geometry.physicalLength!==model.plant.lengthScale)setupStage();
  const L=model.plant.lengthScale,pts=geometry.points(z,L),tip=pts.at(-1);
  targets=pts;
  pts.forEach(([x,y],j)=>$('node-'+j).setAttribute('transform','translate('+x+' '+y+')'));
  put('clock',clock(r.tick*c.dt+dt));
  if(t-lastTrail>=33||lastTrail<0){
    trace.push(tip);if(trace.length>86)trace.shift();
    lastTrail=t;
  }
  const predicted=$('pathSwitch').checked&&r.forecast?.states.map(s=>geometry.tip(s,r.parameters?.[1]||1));
  $('path').innerHTML=$('pathSwitch').checked?geometry.routes([],1,predicted,false,trace):'';
  $('pose').innerHTML=geometry.pose(z,L,null,r.force);
  let drawing='';
  if(gesture){
    const J=gestureData(gesture),strength=Math.hypot(J.jx,J.jy);
    if(!J.tap&&strength)drawing=arrow(pts[gesture.node],J,24+138*Math.sqrt(strength/12));
  }else if(pulse&&t-pulse.t<420){
    const f=(t-pulse.t)/420;
    drawing+=arrow(pulse.point,pulse,66+30*f,1-f);
    if(pulse.point)drawing+='<circle cx="'+pulse.point[0]+'" cy="'+pulse.point[1]+'" r="'+(14+60*f)+'" stroke="#dddddd" opacity="'+(1-f)+'" stroke-width="3" fill="none"/>';
  }
  $('effect').innerHTML=drawing;
  if(t-lastHud>90||force||lastHud<0){status(t,z);lastHud=t;}
  if($('config').open&&$('signalsPanel').open&&(force||t-lastScope>165||lastScope<0)&&r.tick!==completedAt){
    graphs.render(c,r);lastScope=t;completedAt=r.tick;
  }
}
for(const id of ['config','signalsPanel'])$(id).addEventListener('toggle',()=>{
  if(ctrl?.active&&$('config').open&&$('signalsPanel').open){
    completedAt=-1;render(stamp(),true);
  }
});
function drawFrame(t){
  if(!isActive())return;
  try{render(t);frame=requestAnimationFrame(drawFrame);}catch(e){fail(e);}
}
for(let i=1;i<=7;i++){
  const b=document.createElement('button');b.type='button';b.textContent=i;b.setAttribute('aria-label',i+' link'+(i===1?'':'s'));
  b.onclick=()=>{if(selected!==i||fault||!ctrl)void choose(i);};$('links').append(b);
}
$('pathSwitch').onchange=()=>{if(ctrl)render(stamp(),true)};
const preferred=url.searchParams.get('engine');
selectEngine(['cpu','webgpu','webgl'].includes(preferred)?preferred:'auto');
void choose(/^[1-7]$/.test(url.searchParams.get('links'))?+url.searchParams.get('links'):2);
