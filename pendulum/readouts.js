import {trackingError} from './control-model.js';
const $=id=>document.getElementById(id);
const put=(id,value)=>$(id).textContent=value;
export const num=(v,d=2)=>!Number.isFinite(v)?'—':v===0?'0':Math.abs(v)<10**(-d)?v.toExponential(1):String(+v.toFixed(d));
const tiles=pairs=>$('score').innerHTML=pairs.map(([k,v,note])=>'<div><span>'+k+'</span><b>'+v+'</b><small>'+note+'</small></div>').join('');
const table=(labels,rows)=>'<table><thead><tr>'+labels.map(t=>'<th>'+t+'</th>').join('')+'</tr></thead><tbody>'+rows.map(r=>'<tr>'+r.map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('')+'</tbody></table>';
export function summary(d){
  const {stats:s}=d.test;
  tiles([
    ['RMS force',num(s.rmsForce)+' N',num(s.force)+' N peak'],
    ['Peak cart speed',num(s.speed)+' m/s','Range ±'+num(s.cart)+' m'],
    ['Peak joint rate',num(s.spin)+' rad/s','Across '+d.c.links+' link'+(d.c.links===1?'':'s')],
    ['End angle error',num(s.maxAngle,4)+'°','Limit '+d.c.angleTol+'° per link']
  ]);
}
export function verification(d){
  const {c,test,seed,plan}=d;
  $('checks').hidden=false;
  put('verdict',test.pass?'Path verified':'Limit exceeded');
  $('verdict').classList.toggle('bad',!test.pass);
  put('checkpoint',test.checks+' states checked, including integration substeps. Worst local difference after halving the RK4 step is '+num(test.refined,6)+' across position, angle and velocity components in SI units.');
  $('audit').innerHTML=table(['Quantity','Measured','Limit'],test.rows.map(r=>[r.name,'<span class="'+(r.pass?'':'bad')+'">'+num(r.value,4)+'</span>',num(r.bound,5)+' '+r.unit]));
  const {attempts,history,reason}=plan;
  const k=attempts.filter(a=>a.converged).length;
  let s='<h3>Nonlinear objective</h3>'+table(['Stage','Cost','RMS force','RMS speed'],[['Initial',num(seed.cost,4),num(d.initial.stats.rmsForce,3)+' N',num(d.initial.stats.rmsSpeed,3)+' m/s'],['Current',num(plan.best.cost,4),num(test.stats.rmsForce,3)+' N',num(test.stats.rmsSpeed,3)+' m/s']]);
  if(attempts.length){
    s+='<p>'+num(d.wall,1)+' ms wall time · '+(history.length-1)+' accepted steps · '+k+' / '+attempts.length+' QPs met inner tolerances. '+reason+'.</p>';
    if(attempts.length>k)s+='<p class="warn">Inexact QP directions are allowed. Every accepted update passed the physical checks and reduced the nonlinear objective. The solver has not certified optimality.</p>';
    s+='<details><summary>Inspect SQP steps</summary>'+table(['QP','Iters','Primal','Dual','Step'],attempts.map((a,i)=>[i+1,a.inner,num(a.primal,4),num(a.dual,4),a.alpha?num(a.alpha,5):'rejected']))+'<p>Accepted costs · '+history.map(x=>num(x,5)).join(' / ')+'</p></details>';
  }else s+='<p>This feasible start uses a reference from a multiple-shooting optimization. Solve open loop to improve it on the current mesh. Each accepted step must strictly decrease the objective and pass a nonlinear rollout.</p>';
  s+='<p>Integrated squared input is '+num(test.stats.effort,2)+' N² s. Increasing a penalty can reduce its contribution at the expense of another. The nominal problem includes a final slew check to zero input.</p>';
  $('cost').innerHTML=s;
}
function stroke(data,col,width=2.4,extra=''){
  if(!data.length)return '';
  return '<polyline fill="none" stroke-width="'+width+'" stroke="'+col+'" points="'+data.map(q=>q.map(v=>+v.toFixed(2)).join(',')).join(' ')+'" stroke-linejoin="round" '+extra+'/>';
}
const label=(x,y,s,side='start')=>'<text x="'+x+'" y="'+y+'" text-anchor="'+side+'">'+s+'</text>';
const primary='#f4f4f4',secondary='#a0a0a0',tertiary='#d7d7d7';
export const percentile=(list,q)=>list.length?[...list].sort((a,b)=>a-b)[Math.ceil(list.length*q)-1]:NaN;
export function dashboard(d,t){
  const {c,sim,plan}=d;
  if(!sim||!t){$('loop').hidden=true;summary(d);return;}
  const {closed,replay,updates}=sim,e=updates[t-1],first=!e.t;
  const all=updates.slice(1,t),times=all.map(v=>v.ms),budget=1000*c.dt;
  const late=all.filter(v=>v.missed).length;
  const a=e.attempts.at(-1),repl=i=>trackingError(c,i.states[t],t,plan.best);
  const cursor=sim.closed.states[t];
  tiles([
    ['Replan time',first?'Initial':e.ms.toFixed(1)+' ms',num(budget,1)+' ms budget'],
    ['Deadline misses',late+' / '+all.length,'p95 '+(times.length?num(percentile(times,.95),1)+' ms':'pending')],
    ['Angle error',num(repl(closed),3)+'°',replay.states[t]?'Fixed '+num(repl(replay),2)+'°':'Fixed replay stopped'],
    ['Cart speed',num(cursor[c.d])+' m/s','Position '+num(cursor[0],3)+' m']
  ]);
  $('loop').hidden=false;
  put('backend',a?a.backend+(a.software?' · software':''):'First open-loop action');
  put('timingStats',first?'The first action follows the verified swing. The next observation triggers a new QP.':
    'Sample '+t+' · '+e.seed+' start · '+e.attempts.length+' QP'+(e.attempts.length===1?'':'s')+' · cost '+num(e.history[0],5)+' to '+num(e.history.at(-1),5)+' · '+(e.history.length>1?'feasible decrease':'retained feasible start')+(e.kick?' · velocity push +'+e.kick+' m/s':''));
  const max=Math.max(1.2*budget,...times),X=j=>12+438*j/c.steps,Y=m=>98-79*m/max;
  let bars=stroke([[12,98],[450,98]],'#424242',1.5);
  for(const row of all)bars+='<rect x="'+X(row.t)+'" y="'+Y(row.ms)+'" width="'+Math.max(.5,438/c.steps-.6)+'" height="'+Math.max(1,98-Y(row.ms))+'" fill="'+(row.missed?'#fff':'#888')+'"/>'+(row.kick?'<circle cx="'+X(row.t)+'" cy="105" r="3" fill="'+secondary+'"/>':'');
  $('timings').innerHTML=bars+stroke([[12,Y(budget)],[450,Y(budget)]],secondary,1.6,'stroke-dasharray="5 5"')+label(12,14,num(max,1)+' ms')+label(450,116,'Step '+c.steps,'end');
  put('deadline',num(budget,2)+' ms target');put('timingNote','White bars exceed the budget. Times include estimation, QP construction, dispatch and nonlinear checks. Rendering is excluded.');
  const cap=Math.max(1,...[...e.solved,...e.prior].map(Math.abs)),shift=i=>63+i*390/c.H;
  const series=x=>x.flatMap((v,i)=>[[shift(i),56-v*40/cap],[shift(i+1),56-v*40/cap]]);
  $('commands').innerHTML=stroke([[63,56],[453,56]],'#424242',1.5)+stroke(series(e.prior),secondary,2.6,'stroke-dasharray="4 3"')+stroke(series(e.solved),primary,3)+label(54,22,num(cap,1),'end')+label(54,100,'−'+num(cap,1),'end')+label(62,117,'Now')+label(451,117,'+'+num(c.H*c.dt)+' s','end');
  put('forecastLabel',num(e.command,3)+' N requested');
  put('attempt',!a?'Waiting':a.inner+' iterations');
  let trace='';
  if(a?.trace.length){
    const y=v=>92+7.3*Math.min(2,Math.max(-10,Math.log10(Math.max(1e-10,v))));
    // Residual 1 at the top, smaller values below.
    const ry=v=>112-y(v);
    for(const exp of [0,-5,-10])trace+=stroke([[63,ry(10**exp)],[452,ry(10**exp)]],'#424242',1.2)+label(55,ry(10**exp)+5,'1e'+exp,'end');
    for(const [key,color] of [['primalResidual',primary],['dualResidual',secondary],['splitResidual',tertiary]]){
      const pts=a.trace.filter(b=>Number.isFinite(b[key])).map(b=>[63+385*b.iteration/Math.max(1,a.inner),ry(b[key])]);
      const style=key==='primalResidual'?'':key==='dualResidual'?'stroke-dasharray="8 5"':'stroke-dasharray="2 4"';
      trace+=stroke(pts,color,2.6,style)+pts.map(q=>'<circle cx="'+q[0]+'" cy="'+q[1]+'" r="3" fill="'+color+'"/>').join('');
    }
    trace+=label(63,116,'Iteration 0')+label(451,116,a.inner,'end');
  }else trace=label(230,57,a?'Final residuals only':'Waiting for a measurement','middle');
  $('residuals').innerHTML=trace;
  put('qpNote',a?((a.converged?'Converged':'Inexact')+' · Primal '+num(a.primal,4)+' (solid), stationarity '+num(a.dual,4)+' (dashed)'+(a.split==null?'':', split '+num(a.split,4)+' (dotted)')):'No inner solve at the first command.');
  put('detail',first?'Use Push cart to inject the same velocity change into both trials. Use Pause to inspect a single update.':
    (c.filter?'Estimator '+num(e.sensorMs,2)+' ms · RMS angle error '+num(e.measurementRms,4)+'° measured, '+num(e.estimateRms,4)+'° estimated. '+(e.parameters?'Estimated mass ×'+num(e.parameters[0],5)+', length ×'+num(e.parameters[1],5)+', drag '+num(e.parameters[2],5)+' N·s/m.':''):'Raw instruments in use. No state filtering or model identification.')+' Dots below the bars mark a push.');
}
