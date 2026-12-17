// Bounded strip charts. All views share a time origin and a 12 s window.
// Sensor errors use the observation at its sample time. Force sample k is
// the value held through the interval ending at k. The solver has its own
// (possibly sparse) event timestamps and we never fill gaps with zeros.
const span=12,primary='#f4f4f4',secondary='#c9c9c9',eventInk='#ffffff',barInk='#b5b5b5';
const fixed=x=>Math.round(x*100)/100;
function num(x,digits=3){
  if(!Number.isFinite(x))return '—';
  const a=Math.abs(x);
  return (a===0?'0':a<.001||a>=1e4?x.toExponential(digits-1):String(+x.toPrecision(digits))).replaceAll('-','−');
}
function top(value){
  if(!Number.isFinite(value)||value<=0)return 1;
  const decade=10**Math.floor(Math.log10(value));
  return [1,1.5,2,2.5,3,4,5,6,8,10].find(x=>x*decade>=value)*decade||10*decade;
}
function element(tag,cls,text){
  const el=document.createElement(tag);el.className=cls;
  if(text!=null)el.textContent=text;
  return el;
}
function signal(label,unit,color,source,key,opt={}){
  const pts=[];
  for(const row of source){
    const v=typeof key==='function'?key(row):row[key];
    if(Number.isFinite(v))pts.push({k:row.tick,v,bad:row.late||!!row.error});
  }
  return {label,unit,color,pts,...opt};
}

function frame(c,r,view,link){
  const period=c.dt, from=r.tick-span/period;
  const rows=r.series.filter(s=>s.tick>from-1&&s.tick<=r.tick);
  const hits=rows.filter(a=>a.hit&&a.tick>from).map(a=>a.tick);
  const times=r.timings.filter(s=>s.tick>from&&s.tick<=r.tick);
  const linkName=link?'Link '+link:'All links';
  const panels=[];
  let note='';
  if(view===0){
    panels.push(link?
      signal('Upright error','°',primary,rows,s=>s.angles?.[link-1],{wrap:true}):
      signal('Maximum tilt','°',primary,rows,'tilt',{positive:true}),
      signal('Applied force','N',secondary,rows,'force',{step:true}));
    note=(link?linkName+' · Signed angle from upright. Wraps at ±180° are left open.':'Largest absolute angle from upright across all links.')+' Force includes noise and actuator limits.';
  }else if(view===1){
    panels.push(signal('Cart position','m',primary,rows,'cart',{bound:c.rail}),
      signal('Cart velocity','m/s',secondary,rows,'velocity',{bound:c.speed}));
    note='End stops at ±'+num(c.rail)+' m from center. Speed reference ±'+num(c.speed)+' m/s. Dashed lines show limits when in view.';
  }else if(view===2){
    function value(a){
      if(!a||!a.length)return null;
      return link?a[link-1]:Math.hypot(...a)/Math.sqrt(a.length);
    }
    panels.push(signal('Sensor error','°',secondary,rows,s=>value(s.measured),{positive:!link}),
      signal('Estimate error','°',primary,rows,s=>value(s.estimated),{positive:!link}));
    note=(link?linkName+' · Signed angle error.':'RMS angle error over all links.')+' Both use the simulated angles as ground truth and the same vertical scale.';
  }else if(view===4){
    const unit=link?'rad/s':'m/s',source=link?linkName:'Cart';
    const rates=signal('MPC velocity',unit,primary,rows,s=>s.rates?.[link]);
    rates.truth=signal('True velocity',unit,secondary,rows,s=>s.rates?.[link]-s.rateError?.[link]).pts;
    panels.push(rates,signal('Signed error',unit,primary,rows,s=>s.rateError?.[link]));
    note=source+' · '+(r.observer?'Position observer':'Direct sensors')+
      '. Solid shows the velocity used by MPC. Dashed shows simulation truth. Error is MPC minus truth at the same sample.';
  }else{
    const ms=period*1000;
    panels.push(signal('Replan time','ms',barInk,times,'ms',{positive:true,bound:ms,bars:true}),
      signal('QP iterations','',barInk,times,'iterations',{positive:true,bars:true}));
    note='Dashed line at '+num(ms)+' ms. White bars with a dot mark missed deadlines or errors. Gaps mean no report for that control interval.';
  }
  for(const p of panels){
    const peak=p.pts.concat(p.truth||[]).reduce((a,v)=>Math.max(a,Math.abs(v.v)),0);
    const low=p.bars?1:view===4||view===2?1e-9:.01;
    const bound=p.bound||0;
    const nearLimit=view!==1||peak>.6*bound;
    p.top=top(Math.max(low,peak*1.05,nearLimit?bound*1.12:0));
    if(view===0&&p.unit==='°')p.top=Math.min(180,p.top);
    if(p.unit==='ms')p.top=Math.max(p.top,bound*1.33);
  }
  if(view===2)panels[0].top=panels[1].top=Math.max(...panels.map(p=>p.top));
  return {period,tick:r.tick,panels,hits,note};
}

function graphic(p,f,width){
  const h=166,left=p.top<.001?70:width<330?51:57,X=width-10,base=h-26,mid=11;
  const x=k=>fixed(X-(X-left)*(f.tick-k)*f.period/span);
  const y=v=>fixed(base-(base-mid)*(p.positive?v/p.top:.5+.5*v/p.top));
  const label=(a,b,t,align='middle')=>'<text text-anchor="'+align+'" x="'+a+'" y="'+b+'">'+t+'</text>';
  const path=(d,stroke,w,extras='')=>'<path d="'+d+'" fill="none" stroke="'+stroke+'" stroke-width="'+w+'" '+extras+'/>';
  const zero=y(0),step=(X-left)*f.period/span;
  let s='';
  for(let v=0;v<=span;v+=width<310?6:3){
    const a=fixed(X-(X-left)*v/span);
    s+=path('M'+a+' '+mid+'V'+base,'#292929',1);
    s+=label(a,base+20,v?'−'+v+' s':'now',v===0?'end':'middle');
  }
  for(const v of p.positive?[0,p.top*.5,p.top]:[-p.top,0,p.top]){
    const b=y(v);
    s+=path('M'+left+' '+b+'H'+X,v===0?'#555':'#292929',1);
    s+=label(left-7,b+4,num(v,2),'end');
  }
  if(p.bound&&p.bound<=p.top){
    for(const v of p.positive?[p.bound]:[p.bound,-p.bound]){
      s+=path('M'+left+' '+y(v)+'H'+X,eventInk,1.35,'stroke-dasharray="5 4" opacity=".85"');
    }
  }
  const points=p.pts;
  if(p.bars){
    // Combine all bars of each color to bound the number of SVG nodes.
    const bars=['',''];
    for(const a of points){
      const b=Math.min(base-1,y(a.v));
      bars[+a.bad]+='M'+x(a.k)+' '+base+'V'+b;
      if(a.bad)s+='<circle cx="'+x(a.k)+'" cy="'+b+'" r="2.7" fill="#fff" stroke="#000" stroke-width="1"/>';
    }
    for(let j=0;j<2;j++)if(bars[j])s+=path(bars[j],j?eventInk:p.color,Math.max(j?2:.8,fixed(step*.78)));
  }else if(points.length){
    let line='',prev;
    for(const a of points){
      const b=y(a.v),u=x(a.k);
      if(p.step){
        const e=Math.max(left,x(a.k-1));
        line+=(prev&&prev.k===a.k-1?'V'+b:'M'+e+' '+b)+'H'+u;
      }else{
        const open=!prev||a.k>prev.k+1||p.wrap&&Math.abs(prev.v-a.v)>180;
        line+=(open?'M':'L')+u+' '+b;
      }
      prev=a;
    }
    s+=path(line,p.color,p.step?1.8:2.25,'stroke-linejoin="round" stroke-linecap="round"');
    if(p.truth?.length){
      const curve=p.truth.map((a,i)=>(i?'L':'M')+x(a.k)+' '+y(a.v)).join('');
      s+=path(curve,'#999',1.6,'stroke-dasharray="4 4"');
    }
    s+='<circle cx="'+x(prev.k)+'" cy="'+y(prev.v)+'" r="4" fill="'+p.color+'" stroke="#080808" stroke-width="1.4"/>';
  }
  if(!points.length)s+=label((X+left)/2,zero-12,'Waiting for samples');
  for(const k of f.hits){
    const u=x(k);
    s+=path('M'+u+' '+mid+'V'+base,eventInk,1.35,'stroke-dasharray="2 3"');
    s+='<path data-marker="tap" d="M'+u+' '+mid+'m-4 -5h8l-4 7z" fill="'+eventInk+'"/>';
  }
  return '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 '+width+' '+h+'" width="100%" aria-hidden="true" focusable="false">'+s+'</svg>';
}

export function scope(container){
  const root=element('section','osc'),head=element('div','osc-head'),title=element('div','osc-title');
  root.setAttribute('aria-label','Live signals');
  title.append(element('h2','','Live signals'),element('span','','Last 12 s'));
  const group=element('div','osc-view'),links=element('div','osc-links');
  group.setAttribute('role','group');group.setAttribute('aria-label','Signals');
  links.setAttribute('role','group');links.setAttribute('aria-label','Select link');
  const plots=element('div','osc-plots');
  const charts=Array.from({length:2},()=>{
    const block=element('div','osc-plot'),line=element('div','osc-row'),name=element('h3',''),value=element('span','osc-value');
    const data=element('div','osc-data');data.setAttribute('role','img');
    line.append(name,value);block.append(line,data);plots.append(block);
    return {name,value,data,width:480};
  });
  const foot=element('div','osc-foot'),note=element('p',''),key=element('span','osc-key','Tap');
  foot.append(note,key);head.append(title,group);root.append(head,links,plots,foot);
  container.replaceChildren(root);
  let view=0,link=0,c=null,r=null,lastCount=0,disposed=false;
  function button(group,title,action,aria=title){
    const b=element('button','',title);b.type='button';b.setAttribute('aria-label',aria);
    b.onclick=()=>{if(disposed)return;action();draw();};group.append(b);return b;
  }
  const tabs=['Tracking','Cart','Sensors','Solver','Rates'].map((name,i)=>button(group,name,()=>view=i));
  const choose=[];
  function draw(){
    if(disposed||!r)return;
    if(c.links!==lastCount){
      lastCount=c.links;link=0;choose.length=0;links.replaceChildren();
      for(let i=0;i<=c.links;i++)choose.push(button(links,i?String(i):'All links',()=>link=i,i?'Link '+i:'All links'));
    }
    links.hidden=view!==4&&(c.links===1||view===1||view===3);
    choose[0].textContent=view===4?'Cart':'All links';
    choose[0].setAttribute('aria-label',choose[0].textContent);
    links.setAttribute('aria-label',view===4?'Select cart or link':'Select link');
    tabs.forEach((b,i)=>b.setAttribute('aria-pressed',String(view===i)));
    choose.forEach((b,i)=>b.setAttribute('aria-pressed',String(link===i)));
    const f=frame(c,r,view,link);
    note.textContent=f.note;key.hidden=!f.hits.length;
    f.panels.forEach((p,i)=>{
      const chart=charts[i];
      const last=p.pts.at(-1),unit=p.unit==='°'?'°':p.unit?' '+p.unit:'';
      const read=last?num(last.v)+unit:'—';
      chart.name.textContent=p.label+(p.unit?' ('+p.unit+')':'');
      chart.value.textContent=read;
      chart.value.style.color=p.color;
      chart.data.setAttribute('aria-label',p.label+'. Last 12 seconds. Latest sample '+read);
      chart.data.innerHTML=graphic(p,f,chart.width);
    });
  }
  const watcher=typeof ResizeObserver==='function'?new ResizeObserver(entries=>{
    let dirty=false;
    for(const e of entries){
      const target=charts.find(ch=>e.target===ch.data);
      if(!target)continue;
      const width=Math.max(190,Math.round(e.contentRect.width));
      if(width!==target.width){target.width=width;dirty=true;}
    }
    if(dirty)draw();
  }):null;
  charts.forEach(ch=>watcher?.observe(ch.data));
  return {
    render(model,status){if(disposed)return;c=model;r=status;draw();},
    destroy(){disposed=true;watcher?.disconnect();if(root.parentNode===container)container.replaceChildren();c=r=null;}
  };
}
