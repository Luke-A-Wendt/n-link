// State samples are indexed at nodes. Actuation samples are indexed by
// the interval that ends there, so that no future command is shown as applied.
const views=new WeakMap();
const colors=['#f4f4f4','#999','#e0e0e0','#aaa','#c5c5c5','#b8b8b8','#d5d5d5'];
// A link keeps its own line pattern in both charts. Isolating one
// restores the solid measured / dashed nominal comparison.
const patterns=['','10 5','2 4','10 4 2 4','4 3','15 4 4 4','7 4 2 4 2 4'];
const tabs=['Links','Cart','Actuation','Tracking','Sensors'];
const radians=180/Math.PI;
const clamp=(x,max)=>Math.max(0,Math.min(Math.round(x),max));
const num=v=>{
  if(!Number.isFinite(v))return '—';
  if(v===0)return '0';
  const a=Math.abs(v);
  return (a<.001||a>=1e4?v.toExponential(1):String(+v.toPrecision(3))).replace('-','−');
};
const time=t=>(+t.toFixed(3))+' s';
const absPeak=arr=>arr.reduce((a,b)=>Math.abs(b)>Math.abs(a)?b:a,0);
const round=x=>Math.round(x*100)/100;

function traces(v){
  const {c,plan,run,tab,link}=v;
  const count=run?Math.max(c.steps,run.closed.controls.length):plan.controls.length;
  const end=run?run.closed.controls.length:count;
  const ids=link?[link]:Array.from({length:c.links},(_,i)=>i+1);
  const nominal={
    states:Array.from({length:count+1},(_,i)=>plan.states[i]??c.ref[i]??c.ref.at(-1)),
    controls:Array.from({length:count},(_,i)=>plan.controls[i]??0)
  };
  const fields=(label,unit,get,bound,extra={})=>{
    const data=(path,nom)=> (tab===0?ids:[0]).map(i=>({
      values:get(path,i), link:i, color:colors[i?i-1:0], nom
    }));
    return {label,unit,bound,...extra,lines:run?[...data(nominal,true),...data(run.closed,false)]:data(nominal,false)};
  };
  const state=(p,j,scale=1)=>p.states.map(x=>x[j]*scale);
  const panels=[];
  let note='';
  if(tab===0){
    panels.push(fields('Link angle','°',(p,i)=>state(p,i,radians),null,{angle:true}),
      fields('Angular velocity','rad/s',(p,i)=>state(p,c.d+i),c.spin));
    note='Angles are unwrapped from the horizontal. Upright is +90°.'+(ids.length>1?' Line patterns distinguish links. The readout follows the largest magnitude. Select a link to isolate it.':'');
  }else if(tab===1){
    panels.push(fields('Cart position','m',p=>state(p,0),c.rail),
      fields('Cart velocity','m/s',p=>state(p,c.d),c.speed));
    note='Position is measured from the rail center. Positive velocity moves the cart to the right.';
  }else if(tab===2){
    panels.push(fields('Cart force','N',p=>p.controls,c.force,{steps:true}),
      fields('Force slew','N/s',p=>p.controls.map((u,i)=>(u-(p.controls[i-1]??0))/c.dt),c.slew,{steps:true}));
    note='At each node, the readout shows the preceding interval. Slew is the force change divided by the sample period, starting from zero force.';
    if(!run)note+=' The subsequent return to zero requires '+num(-plan.controls.at(-1)/c.dt)+' N/s.';
  }else{
    const chart=(label,values,color)=>({label,unit:'°',positive:true,lines:[{values,color}]});
    if(tab===3){
      const error=path=>path.states.map((x,k)=>{
        const ref=nominal.states[k];
        return Math.hypot(...x.slice(1,c.d).map((a,i)=>a-ref[i+1]))*radians/Math.sqrt(c.links);
      });
      panels.push(chart('MPC error',error(run.closed),colors[0]),chart('Fixed replay error',error(run.replay),colors[2]));
      note='Each point is the RMS angle error across links relative to the nominal plan. The two panels use independent vertical scales.';
    }else{
      panels.push(chart('Measurement error',run.updates.map(e=>e.measurementRms),colors[2]),
        chart('Estimate error',run.updates.map(e=>e.estimateRms),colors[0]));
      const max=Math.max(...panels.map(p=>absPeak(p.lines[0].values)));
      panels.forEach(p=>p.scale=max);
      note='RMS angle error across links against the simulated state, on the same scale. Readings precede each command. The last state has no subsequent measurement.';
    }
  }
  return {count,end,panels,note};
}

function axes(p,bounds){
  const limit=bounds?p.bound:null;
  const marks=limit?[limit,-limit]:p.angle?[90]:[];
  const max=Math.max(...p.lines.map(s=>Math.abs(absPeak(s.values))),...marks,p.scale||0)||(p.positive ? .01 : 1);
  if(p.angle&&max<=360){
    const groups=Math.max(2,Math.ceil(max/90)),step=max<=90?45:90;
    return {ticks:Array.from({length:groups*2+1},(_,i)=>(i-groups)*step),marks};
  }
  const part=max/(p.positive?4:2);
  const factor=10**Math.floor(Math.log10(part));
  const spacing=factor*([1,1.5,2,2.5,3,4,5,6,8,10].find(q=>q*factor>=part-1e-14*part)??10);
  const groups=p.positive?4:2;
  const ticks=Array.from({length:groups+1+(p.positive?0:groups)},(_,i)=>(i-(p.positive?0:groups))*spacing);
  return {ticks,marks};
}

function paint(v,g,p,model,width){
  const {c,run,bounds}=v, {count,left}=model;
  const {ticks,marks}=p.axes;
  const right=width-20,top=13,bottom=174,height=206;
  const X=i=>round(left+(right-left)*i/count);
  const Y=y=>round(top+(bottom-top)*(ticks.at(-1)-y)/(ticks.at(-1)-ticks[0]));
  const axisLength=count*c.dt;
  const target=axisLength/Math.min(count,Math.max(2,Math.min(9,Math.floor((right-left)/58))));
  const power=10**Math.floor(Math.log10(target));
  const step=power*([1,1.5,2,2.5,3,4,5,6,8,10].find(q=>power*q>=target*(1-1e-12))??10);
  const labels=[0];
  for(let t=step;t<axisLength&&X(t/c.dt)<right-51;t+=step)labels.push(t);
  labels.push(axisLength);
  const path=(d,col,w=1,style='')=>'<path d="'+d+'" fill="none" stroke="'+col+'" stroke-width="'+w+'" '+style+'/>';
  const text=(x,y,s,a='end')=>'<text x="'+x+'" y="'+y+'" text-anchor="'+a+'" fill="#b0b0b0">'+s+'</text>';
  const band=c.N<count;
  let body=band?'<rect x="'+X(c.N)+'" y="'+top+'" width="'+(right-X(c.N))+'" height="'+(bottom-top)+'" fill="#1e1e1e"/>':'';
  for(const t of labels){
    const x=X(t/c.dt);
    body+=path('M'+x+' '+top+'V'+bottom,'#2a2a2a');
    const label=time(t);
    body+=text(t===axisLength?Math.min(x,width-4-label.length*3.8):x,bottom+22,label,'middle');
  }
  for(const y of ticks){
    body+=path('M'+left+' '+Y(y)+'H'+right,y===0?'#555':'#2a2a2a')+text(left-9,Y(y)+4,num(y));
  }
  for(const y of marks)body+=path('M'+left+' '+Y(y)+'H'+right,'#999',1.25,'stroke-dasharray="3 5"');
  if(band)body+=path('M'+X(c.N)+' '+top+'V'+bottom,'#999',1,'stroke-dasharray="3 4"');
  for(const s of p.lines){
    const a=s.values;
    if(!a.length)continue;
    if(!p.steps&&a.length===1){body+='<circle cx="'+left+'" cy="'+Y(a[0])+'" fill="'+s.color+'" r="3"/>'; continue;}
    let d='M'+left+' '+Y(a[0]);
    if(p.steps){
      for(let i=0;i<a.length;i++)d+=(i?'V'+Y(a[i]):'')+'H'+X(i+1);
    }else for(let i=1;i<a.length;i++)d+='L'+X(i)+' '+Y(a[i]);
    if(!s.nom&&p.lines.length===(run&&v.tab<3?2:1)){
      body+='<path d="'+d+'V'+Y(0)+'H'+left+'Z" fill="'+s.color+'" opacity=".062"/>';
    }
    const allLinks=s.link&&!v.link&&c.links>1;
    const dash=allLinks?patterns[s.link-1]:(s.nom?'5 4':'');
    const style=(dash?'stroke-dasharray="'+dash+'" ':'')+(s.nom?'opacity=".5" ':'')+'stroke-linecap="round" stroke-linejoin="round"';
    body+=path(d,allLinks?s.color:(s.link?'#fff':s.color),s.nom?1.4:2.05,style);
  }
  g.x=X;g.y=Y;g.left=left;g.right=right;g.width=width;g.p=p;
  const limit=p.bound&&bounds?' ±'+num(p.bound):'';
  g.label.textContent=p.label;
  g.unit.textContent=limit+' '+p.unit;
  const svg=g.svg;
  svg.setAttribute('viewBox','0 0 '+width+' '+height);
  svg.setAttribute('aria-label',p.label+' in '+p.unit);
  svg.setAttribute('role',v.seek?'slider':'img');
  if(v.seek){
    svg.setAttribute('tabindex','0');svg.setAttribute('aria-valuemin','0');svg.setAttribute('aria-valuemax',model.end);
  }else for(const attr of ['tabindex','aria-valuemin','aria-valuemax','aria-valuenow','aria-valuetext'])svg.removeAttribute(attr);
  g.curves.innerHTML=body;
}

function cursor(v,when){
  const k=when==null?null:clamp(when,v.model.end);
  v.clock.textContent=k==null?'Signed peak':time(k*v.c.dt);
  for(const g of v.graphs){
    const {p,x,y,svg}=g;
    let overlay='',value,color,link;
    if(k!=null)overlay='<path d="M'+x(k)+' 8V178" stroke="#999" stroke-width="1.3"/>';
    for(const s of p.lines){
      if(s.nom)continue;
      const sample=k==null?absPeak(s.values):s.values[k-(p.steps?1:0)];
      if(!Number.isFinite(sample))continue;
      if(k!=null)overlay+='<circle cx="'+x(k)+'" cy="'+y(sample)+'" r="3.9" fill="'+s.color+'" stroke="#080808" stroke-width="1.5"/>';
      if(value==null||Math.abs(sample)>Math.abs(value)){value=sample;color=s.color;link=s.link;}
    }
    const info=(link?'L'+link+'  ':'')+num(value);
    g.head.textContent=info;
    g.head.style.color=color||'#b0b0b0';
    g.mark.innerHTML=overlay;
    if(v.seek){
      svg.setAttribute('aria-valuenow',k??0);
      svg.setAttribute('aria-valuetext',k==null?'Overview. Use arrow keys to inspect samples':time(k*v.c.dt)+' · '+info+' '+(value!=null?p.unit:''));
    }
  }
}

function render(v){
  const {run,tab,c}=v;
  const model=v.model=traces(v);
  const lengths=model.panels.flatMap(p=>{
    p.axes=axes(p,v.bounds);
    return p.axes.ticks.map(x=>num(x).length);
  });
  model.left=Math.max(36,14+Math.max(...lengths)*7.5);
  v.tabs.forEach((el,i)=>{el.hidden=i>2&&!run;el.setAttribute('aria-pressed',i===tab);});
  v.links.hidden=tab!==0||c.links===1;
  v.linkBtns.forEach((el,i)=>{el.hidden=i>c.links;el.setAttribute('aria-pressed',v.link===i);});
  v.toggle.hidden=tab>2;
  v.key.hidden=tab>2;
  v.key.firstElementChild.textContent=run?'MPC':'Plan';
  v.key.lastElementChild.hidden=!run;
  const multi=!tab&&!v.link&&c.links>1&&!!run;
  v.key.dataset.multiple=String(multi);
  if(multi)v.key.lastElementChild.textContent='Plan (faint)';
  v.hold.hidden=model.count<=c.N;
  v.note.textContent=model.note;
  v.help.textContent=v.seek?'Select a time on either plot or use the arrow keys.':'';
  for(const [i,g] of v.graphs.entries()){
    const width=Math.max(190,Math.round(g.svg.getBoundingClientRect().width)||480);
    paint(v,g,model.panels[i],model,width);
  }
  cursor(v,v.index);
}

function setup(parent){
  const v={tab:0,link:0,bounds:true};
  const section=document.createElement('section');
  section.className='nlp';section.setAttribute('aria-label','Trajectory plots');
  section.innerHTML='<header><h2>Trajectory</h2><div class="nlp-tabs" role="group" aria-label="Signals"></div></header>'+
    '<div class="nlp-strip"><div class="nlp-links" role="group" aria-label="Select links"></div>'+
    '<span class="nlp-key"><span>Plan</span><span>Plan</span></span><span class="nlp-hold">Hold</span>'+
    '<label><input type="checkbox" checked>Limits</label><b class="nlp-clock"></b></div>'+
    '<div class="nlp-grid"></div><p><span></span> <span></span></p>';
  parent.replaceChildren(section);
  const find=s=>section.querySelector(s);
  const button=(host,title,click)=>{
    const b=document.createElement('button'); b.type='button'; b.textContent=title;
    b.onclick=()=>{click();render(v);}; host.append(b);return b;
  };
  v.section=section;
  v.tabs=tabs.map((name,i)=>button(find('.nlp-tabs'),name,()=>v.tab=i));
  v.links=find('.nlp-links');
  v.linkBtns=Array.from({length:8},(_,i)=>{
    const b=button(v.links,i?'L'+i:'All',()=>v.link=i);
    if(i){
      b.style.setProperty('--chip',colors[i-1]);
      b.innerHTML='<svg aria-hidden="true" viewBox="0 0 34 8"><path d="M1 4H33" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" '+(patterns[i-1]?'stroke-dasharray="'+patterns[i-1]+'"':'')+'/></svg>L'+i;
    }
    b.setAttribute('aria-label',i?'Link '+i:'All links');return b;
  });
  v.key=find('.nlp-key');v.toggle=find('label');v.clock=find('.nlp-clock');
  v.hold=find('.nlp-hold');v.note=find('p').firstElementChild;v.help=find('p').lastElementChild;
  find('input').onchange=e=>{v.bounds=e.target.checked;render(v);};
  v.graphs=[0,1].map(()=>{
    const panel=document.createElement('div');
    panel.innerHTML='<div class="nlp-head"><h3></h3><span></span><b></b></div>'+
      '<svg xmlns="http://www.w3.org/2000/svg" height="206"><g></g><g></g></svg>';
    find('.nlp-grid').append(panel);
    const svg=panel.querySelector('svg');
    const g={svg,label:panel.querySelector('h3'),unit:panel.querySelector('span'),head:panel.querySelector('b'),
      curves:svg.firstElementChild,mark:svg.lastElementChild};
    const sample=e=>{
      const rect=svg.getBoundingClientRect();
      return clamp(((e.clientX-rect.left)*g.width/rect.width-g.left)/(g.right-g.left)*v.model.count,v.model.end);
    };
    svg.onpointerdown=e=>{
      if(!v.seek||e.button!==0)return;
      svg.setPointerCapture?.(e.pointerId);
      v.seek(sample(e));
    };
    svg.onpointermove=e=>{
      if(!v.seek)return;
      const i=sample(e);
      if(svg.hasPointerCapture?.(e.pointerId)){if(i!==v.index)v.seek(i);}
      else if(e.pointerType==='mouse')cursor(v,i);
    };
    svg.onpointerleave=()=>cursor(v,v.index);
    svg.onkeydown=e=>{
      if(!v.seek)return;
      const i=v.index??0,limit=v.model.end;
      const k={ArrowLeft:i-1,ArrowDown:i-1,ArrowRight:i+1,ArrowUp:i+1,Home:0,End:limit,PageUp:i+10,PageDown:i-10}[e.key];
      if(k!=null){e.preventDefault();v.seek(clamp(k,limit));}
    };
    return g;
  });
  if(typeof ResizeObserver!=='undefined'){
    v.observer=new ResizeObserver(()=>{
      if(section.parentNode!==parent){v.observer.disconnect();return;}
      if(v.graphs.some(g=>Math.abs(g.svg.getBoundingClientRect().width-g.width)>1))render(v);
    });
    v.observer.observe(section);
  }
  views.set(parent,v);return v;
}

// Keep all controls and focus in place while frames arrive.
export function telemetry(container,c,nominal,simulation=null,index=null,onSeek=null){
  let v=views.get(container);
  if(!v||v.section.parentNode!==container){v?.observer?.disconnect();v=setup(container);}
  if(!simulation&&v.tab>2)v.tab=0;
  if(v.link>c.links)v.link=0;
  // Scrubbing changes only the cursor. Retain the curves and their focus.
  const same=v.c===c&&v.plan===nominal&&v.run?.closed===simulation?.closed&&
    (!simulation||v.model.end===simulation.closed.controls.length)&&!!v.seek===!!onSeek;
  Object.assign(v,{c,plan:nominal,run:simulation,index,seek:onSeek});
  if(same)cursor(v,index);else render(v);
}
