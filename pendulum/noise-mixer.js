// Internal state diffusion uses SI units per √s. Motor and sensor deviations are per sample.
// Use one DOM node per input throughout each gesture. Neither the simulator
// nor its random stream needs to restart when a channel is edited.
const degrees=180/Math.PI;
const ticks=1000;
const fmt=x=>String(+x.toPrecision(8));
function node(tag,cls,text){
  const el=document.createElement(tag);
  if(cls)el.className=cls;
  if(text!=null)el.textContent=text;
  return el;
}
function insert(parent,...children){
  for(const child of children)parent.append(child);
}
function label(el,text){el.setAttribute('aria-label',text);return el;}

export function noiseMixer(container,c,levels,onChange=()=>{}){
  const d=c.links+1;
  const controls=[],presets=[],groups=[];
  const root=node('section','mix-panel');
  label(root,'Independent noise levels');
  const top=node('div','mix-top'),modes=node('div','mix-presets');
  const count=node('span','mix-count');
  insert(top,modes,count);
  const h=c.dt??.1;
  const intro=node('p','mix-info');
  const message=node('div','mix-error');
  message.hidden=true;
  message.setAttribute('role','status');
  const body=node('div','mix-body'),head=node('div','mix-line mix-head');
  const choose=label(node('select','mix-filter'),'Show cart and link channels');
  for(let i=-1;i<d;i++){
    const option=node('option','',i<0?'All':i===0?'Cart':'Link '+i);
    option.value=String(i);
    choose.append(option);
  }
  choose.value='-1';
  choose.onchange=()=>{
    for(let i=0;i<groups.length;i++)groups[i].hidden=+choose.value>=0&&+choose.value!==i;
    body.scrollTop=0;
  };
  const column=(key,title,description)=>{
    const el=node('span','mix-'+key,title);
    el.title=description;
    return el;
  };
  insert(head,choose,column('process','State / √s','Diffusion amplitude in the row units per square root second'),column('sensor','Sensor σ','Measurement error standard deviation per reading'));
  body.append(head);

  let closed=false,mutedProfile=null;
  const enabled=()=>controls.some(ch=>ch.read()>0);
  // Retain unrounded SI values, including any deliberately silent channels.
  // Both the live switch and the Off preset use this same mute operation.
  function setEnabled(on){
    if(closed||on===enabled())return;
    if(!on)mutedProfile=controls.map(ch=>ch.read());
    controls.forEach((ch,i)=>ch.write(on?(mutedProfile?.[i]??ch.preset(1)):0));
    refresh();onChange(on);
  }
  function updateCounters(){
    const used=controls.filter(ch=>!ch.bypassed());
    const n=used.filter(ch=>ch.read()>0).length;
    count.textContent=n+' / '+used.length+' active';
    intro.textContent='State σ is multiplied by '+Number(Math.sqrt(h).toPrecision(4))+' (√Δt) each '+fmt(h*1000)+' ms. Sensor and motor σ apply per sample.'+
      (levels.observer?' Velocity sensors are off while Observer is on. Their settings are saved.':'');
    for(const {factor,button} of presets){
      const match=controls.every(ch=>ch.read()===ch.preset(factor));
      button.setAttribute('aria-pressed',String(match&&(n>0||!factor)));
    }
  }
  function channel(key,index,axis,unit,max,scale=1){
    const bypassed=()=>key==='sensor'&&index>=d&&levels.observer;
    const read=()=>key==='input'?levels.input:levels[key][index];
    // Snapshot the shared preset, retaining the original
    // floating-point values so switching off and back on is lossless.
    const original=read();
    max=Math.max(max,original*scale*3);
    const preset=factor=>original*factor;
    if(key==='process')unit+=' / √s';
    const title=axis+' '+({process:'state diffusion',sensor:'sensor σ',input:'actuator σ'})[key]+' ('+unit+')';
    const box=node('div','mix-cell mix-'+key);
    const input=label(node('input','mix-number'),title);
    Object.assign(input,{type:'number',min:'0',max:String(max),step:'any',inputMode:'decimal',autocomplete:'off',title:title+' · 0–'+fmt(max)});
    const slider=label(node('input','mix-fader'),title+' · logarithmic slider');
    Object.assign(slider,{type:'range',min:'0',max:String(ticks),step:'1'});
    // Smooth log1p scale with exact zero, resolving even 10^-8 m noise.
    const knee=Math.min(max*1e-7,(original>0?original*scale:max*1e-7)*.25);
    const logMax=Math.log1p(max/knee);
    const sync=(editing=false)=>{
      input.disabled=slider.disabled=!!bypassed();
      const value=read()*scale;
      if(!editing)input.value=fmt(value);
      const step=Math.round(ticks*Math.log1p(value/knee)/logMax);
      slider.value=String(Math.max(0,Math.min(ticks,step)));
      slider.style.setProperty('--mix-progress',slider.value/ticks*100+'%');
      slider.setAttribute('aria-valuetext',fmt(value)+' '+unit);
      input.setAttribute('aria-invalid','false');
      box.classList.toggle('mix-muted',value===0);
    };
    const write=v=>{
      if(key==='input')levels.input=v;
      else levels[key][index]=v;
    };
    function edit(value,editing=false){
      if(closed)return;
      message.hidden=true;
      write(value/scale);
      mutedProfile=null;
      sync(editing);updateCounters();onChange(enabled());
    }
    slider.oninput=()=>{
      const k=+slider.value;
      const value=k===ticks?max:knee*Math.expm1(logMax*k/ticks);
      edit(+value.toPrecision(3));
    };
    input.oninput=()=>{
      const v=+input.value;
      if(input.value!==''&&Number.isFinite(v)&&v>=0&&v<=max)edit(v,true);
      else{
        input.setAttribute('aria-invalid','true');
        message.textContent='Enter a value from 0 to '+fmt(max)+' '+unit+'.';
        message.hidden=false;
      }
    };
    input.onblur=()=>{sync();message.hidden=true;};
    input.onkeydown=e=>{
      if(e.key==='Enter'){e.preventDefault();input.blur();}
    };
    insert(box,input,slider);
    controls.push({read,write,preset,sync,bypassed});
    return box;
  }
  function name(title,unit){
    const text=node('div','mix-name',title);
    text.append(node('span','mix-unit',unit));
    return text;
  }
  const actuator=node('div','mix-line mix-force');
  insert(actuator,name('Motor σ','Force · N'),channel('input',0,'Motor force','N',c.force||100));
  for(let i=0;i<d;i++){
    const section=node('div','mix-pair');
    groups.push(section);
    for(const rate of [false,true]){
      const index=i+(rate?d:0);
      const title=i?'Link '+i:'Cart';
      const descriptor=i?(rate?'rate':'angle'):(rate?'speed':'position');
      const unit=i?(rate?'°/s':'°'):(rate?'m/s':'m');
      const max=i?(rate?90:30):(rate?2:.5);
      const row=node('div','mix-line mix-row');
      const args=[index,title+' '+descriptor,unit,max,i?degrees:1];
      insert(row,name(title,descriptor+' · '+unit),channel('process',...args),channel('sensor',...args));
      section.append(row);
    }
    body.append(section);
  }
  function refresh(){
    if(closed)return;
    for(const ch of controls)ch.sync();
    message.hidden=true;
    updateCounters();
  }
  for(const [factor,title] of [[0,'Off'],[1,'Preset'],[3,'3× preset']]){
    const button=node('button','',title);
    button.type='button';
    button.title=factor===0?'Set all noise to zero':factor===1?'Restore the shared preset':'Triple all preset standard deviations';
    button.onclick=()=>{
      if(closed)return;
      if(factor===0)return setEnabled(false);
      mutedProfile=null;
      for(const ch of controls)ch.write(ch.preset(factor));
      refresh();onChange(enabled());
    };
    presets.push({factor,button});modes.append(button);
  }
  insert(root,top,intro,actuator,message,body);
  container.replaceChildren(root);
  refresh();
  return {
    refresh,setEnabled,
    destroy(){
      closed=true;
      if(root.parentNode===container)container.replaceChildren();
    }
  };
}
