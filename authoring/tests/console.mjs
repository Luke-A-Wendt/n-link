// Run with Node 22.7+. Exercise index.html, live.js and the numerical worker
// together, using a small DOM stand-in. No network, layout or GPU required.
// --slow-worker delays each new worker beyond the fastest control period.
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import {Worker as Thread,isMainThread,parentPort,workerData} from 'node:worker_threads';
import {setTimeout as wait} from 'node:timers/promises';

if(!isMainThread){
  globalThis.self={postMessage:(msg,transfer)=>parentPort.postMessage(msg,transfer)};
  if(process.argv.includes('--slow-worker'))await wait(130);
  const {installNodeWorker}=await import('./engine.mjs');
  await installNodeWorker(workerData);
  parentPort.on('message',data=>self.onmessage({data}));
}else await run();

async function run(){
  const threads=new Set(),requests=[],probes=[],fetches=[];
  globalThis.Worker=class{
    constructor(url){
      assert.equal(url.href,new URL('../../solver/worker.js',import.meta.url).href);
      this.worker=new Thread(new URL(import.meta.url),{workerData:url.href,argv:process.argv.slice(2)});
      threads.add(this.worker);
      this.worker.on('message',data=>this.onmessage?.({data}));
      this.worker.on('error',err=>this.onerror?.(err));
    }
    postMessage(data,transfer){
      if(data.type==='probe')probes.push(data.engine);
      if(data.type==='solve')requests.push({engine:data.engine,n:data.model.q.length,cap:data.options.maxIterations});
      this.worker.postMessage(data,transfer);
    }
    terminate(){
      // Node may emit already queued messages while terminate() resolves.
      // Browser terminate() discards these, including solver progress events.
      this.onmessage=this.onerror=null;
      threads.delete(this.worker);void this.worker.terminate();
    }
  };
  const ids=new Map(),walk=node=>[node,...node.children.flatMap(walk)];
  class Element{
    constructor(tag){
      this.tag=tag;this.attrs={};this.dataset={};this.children=[];this.listeners={};
      this.classList={toggle(){}};this.style={setProperty(){}};
      this.text='';this.value='';this.hidden=this.disabled=this.checked=false;
      this.clientWidth=630;
    }
    set textContent(v){this.text=String(v);}
    get textContent(){return this.text;}
    set value(v){this.val=String(v);}
    get value(){return this.val;}
    setAttribute(k,v){this.attrs[k]=String(v);}
    append(...nodes){for(const e of nodes){e.parentNode=this;this.children.push(e);}}
    replaceChildren(...nodes){
      for(const old of this.children){
        old.parentNode=null;
        for(const e of walk(old))if(e.id)ids.delete(e.id);
      }
      this.children=[];this.append(...nodes);
    }
    get innerHTML(){return this.html;}
    set innerHTML(s){
      assert.doesNotMatch(s,/NaN|Infinity|undefined/);
      this.html=s;this.replaceChildren();
      if(this.tag==='g'||this.className==='osc-data')return;
      const stack=[this];
      for(const [token,end,tag,attrs] of s.matchAll(/<(\/?)([\w-]+)([^>]*)>|[^<]+/g)){
        const top=stack.at(-1);
        if(!tag){top.text+=token.trim();continue;}
        if(end){
          assert.equal(stack.pop().tag,tag);
          if(tag==='option'){
            if(!('value' in top.attrs))top.value=top.textContent;
            if(top.selected||!top.parentNode.value)top.parentNode.value=top.value;
          }
          continue;
        }
        const node=new Element(tag);top.append(node);
        for(const [,k,v] of attrs.matchAll(/([\w-]+)(?:="([^"]*)")?/g)){
          node.setAttribute(k,v??'');node[k==='class'?'className':k]=v??true;
        }
        if(node.id){assert(!ids.has(node.id),'Duplicate ID '+node.id);ids.set(node.id,node);}
        if(!['input','img','hr','br','link','meta'].includes(tag)&&!attrs.endsWith('/'))stack.push(node);
      }
    }
    addEventListener(k,fn){this.listeners[k]=fn;}
    focus(){document.activeElement=this;}
    blur(){this.onblur?.();}
    getContext(){return null;}
    getScreenCTM(){return {a:.75,b:0,c:0,d:.75,e:45,f:82};}
    setPointerCapture(id){this.capture=id;}
    click(){
      for(let p=this;p;p=p.parentNode)assert(!p.disabled&&!p.hidden,'Unavailable '+(this.id||this.text));
      return this.onclick();
    }
  }
  const html=await readFile(new URL('../../index.html',import.meta.url),'utf8');
  assert.match(html,/<script type="module" src="live.js"/);
  assert.match(html,/<a class="brand" href="index.html">n-link<\/a>/);
  assert.match(html,/<a class="mathLink" href="math.html">MATH<\/a>/);
  const body=new Element('body');
  body.innerHTML=html.split(/<body[^>]*>/)[1].split('</body>')[0];
  const el=id=>{assert(ids.has(id),'Missing #'+id);return ids.get(id);};
  const txt=id=>el(id).textContent,press=id=>el(id).click();
  const group=(id,cls)=>walk(el(id)).filter(e=>e.className===cls);
  globalThis.document=Object.assign(new Element('document'),{createElement:t=>new Element(t),getElementById:el});
  globalThis.window=new Element('window');
  globalThis.location=new URL('https://test.invalid/n-link/');
  globalThis.history={replaceState(a,b,url){globalThis.location=new URL(url);}};
  globalThis.fetch=async url=>{
    fetches.push(String(url));
    assert.fail('Live MPC should start without fetching a guide: '+url);
  };
  globalThis.requestAnimationFrame=f=>setTimeout(()=>f(performance.now()),8);
  globalThis.cancelAnimationFrame=clearTimeout;
  const until=async(predicate,what)=>{
    const start=Date.now();
    while(!predicate()){
      if(/interrupted|Select a link count/.test(txt('mode'))||Date.now()-start>15000){
        throw Error(what+' · '+['mode','stateNote','health','reason','missed'].map(txt).join(' · '));
      }
      await wait(5);
    }
  };
  const set=(e,v,event='oninput')=>{
    if(typeof e==='string')e=el(e);
    if(e.type==='checkbox')e.checked=v;else e.value=v;
    e[event]({target:e});
  };
  const key=(b,k)=>{
    let stopped=false;
    b.onkeydown({key:k,preventDefault(){stopped=true;}});
    assert(stopped);
  };
  const stage=el('stage');
  function point(kind){
    const m=stage.getScreenCTM();
    const n=+location.searchParams.get('links');
    const j=kind==='tip'?n:kind==='cart'?0:kind;
    const [,x,y]=el('node-'+j).attrs.transform.match(/translate\(([^ ]+) ([^)]+)\)/);
    return [m.a*x+m.e,m.d*y+m.f];
  }
  function pointer(name,[x,y],id=5){
    let stopped=false;
    stage.listeners['pointer'+name]({clientX:x,clientY:y,pointerId:id,pointerType:'touch',button:0,preventDefault(){stopped=true;}});
    return stopped;
  }
  function visibility(hidden){
    document.hidden=hidden;document.listeners.visibilitychange();
  }
  try{
    await import('../../live.js');
    await until(()=>!el('pause').disabled&&txt('active')==='GPU unavailable','startup');
    assert.equal(el('engine').value,'auto');
    for(const option of el('engine').children){
      assert(['auto','cpu','webgpu','webgl'].includes(option.value));
      if(option.value==='cpu')assert.match(option.textContent,/Ipopt/);
    }
    assert.deepEqual(probes,['webgpu','webgl']);assert.match(txt('reason'),/WebGPU/i);
    assert.equal(location.searchParams.get('links'),'2');
    assert.equal(el('links').children.length,7);
    // No graphics surface exists in this harness. Local nonlinear MPC
    // must continue without substituting another QP solver.
    const initial=+txt('returns');
    await until(()=>+txt('returns')>initial,'local MPC during graphics outage');
    assert.equal(requests.length,0);
    assert.match(txt('route'),/Local iLQR/);
    assert.match(txt('health'),/without QP refinement/);
    assert.match(txt('latency'),/^[\d.]+ ms$/);
    assert.equal(stage.attrs.viewBox,'0 0 840 412');
    assert.equal(el('chip').dataset.state,'offline');
    assert.equal(el('useIpopt').hidden,false);
    for(const key of ['gpuQPs','gpuIterations','gpuCopies','total'])assert.equal(txt(key),'0');
    assert.match(el('pose').innerHTML,/tipMetal/);
    const switches=['noiseSwitch','observerSwitch','pathSwitch'];
    assert.deepEqual(walk(el('noiseSwitch').parentNode.parentNode).filter(e=>e.role==='switch').map(e=>e.id),switches);
    for(const id of switches){
      assert(walk(el('arena')).includes(el(id)));
      assert.equal(el(id).role,'switch');
      assert(el(id).checked);
    }
    const velocityInputs=()=>group('noise','mix-number').filter(input=>input.disabled);
    assert.equal(velocityInputs().length,3);
    assert.equal(txt('velocitySource'),'Position observer');
    set('observerSwitch',false,'onchange');
    await until(()=>txt('velocitySource')==='Direct sensors','direct readback');
    assert.equal(velocityInputs().length,0);
    const updates=+txt('returns');
    set('pathSwitch',false,'onchange');
    assert.equal(el('path').innerHTML,'');
    assert.doesNotMatch(el('path').innerHTML,/stroke-dasharray/);
    set('noiseSwitch',false,'onchange');
    assert(group('noise','mix-number').every(e=>+e.value===0));
    await until(()=>+txt('returns')>updates,'ongoing MPC with both switches off');
    set('noiseSwitch',true,'onchange');
    assert(group('noise','mix-number').every(e=>+e.value>0));
    set('pathSwitch',true,'onchange');
    assert.match(el('path').innerHTML,/stroke-dasharray/);
    press('pause');assert.equal(txt('mode'),'Paused');
    const time=txt('clock');
    set('observerSwitch',true,'onchange');
    assert.equal(txt('velocitySource'),'Switching next sample');
    set('observerSwitch',false,'onchange');
    await wait(160);assert.equal(time,txt('clock'));
    set('pathSwitch',false,'onchange');assert.equal(el('path').innerHTML,'');
    assert.equal(el('pathSwitch').checked,false);
    set('pathSwitch',true,'onchange');assert.match(el('path').innerHTML,/stroke-dasharray/);
    assert.equal(el('pathSwitch').checked,true);
    assert(el('path').innerHTML.split('<polyline').length>2);

    for(const id of ['tap','magnitude','power','tip','cart','direction','left','right'])assert(!ids.has(id));
    const config=el('config');
    assert(!config.open);
    const panels=['signalsPanel','activityPanel','noisePanel','solverPanel','plantPanel','valuesPanel'];
    for(const name of panels){
      assert(walk(config).includes(el(name)));
      assert(!el(name).open);
    }
    for(const name of ['clock','tilt','velocity','rigForce','holdTime','impulse-log','health','scope','hz','stateNote'])
      assert(walk(config).includes(el(name)));
    assert(!walk(el('hotspots')).some(node=>'stroke-dasharray' in node.attrs));
    assert.equal(group('scope','osc-data')[0].innerHTML,undefined);
    // While paused, motion remains frozen between input events. Each
    // release applies one impulse, even with competing or canceled pointers.
    const tip=point('tip'),joint=point(1),cart=point('cart');
    const velocity=txt('velocity');
    assert(pointer('down',cart));pointer('up',[cart[0]-105,cart[1]+140]);
    assert.notEqual(txt('velocity'),velocity);
    assert.match(txt('impulse-log'),/Cart .*3 N·s left/);
    assert(pointer('down',tip));assert.equal(stage.capture,5);
    pointer('move',[tip[0],tip[1]-240]);
    assert.match(el('effect').innerHTML,/rotate\(-90\)/);assert.doesNotMatch(el('effect').innerHTML,/N·s/);
    pointer('up',tip,6);assert.equal(txt('impacts'),'1');
    pointer('up',[tip[0],tip[1]-240]);assert.match(txt('impulse-log'),/Tip .*12 N·s up/);
    assert(pointer('down',cart));pointer('cancel',cart);pointer('up',cart);assert.equal(txt('impacts'),'2');
    assert(!pointer('down',[0,0]));pointer('up',[0,0]);assert.equal(txt('impacts'),'2');
    assert(pointer('down',joint));pointer('up',[joint[0]+52.5,joint[1]]);
    assert.match(txt('impulse-log'),/Joint 1 .*0.75 N·s right/);
    key(el('node-1'),'ArrowDown');assert.equal(txt('impacts'),'4');
    assert.match(txt('impulse-log'),/Joint 1 .*1.5 N·s down/);
    assert.equal(txt('clock'),time);
    config.open=true;el('noisePanel').open=true;el('valuesPanel').open=true;
    const [off,preset]=group('noise','mix-presets')[0].children;
    off.click();const channels=group('noise','mix-number');
    assert.equal(el('noiseSwitch').checked,false);
    assert.equal(channels.length,13);assert(channels.every(e=>+e.value===0));
    for(const label of ['Motor force actuator','Link 2 angle sensor','Cart speed state']){
      const ch=channels.find(e=>e.attrs['aria-label'].startsWith(label));
      set(ch,.004);key(ch,'Enter');assert.equal(+ch.value,.004);
    }
    assert.equal(group('noise','mix-count')[0].textContent,'3 / 13 active');
    assert.equal(el('noiseSwitch').checked,true);
    const saved=channels.map(e=>e.value);
    set('noiseSwitch',false,'onchange');assert(channels.every(e=>+e.value===0));
    set('noiseSwitch',true,'onchange');assert.deepEqual(channels.map(e=>e.value),saved);
    assert.equal(txt('clock'),time);press('pause');
    await until(()=>txt('clock')!==time,'resume after taps');
    preset.click();assert.equal(txt('impacts'),'4');
    el('plantPanel').open=true;const mass=el('massScale').value;
    set('massScaleBox',1.02);assert.equal(+el('massScale').value,1.02);
    set('lengthScale',1.01);assert.equal(+el('lengthScaleBox').value,1.01);
    set('filter',false,'onchange');press('restorePlant');assert.equal(el('massScale').value,mass);
    set('filter',true,'onchange');
    el('solverPanel').open=true;
    press('useIpopt');set('horizon',12,'onchange');set('budget',32,'onchange');
    assert.equal(location.searchParams.get('engine'),'cpu');
    await until(()=>txt('active')==='Ipopt WASM'&&+txt('total')>=2,'explicit Ipopt activation');
    assert.equal(txt('lastEngine'),'Ipopt WASM');
    assert.match(txt('route'),/WebAssembly/);
    assert.equal(el('useIpopt').hidden,true);
    for(const key of ['gpuQPs','gpuIterations','gpuCopies'])assert.equal(txt(key),'0');
    await until(()=>txt('resolution').includes('next 12 commands')&&requests.some(q=>q.n===12&&q.cap===32),'QP moves and budget');
    assert.match(txt('window'),/^36 steps/);
    const explicitSolves=requests.length;
    press('retry');await until(()=>probes.length===4&&txt('active')==='GPU unavailable','GPU retry');
    assert.equal(el('engine').value,'auto');
    el('signalsPanel').open=true;el('signalsPanel').listeners.toggle();
    assert(group('scope','osc-data')[0].innerHTML);
    press('upright');assert.equal(txt('impacts'),'0');
    await until(()=>txt('mode')==='Balancing','upright hold');
    const active=point('cart');assert(pointer('down',active));pointer('up',active);
    assert.equal(txt('impacts'),'1');
    await until(()=>!group('scope','osc-key')[0].hidden,'tap marker on running chart');
    for(const b of group('scope','osc-view')[0].children){
      b.click();
      assert.equal(b.attrs['aria-pressed'],'true');
      for(const panel of group('scope','osc-data'))assert.match(panel.innerHTML,/−12 s/);
    }
    visibility(true);const old=txt('clock');await wait(160);assert.equal(old,txt('clock'));
    visibility(false);await until(()=>txt('clock')!==old,'foreground resume');
    const seed=()=>{
      const value=location.searchParams.get('seed');
      assert.equal(value,el('trialSeed').value);
      assert(Number.isInteger(+value)&&+value>=0&&+value<=4294967295);
      return value;
    };
    const before=seed();
    press('hang');assert.notEqual(seed(),before);
    assert.equal(txt('impacts'),'0');assert.equal(txt('mode'),'Swing-up');
    assert(parseFloat(txt('tilt'))>175);
    // Run must restore both the noise and the planning proposal streams.
    // Compare the first forecasts before the next sensor packet arrives.
    const start=value=>{
      el('trialSeed').value=value;press('repeatSeed');assert.equal(seed(),String(value));
      assert.equal(txt('returns'),'1');
      assert.match(el('path').innerHTML,/stroke-dasharray/);
      return {force:txt('rigForce'),forecast:el('path').innerHTML};
    };
    const first=start(1122),second=start(1123);
    assert.notEqual(first.forecast,second.forecast);
    assert.deepEqual(start(1122),first);
    set('observerSwitch',true,'onchange');
    press('newSeed');assert.notEqual(seed(),'1122');
    set('noiseSwitch',false,'onchange');set('pathSwitch',false,'onchange');
    press('hang');
    assert(group('noise','mix-number').every(input=>+input.value===0));
    assert.doesNotMatch(el('path').innerHTML,/stroke-dasharray/);
    for(const n of [1,3,4,5,6,7,2]){
      el('links').children[n-1].click();
      await until(()=>!el('pause').disabled,'switch to '+n+' links');
      assert.equal(location.searchParams.get('links'),String(n));
      assert.equal(el('planningLink').href,'planner.html?links='+n);
      assert.equal(group('noise','mix-number').length,1+4*(n+1));
      if(n===1){
        assert(group('noise','mix-number').every(input=>+input.value===0));
        assert.doesNotMatch(el('path').innerHTML,/stroke-dasharray/);
        set('noiseSwitch',true,'onchange');set('pathSwitch',true,'onchange');
      }
      assert(group('noise','mix-number').every(input=>+input.value>0));
      assert.equal(velocityInputs().length,n+1);
      assert.equal(txt('velocitySource'),'Position observer');
      assert.equal(el('hotspots').children.length,n+1);
      assert.equal(txt('timeBudget'),'100 ms budget');
      assert.equal(stage.attrs.viewBox,'0 0 840 412');
      assert.match(el('pose').innerHTML,/tipMetal/);
      assert.equal(txt('impacts'),'0');
    }
    // A phone-sized seven-link chain has overlapping touch hit areas.
    // Pick the nearest actual node, and retain it throughout the gesture.
    stage.clientWidth=340;
    stage.getScreenCTM=()=>({a:.55,b:0,c:0,d:.55,e:0,f:0});
    el('links').children[6].click();
    await until(()=>!el('pause').disabled,'select seven links');
    press('pause');
    assert.equal(stage.attrs.viewBox,'156 0 528 412');
    stage.clientWidth=720;window.listeners.resize();assert.equal(stage.attrs.viewBox,'0 0 840 412');
    stage.clientWidth=340;window.listeners.resize();assert.equal(stage.attrs.viewBox,'156 0 528 412');
    for(let j=0;j<=7;j++){
      const p=point(j);
      assert(pointer('down',p));pointer('move',[p[0]+9,p[1]]);
      pointer('up',[p[0]+40,p[1]]);
      assert.equal(txt('impacts'),String(j+1));
      assert(txt('impulse-log').startsWith(j===7?'Tip':j?'Joint '+j:'Cart'));
    }
    assert(!el('effect').innerHTML.includes('N·s'));
    const previous=seed();press('hang');assert.notEqual(seed(),previous);
    const resumed=+txt('returns');
    await until(()=>+txt('returns')>resumed,'local MPC after switching links');
    assert.deepEqual(fetches,[]);
    assert.equal(requests.length,explicitSolves,'automatic graphics retry triggered an unrequested QP');
    assert(requests.length>=2&&requests.every(q=>q.engine==='cpu'));
    console.log('Live console passed',{fetches:fetches.length,probes:probes.length,workerRequests:requests.length});
  }finally{
    window.listeners.pagehide?.({persisted:false});
    const {releaseIdleSolvers}=await import('../../solver/solve.js');releaseIdleSolvers();
    await Promise.all([...threads].map(t=>t.terminate()));
  }
}
