// Run with node authoring/tests/interface.mjs. The test loads main.js, planner.html,
// local reference files and Ipopt WASM with the Node worker loader. A small DOM stand-in
// exercises event handlers without a browser, network, layout or GPU timings.
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import {Worker as Thread,isMainThread,parentPort,workerData} from 'node:worker_threads';
import {setTimeout as delay} from 'node:timers/promises';

if(!isMainThread){
  // Mirror the browser worker message protocol on a real Node worker thread.
  globalThis.self={postMessage:(data,transfer)=>parentPort.postMessage(data,transfer)};
  const {installNodeWorker}=await import('./engine.mjs');
  await installNodeWorker(workerData);
  parentPort.on('message',data=>self.onmessage({data}));
}else await exercise();

async function exercise(){
  let calls=0,download,interrupt;
  const threads=new Set();
  globalThis.Worker=class{
    constructor(url){
      assert.equal(url.href,new URL('../../solver/worker.js',import.meta.url).href);
      this.thread=new Thread(new URL(import.meta.url),{workerData:url.href});
      threads.add(this.thread);
      this.thread.on('message',data=>this.onmessage?.({data}));
      this.thread.on('error',error=>this.onerror?.(error));
    }
    postMessage(data){
      assert.equal(data.type,'solve');assert.equal(data.engine,'cpu');
      this.thread.postMessage(data);calls++;
      if(interrupt){queueMicrotask(interrupt);interrupt=null;}
    }
    terminate(){this.onmessage=this.onerror=null;threads.delete(this.thread);void this.thread.terminate();}
  };
  const ids=new Map(),forest=node=>[node,...node.children.flatMap(forest)];
  class Element{
    constructor(tag){
      this.tag=tag;this.children=[];this.attrs={};this.dataset={};this.listeners={};
      this.style={setProperty(){}};this.classList={toggle(){}};
      this.text='';this.html='';this.value='';this.hidden=this.checked=this.disabled=false;
    }
    set textContent(s){this.text=String(s);}
    get textContent(){return this.text;}
    set value(v){this.val=String(v);}
    get value(){return this.val;}
    get firstElementChild(){return this.children[0];}
    get lastElementChild(){return this.children.at(-1);}
    append(child){child.parentNode=this;this.children.push(child);}
    replaceChildren(...children){
      for(const old of this.children){
        old.parentNode=null;
        for(const child of forest(old))if(child.id)ids.delete(child.id);
      }
      this.children=[];for(const child of children)this.append(child);
    }
    setAttribute(name,value){this.attrs[name]=String(value);}
    removeAttribute(name){delete this.attrs[name];}
    set innerHTML(markup){
      assert.doesNotMatch(markup,/NaN|Infinity|undefined/);
      this.html=markup;this.replaceChildren();
      // Parse only static and dynamically built controls or SVG containers.
      // Dense chart paths are kept verbatim for finite-value checks.
      if(this.tag==='g'||this.tag==='svg'&&this.id!=='stage')return;
      const stack=[this];
      for(const [token,end,name,raw] of markup.matchAll(/<(\/?)([\w-]+)([^>]*)>|[^<]+/g)){
        const top=stack.at(-1);
        if(!name){top.text+=token.trim();continue;}
        if(end){assert.equal(stack.pop().tag,name);continue;}
        const child=new Element(name);top.append(child);
        for(const [,key,val] of raw.matchAll(/([\w-]+)(?:="([^"]*)")?/g)){
          child.setAttribute(key,val??'');child[key]=val??true;
        }
        if(child.id){assert(!ids.has(child.id),'Duplicate ID '+child.id);ids.set(child.id,child);}
        if(name==='option'&&(child.selected||!top.value))top.value=child.value;
        if(!['input','img','br','hr','link','meta'].includes(name)&&!raw.endsWith('/'))stack.push(child);
      }
    }
    get innerHTML(){return this.html;}
    querySelectorAll(sel){return forest(this).slice(1).filter(a=>
      sel.startsWith('.')?a.class?.split(' ').includes(sel.slice(1)):
      sel.startsWith('#')?a.id===sel.slice(1):sel==='[aria-pressed=true]'?a.attrs['aria-pressed']==='true':a.tag===sel);}
    querySelector(sel){return this.querySelectorAll(sel)[0]??null;}
    addEventListener(name,fn){this.listeners[name]=fn;}
    getBoundingClientRect(){return {left:0,width:540};}
    checkValidity(){return this.querySelectorAll('input').every(i=>i.type!=='number'||(
      (!i.required||i.value!=='')&&Number.isFinite(+i.value)&&+i.value>=+i.min&&+i.value<=+i.max&&(i.step!=='1'||Number.isInteger(+i.value))));}
    reportValidity(){return this.checkValidity();}
    close(){this.open=false;}showModal(){this.open=true;}
    click(){
      if(this.tag==='a'){assert.match(this.download,/\.json$/);return;}
      for(let a=this;a;a=a.parentNode)assert(!(a.hidden||a.disabled),'Unavailable '+(this.id||this.text));
      return this.onclick();
    }
  }
  const html=await readFile(new URL('../../planner.html',import.meta.url),'utf8');
  const body=new Element('body');
  body.innerHTML=html.split(/<body[^>]*>/)[1].split('</body>')[0];
  const el=id=>{assert(ids.has(id),'Missing element #'+id);return ids.get(id);};
  globalThis.document={createElement:tag=>new Element(tag),getElementById:el};
  globalThis.window={addEventListener(){}};
  globalThis.location=new URL('https://test.invalid/control/?engine=cpu');
  globalThis.history={replaceState(_a,_b,url){globalThis.location=new URL(url);}};
  globalThis.fetch=async url=>{
    assert(url.href.startsWith(new URL('../../pendulum/guides/',import.meta.url).href));
    return {ok:true,json:async()=>JSON.parse(await readFile(url,'utf8'))};
  };
  globalThis.requestAnimationFrame=f=>setTimeout(()=>f(performance.now()),4);
  globalThis.cancelAnimationFrame=clearTimeout;
  URL.createObjectURL=file=>{download=file;return 'blob:simulation';};
  URL.revokeObjectURL=()=>{};
  const mode=()=>el('mode').textContent,note=()=>el('status').textContent;
  const press=id=>el(id).click(),node=()=>+el('seek').value;
  const until=async (condition,description)=>{
    const t=Date.now();
    while(!condition()){
      if(Date.now()-t>20000)throw Error(description+' timed out. '+mode()+' · '+note());
      await delay(2);
    }
  };
  const seek=i=>{el('seek').value=i;el('seek').oninput();};
  try{
    await import('../../main.js');
    await until(()=>!el('controls').disabled,'startup');
    assert.equal(el('engine').value,'cpu');
    for(const option of el('engine').children){
      assert(['gpu','cpu','webgpu','webgl'].includes(option.value));
      if(option.value==='cpu')assert.match(option.textContent,/Ipopt/);
    }
    const links=el('links').children;
    assert.equal(links.length,7);assert.equal(location.searchParams.get('links'),'3');
    for(const b of [...links].reverse()){
      await b.click();
      assert.equal(location.searchParams.get('links'),b.textContent);
      assert.equal(mode(),'Verified start',note());
      assert.equal(el('verdict').textContent,'Path verified');
      assert.match(el('pose').innerHTML,/tipMetal/);
      press('more');assert(el('options').checkValidity(),'Advanced settings on link '+b.textContent);press('dismiss');
    }
    el('samples').value='5';el('settings').listeners.input();
    assert(el('play').disabled);assert(!el('settings').checkValidity());
    await press('reset');
    assert(el('settings').checkValidity());assert.equal(mode(),'Verified start');
    press('more');assert(el('advanced').open);assert(el('options').checkValidity());
    press('ideal');assert.equal(el('angleSensor').value,'0');press('dismiss');
    press('more');assert(+el('angleSensor').value>0);
    press('ideal');el('options').onsubmit({preventDefault(){}});
    assert(!el('advanced').open);press('more');assert.equal(el('mass').value,'1');
    assert.equal(el('angleSensor').value,'0');press('dismiss');
    await press('reset');
    press('play');await until(()=>node()>=2,'playback');
    press('play');assert.equal(mode(),'Paused');const old=node();
    await delay(25);assert.equal(node(),old);press('step');assert.equal(node(),old+1);
    press('back');assert.equal(node(),old);
    el('pace').value='0';
    interrupt=()=>press('stop');await press('plan');assert.equal(calls,1);
    assert.equal(mode(),'Stopped');assert(!el('run').disabled);
    await press('plan');
    assert.equal(mode(),'Optimized plan',note());
    assert.equal(el('verdict').textContent,'Path verified');assert(calls>0);
    const nominalCalls=calls;
    const running=press('run');
    await until(()=>!el('push').disabled&&node()>=30,'live MPC');
    press('play');assert.equal(mode(),'Paused');assert(!el('step').disabled);
    await delay(120);
    const paused=node();
    await delay(40);assert.equal(node(),paused);
    press('push');assert(el('push').disabled);
    press('step');await until(()=>node()===paused+1,'single-step');await delay(40);
    assert.equal(node(),paused+1);assert.equal(mode(),'Paused');
    assert.match(el('actionHint').textContent,/Push applied/);
    press('play');await running;
    assert.equal(mode(),'MPC review',note());assert(!el('seek').disabled);
    assert.match(el('backend').textContent,/Ipopt WASM/);
    const count=node();
    assert.equal(+el('seek').max,count);assert(calls>=nominalCalls+count-1);
    seek(paused+1);assert.equal(node(),paused+1);
    const withGhost=el('pose').innerHTML;
    el('ghost').checked=false;el('ghost').onchange();assert.notEqual(el('pose').innerHTML,withGhost);
    const plots=el('plots');
    for(const b of plots.querySelector('.nlp-tabs').children)b.click();
    const graph=plots.querySelector('.nlp-grid').querySelector('svg');graph.onkeydown({key:'ArrowRight',preventDefault(){}});
    assert.equal(node(),paused+2);
    press('download');
    const log=JSON.parse(await download.text()),{updates,closed}=log.simulation;
    assert.equal(log.options.engine,'cpu');
    assert(updates.slice(1).every(row=>row.attempts.every(a=>a.backend==='Ipopt WASM')));
    assert.equal(updates.length,count);assert.equal(closed.violations,0);
    assert.equal(updates.filter(u=>u.kick).length,1);
    assert.equal(updates[paused].kick,log.options.kick);
    assert(log.audit.pass);assert.equal(log.options.steps,count);
    seek(count-2);press('play');await until(()=>mode()==='Review','replay');assert.equal(node(),count);
    const again=press('run');
    await until(()=>!el('push').disabled&&node()>2,'second run');press('play');await delay(80);
    press('stop');await again;
    assert.equal(mode(),'Stopped');assert(el('stop').hidden);assert(!el('run').disabled);
    seek(1);assert.equal(node(),1);await press('reset');assert.equal(mode(),'Verified start');
    el('trialsN').value='3';el('multiplier').value='1';
    el('trialPush').checked=true;
    await press('trialRun');
    assert.match(el('trialReport').innerHTML,/3 of 3 reached upright/);
    press('download');
    const log2=JSON.parse(await download.text());
    assert.equal(log2.trials.length,3);
    assert(log2.trials.every((r,i)=>r.success&&r.seed===log2.options.seed+i&&r.replans===159&&r.kickTime===5));
    console.log('Interface checks passed',{presets:links.length,commands:count,replans:updates.length-1,workerRequests:calls});
  }finally{
    if(!el('stop').hidden){press('stop');await delay(10);}
    const {releaseIdleSolvers}=await import('../../solver/solve.js');
    releaseIdleSolvers();
    await Promise.all([...threads].map(w=>w.terminate()));
  }
}
