// Node 22+, no browser or dependencies. Verify scales, taps and traces
// on the rolling signal panel, including events from an old chain.
import assert from 'node:assert/strict';
import {scope} from '../../pendulum/scope.js';

class Element {
  constructor(tag){this.tag=tag;this.attrs={};this.style={};this.children=[];}
  setAttribute(k,v){this.attrs[k]=String(v);}
  append(...next){for(const child of next){child.parentNode=this;this.children.push(child);}}
  replaceChildren(...next){
    for(const child of this.children)child.parentNode=null;
    this.children.length=0;this.append(...next);
  }
}
let observer;
globalThis.ResizeObserver=class{
  constructor(cb){this.resize=cb;this.nodes=[];observer=this;}
  observe(el){this.nodes.push(el);}
  disconnect(){this.nodes.length=0;}
};
globalThis.document={createElement:t=>new Element(t)};
const root=new Element('main'),strip=scope(root);
const tree=e=>[e,...e.children.flatMap(tree)];
const get=cls=>tree(root).filter(e=>e.className===cls);
const tabs=get('osc-view')[0].children,links=get('osc-links')[0].children;
const read=()=>get('osc-value').map(e=>e.textContent);
let renders=0;
function check(){
  for(const el of get('osc-data')){
    assert.match(el.innerHTML,/^<svg/);
    assert.doesNotMatch(el.innerHTML,/NaN|Infinity|undefined/);
    assert.match(el.innerHTML,/−12 s/);
    assert.match(el.innerHTML,/>now</);
    assert.match(el.attrs['aria-label'],/Last 12 seconds/);
    assert(!el.innerHTML.includes('99e+'));
    renders++;
  }
}
for(let n=1;n<=7;n++){
  for(const dt of [.1,.05]){
    const c={links:n,dt,rail:1.5,speed:3};
    const r={tick:0,series:[],timings:[]};
    strip.render(c,r);
    check();assert.deepEqual(read(),['—','—']);
    const count=240,w=12/dt;
    for(let k=1;k<=count;k++){
      const latest=k===count,out=k===count-w-1;
      r.series.push({
        tick:k,rates:[.25,...Array(n).fill(-2)],rateError:[.125,...Array(n).fill(.001)],angles:Array.from({length:n},(_,i)=>(k%2?1:-1)*(178+i/5)),
        measured:latest?null:Array(n).fill(out?1e7:1e-6),estimated:latest?null:Array(n).fill(1e-7),
        force:latest?-2:Math.cos(k),tilt:latest?1.75:178,
        cart:latest?.7:Math.sin(k),velocity:latest?-.2:0,hit:k===count-13?1:0
      });
      if(k%5)r.timings.push({tick:k,iterations:17,ms:latest?0:5,late:k===count-3});
    }
    r.tick=count;strip.render(c,r);
    assert.equal(links.length,n+1);
    for(const width of [215,305,511,632]){
      observer.resize(observer.nodes.map(target=>({target,contentRect:{width}})));
      for(let i=0;i<tabs.length;i++){
        tabs[i].onclick();check();
        assert.equal(tabs[i].attrs['aria-pressed'],'true');
        assert.equal(get('osc-key')[0].hidden,false);
        if(i===0){
          links[0].onclick();assert.deepEqual(read(),['1.75°','−2 N']);
          links[n].onclick();check();
          assert.match(read()[0],/−1/);
          assert.doesNotMatch(get('osc-data')[0].innerHTML,/L[0-9.]+ [0-9.]+L[0-9.]+ [0-9.]+/);
        }
        if(i===1)assert.deepEqual(read(),['0.7 m','−0.2 m\/s']);
        if(i===2){
          assert.deepEqual(read(),['1.00e−6°','1.00e−7°']);
          assert.match(get('osc-data')[0].innerHTML,/e−6/);
        }
        if(i===4){
          assert.equal(links[0].textContent,'Cart');
          links[0].onclick();assert.deepEqual(read(),['0.25 m/s','0.125 m/s']);
          links[n].onclick();assert.deepEqual(read(),['−2 rad/s','0.001 rad/s']);
          assert.match(get('osc-data')[0].innerHTML,/stroke-dasharray="4 4"/);
        }
        if(i===3){
          assert.deepEqual(read(),['5 ms','17']);
          assert.match(get('osc-data')[0].innerHTML,/data-marker="tap"/);
        }
      }
    }
    r.tick+=w+1;strip.render(c,r);
    assert(get('osc-key')[0].hidden);assert.deepEqual(read(),['—','—']);
  }
}
strip.destroy();assert.equal(root.children.length,0);assert.equal(observer.nodes.length,0);
console.log('Verified',renders,'rolling signal plots across both sample rates on all 7 chain lengths.');
