// Noise mixer behavior with a minimal DOM. Run with Node 22.7 or later.
import assert from 'node:assert/strict';
import {noiseMixer} from '../../pendulum/noise-mixer.js';
import {configuration} from '../../pendulum/continuous.js';

class Element {
  constructor(tag) {
    this.tag=tag;
    this.children=[];
    this.style={setProperty(k,v){this[k]=v;}};
    this.classList={toggle(k,b){this[k]=b;}};
    this.attrs={};
  }
  append(child){this.children.push(child);child.parentNode=this;}
  replaceChildren(...items){for(const child of this.children)child.parentNode=null;this.children=[];items.forEach(x=>this.append(x));}
  setAttribute(name,value){this.attrs[name]=String(value);}
}
globalThis.document={createElement:t=>new Element(t)};
const walk=el=>[el,...el.children.flatMap(walk)];
const cls=(el,className)=>walk(el).filter(e=>e.className?.split(' ').includes(className));
const rad=Math.PI/180;
const near=(a,b)=>assert(Math.abs(a-b)<=1e-9*(1+Math.abs(b)),a+' differs from '+b);
const shared=configuration(1).levels;
let channels=0;
for(let n=1;n<=7;n++){
  const {c,levels}=configuration(n),d=n+1;
  assert.equal(c.dt,.1);
  assert([...levels.sensor,...levels.process,levels.input].every(a=>a>0));
  assert.equal(levels.input,shared.input);
  // Every joint must start with the same deviations, regardless of chain length.
  for(const key of ['sensor','process']){
    const [x,angle,v,rate]=shared[key];
    assert.deepEqual(levels[key],[x,...Array(n).fill(angle),v,...Array(n).fill(rate)]);
  }
  const saved=structuredClone(levels),process=levels.process,sensor=levels.sensor;
  const view=new Element('div');
  let changes=0;
  const mix=noiseMixer(view,c,levels,()=>{changes++;});
  const nodes=walk(view);
  const [off,preset,triple]=nodes.filter(el=>el.tag==='button');
  const inputs=nodes.filter(e=>e.type==='number');
  const sliders=nodes.filter(e=>e.type==='range');
  const select=nodes.find(e=>e.tag==='select');
  assert.equal(inputs.length,1+4*d);
  assert.equal(sliders.length,inputs.length);
  assert.equal(new Set(inputs.map(i=>i.attrs['aria-label'])).size,inputs.length);
  assert.equal(changes,0);
  assert.equal(preset.attrs['aria-pressed'],'true');
  triple.onclick();
  assert.equal(changes,1);assert.equal(levels.input,3*c.inputNoise);
  for(let i=0;i<2*d;i++){
    near(levels.process[i],3*saved.process[i]);
    near(levels.sensor[i],3*saved.sensor[i]);
  }
  off.onclick();
  assert.equal(changes,2);assert.equal(levels.input,0);assert(levels.process.every(v=>v===0));assert(levels.sensor.every(v=>v===0));
  assert.equal(off.attrs['aria-pressed'],'true');
  for(let j=0;j<inputs.length;j++){
    const number=inputs[j],fader=sliders[j],axis=Math.floor((j-1)/4),rate=(j-1)%4>=2;
    const index=axis+(rate?d:0),key=j===0?'input':j%2?'process':'sensor';
    const read=()=>key==='input'?levels.input:levels[key][index];
    const expected=key!=='input'&&axis>0?rad:1;
    const old=changes;
    number.value='0.0125';number.oninput();
    near(read(),.0125*expected);
    assert.equal(changes,old+1);
    assert(+fader.value>0&&+fader.value<=1000);
    number.value='-1';number.oninput();
    assert.equal(changes,old+1);near(read(),.0125*expected);
    assert.equal(number.attrs['aria-invalid'],'true');number.onblur();near(+number.value,.0125);
    let prev=-1;
    for(let k=0;k<=1000;k+=100){
      fader.value=String(k);fader.oninput();
      assert(read()>prev&&Number.isFinite(read()));
      near(read(),+number.value*expected);prev=read();
    }
    near(read(),+number.max*expected);
    fader.value='0';fader.oninput();
    assert.equal(read(),0);assert.equal(levels.input,0);assert(levels.process.every(v=>v===0));assert(levels.sensor.every(v=>v===0));
    channels++;
  }
  select.value=String(n);select.onchange();
  const rows=cls(view,'mix-pair');
  assert.deepEqual(rows.map(e=>e.hidden),rows.map((_,i)=>i!==n));
  select.value='-1';select.onchange();assert(rows.every(e=>!e.hidden));
  preset.onclick();
  assert.deepEqual(levels,saved);assert.equal(levels.process,process);assert.equal(levels.sensor,sensor);
  levels.input=1.125;mix.refresh();assert.equal(+inputs[0].value,1.125);
  levels.sensor[d]=0;levels.process[1]=Math.PI/1000000;
  const custom=structuredClone(levels);
  mix.setEnabled(false);
  assert([...levels.sensor,...levels.process,levels.input].every(v=>v===0));
  assert.equal(off.attrs['aria-pressed'],'true');
  off.onclick();
  mix.setEnabled(true);
  assert.deepEqual(levels,custom);
  assert.equal(levels.process,process);assert.equal(levels.sensor,sensor);
  off.onclick();mix.setEnabled(true);
  assert.deepEqual(levels,custom);
  assert(walk(view).every((e,i)=>e===nodes[i]));
  mix.destroy();assert.equal(view.children.length,0);
  off.onclick();assert.equal(levels.input,1.125);
}
console.log('Mixer checks passed across 7 chains and '+channels+' individually edited channels.');
