import {normalize,measure} from './model.js';
import {admm,admmMany} from './admm.js';
import {hardware} from './hardware.js';
import {ipopt} from './ipopt.js';
import {openWebGPU} from './webgpu.js';
import {openWebGL} from './webgl.js';

let graphics=null,bridgeId=0;
const replies=new Map();
function describe(e){return e?.message||String(e);}
function callWindow(kind,action,argument) {
  const id=++bridgeId;
  return new Promise((resolve,reject)=>{
    replies.set(id,{resolve,reject});self.postMessage({bridge:{id,kind,action,argument}});
  });
}
async function windowContext(kind) {
  const metadata=await callWindow(kind,'open');
  return {...metadata,close:()=>{void callWindow(kind,'close').catch(()=>{});},allocate:async inputs=>{
    const {n,h,D,B,base,bounds,state,lanes}=inputs;
    const {kernel}=await callWindow(kind,'allocate',{n,h,D,B,base,bounds,state,lanes});
    return {kernel,step:count=>callWindow(kind,'step',count),dispose:()=>{void callWindow(kind,'dispose').catch(()=>{});}};
  }};
}
function withTimeout(promise,name) {
  let timer,expired=false;
  const timeout=new Promise((_,reject)=>{timer=setTimeout(()=>{expired=true;reject(Error(name+' did not initialize in 6 seconds.'));},6000);});
  promise.then(g=>{if(expired) g.close();},()=>{});
  return Promise.race([promise,timeout]).finally(()=>clearTimeout(timer));
}
async function open(kind) {
  const workerAPI=kind==='webgpu'?!!self.navigator?.gpu:typeof OffscreenCanvas==='function';
  const errors=[];
  for(const inWorker of workerAPI?[true,false]:[false]){
    let ctx;
    try{
      const device=inWorker?(kind==='webgpu'?openWebGPU():openWebGL()):windowContext(kind);
      ctx=await withTimeout(device,kind);
      hardware(ctx);
      return {...ctx,key:kind,execution:inWorker?'worker':'window'};
    }catch(error){
      ctx?.close();
      errors.push(describe(error));
    }
  }
  throw Error([...new Set(errors)].join(' / '));
}
async function choose(key,progress) {
  if(!['webgpu','webgl','gpu'].includes(key))throw Error('Unknown graphics engine.');
  if(graphics && (key==='gpu'||graphics.key===key))return graphics;
  graphics?.close();graphics=null;
  const failures=[];
  for(const kind of key==='gpu'?['webgpu','webgl']:[key]){
    const name=kind==='webgpu'?'WebGPU':'WebGL 2';
    progress({phase:'loading',backend:name});
    try {graphics=await open(kind);return graphics;}
    catch(e){const msg=describe(e);failures.push(msg.startsWith(name)?msg:name+' · '+msg);}
  }
  throw Error(failures.join(' / '));
}
self.onmessage=async({data})=>{
  if(data.bridgeReply){
    const entry=replies.get(data.bridgeReply);
    if(entry){replies.delete(data.bridgeReply);data.error?entry.reject(Error(data.error)):entry.resolve(data.value);}
    return;
  }
  const progress=item=>self.postMessage({progress:item});
  try {
    const {engine,type}=data;
    if(type==='probe'){
      const g=await choose(engine,progress);
      self.postMessage({result:{available:true,backend:g.backend,adapter:g.adapter,software:g.software,execution:g.execution}});return;
    }
    if(type==='batch'){
      const models=data.models.map(normalize);
      const results=[], options={...data.options,progress};
      if(engine==='cpu') {
        for(const model of models){
          const result=await ipopt(model,options);
          Object.assign(result,measure(model,result.x,result.lamBound,result.lamRow));
          delete result.lamBound;delete result.lamRow;
          results.push(result);
          if(results.length%8===0)progress({backend:'Ipopt WASM',completed:results.length});
        }
      } else {
        const g=await choose(engine,progress);
        // WebGL stores each matrix in a vertical strip. Limit the combined
        // height to the guaranteed WebGL 2 dimension and cap staging memory.
        const {n,m}=models[0],h=n+m;
        const stride=Math.max(1,Math.min(Math.floor((g.key==='webgl'?2048:65536)/h),Math.floor(1500000/(n*h))));
        for(let i=0;i<models.length;i+=stride){
          const chunk=models.slice(i,i+stride);
          const records=await admmMany(chunk,options,g);
          for(const rec of records){rec.lanes=chunk.length;results.push(rec);}
        }
      }
      self.postMessage({result:results},results.map(rec=>rec.x.buffer));return;
    }
    const model=normalize(data.model);
    const options={...data.options,progress};
    const start=performance.now();
    let result;
    if(engine==='cpu'){
      progress({phase:'loading',backend:'Ipopt WASM'});
      result=await ipopt(model,options);
      const quality=measure(model,result.x,result.lamBound,result.lamRow);
      Object.assign(result,quality);
      delete result.lamBound;delete result.lamRow;
    } else {
      const g=await choose(engine,progress);
      progress({phase:'solving',backend:g.backend});
      result=await admm(model,options,g);
    }
    result.elapsedMs=performance.now()-start;
    self.postMessage({result},[result.x.buffer]);
  } catch(e) {
    self.postMessage({error:describe(e)});
  }
};
